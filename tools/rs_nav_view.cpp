/* rs_nav_view -- a live D435i run through mario's own mapping, into Rerun.

   The bench check for "is the camera -> map -> viewer path working", with
   nothing else up: no SLAM, no serial, no FSM. Each frame takes the same
   path it takes inside mario -- setupRealsense(), depth aligned to colour,
   rs2::pointcloud, the null-return drop, then OccupancyMap::integrate() with
   the config's sensor mount -- and the rover is held at the origin, so what
   the grid shows is exactly what mario would map from where the camera is
   standing.

   Where the camera points comes from the D435i's own IMU (--imu, on by
   default): the gyro gives heading, so turning the camera on the spot paints
   the map all the way round instead of redrawing one wedge, and gravity from
   the accelerometer gives roll and pitch, so a tilted camera is levelled
   before the map sees it. Position stays at the origin -- turn in place, do
   not walk. Inside mario, SLAM is what supplies the pose instead.

   Logged to Rerun:
     world/cloud       the raw cloud, in the rover's base frame (x forward,
                       y left, z up), decimated by --cloud_stride
     GridMap/...       free / rough / occupied / unknown cells, as mario logs
     camera/color      the colour image, every --image_every frames

   If the cloud shows and the grid does not, the problem is in the mapping;
   if neither shows, it is the camera or the viewer.

   Usage:
     rerun --port 9876                                   # viewer
     ./build/rs_nav_view --gridmap_config config/gridmap_rover.yaml
*/
#include <atomic>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <boost/program_options.hpp>
#include <librealsense2/rs.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rerun.hpp>
#include <spdlog/spdlog.h>

#include "imu.hpp"
#include "nav/occupancy_map.hpp"
#include "nav/params.hpp"
#include "utils.hpp"

namespace po = boost::program_options;

namespace {

std::atomic<bool> g_running{true};

void on_signal(int) { g_running = false; }

/* The colour image, for orientation in the viewer. BGR8 off the camera,
   sent as JPEG: a raw 640x480 frame is 0.9 MB, ~40 KB encoded, and at 10 Hz
   the raw frames alone were most of what filled the viewer's memory. */
void log_color(const rerun::RecordingStream &rec,
               const rs2::video_frame &color) {
  const cv::Mat bgr(color.get_height(), color.get_width(), CV_8UC3,
                    const_cast<void *>(color.get_data()));
  std::vector<uint8_t> jpeg;
  if (!cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 80}))
    return;
  rec.log("camera/color",
          rerun::EncodedImage::from_bytes(rerun::Collection<uint8_t>(
                                              std::move(jpeg)),
                                          rerun::components::MediaType::jpeg()));
}

/* Where this frame's points sit in the base frame (x forward, y left, z up
   from the wheel plane), and how many the map's passthrough box keeps. The
   map only sees what is inside that box, so a frame whose cloud lies
   outside it -- camera tilted, held at the wrong height, pointed at
   something nearer than the box starts -- leaves the grid empty with
   nothing else to say why. */
void report_geometry(const std::vector<rerun::Position3D> &pts,
                     const nav::MapParams &params) {
  if (pts.empty()) {
    spdlog::warn("rs_nav_view: no valid depth this frame -- lens covered, "
                 "or everything nearer than the camera's ~0.2 m minimum?");
    return;
  }
  std::vector<float> xs, ys, zs;
  xs.reserve(pts.size());
  ys.reserve(pts.size());
  zs.reserve(pts.size());
  size_t inside = 0;
  auto within = [&](const char *axis, float value) {
    const auto it = params.pass_filter.find(axis);
    return it == params.pass_filter.end() ||
           (value >= it->second[0] && value <= it->second[1]);
  };
  for (const auto &p : pts) {
    xs.push_back(p.x());
    ys.push_back(p.y());
    zs.push_back(p.z());
    if (within("x", p.x()) && within("y", p.y()) && within("z", p.z()))
      ++inside;
  }
  auto pct = [](std::vector<float> &v, double q) {
    const size_t k = static_cast<size_t>(q * (v.size() - 1));
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[k];
  };
  spdlog::info("rs_nav_view:   base frame p5/p50/p95  x {:.2f}/{:.2f}/{:.2f}  "
               "y {:.2f}/{:.2f}/{:.2f}  z {:.2f}/{:.2f}/{:.2f} m; {:.0f}% "
               "inside the map's passthrough box",
               pct(xs, 0.05), pct(xs, 0.5), pct(xs, 0.95), pct(ys, 0.05),
               pct(ys, 0.5), pct(ys, 0.95), pct(zs, 0.05), pct(zs, 0.5),
               pct(zs, 0.95), 100.0 * inside / pts.size());
}

constexpr int kSnapshotFrame = 90;

/* The map from above, the way the camera looks: forward (+x) up the image,
   left (+y) to the left. Classified the way OccupancyMap::log colours it,
   through the public query: impassable is an obstacle, unknown_cost is
   unknown (unknown_is_occupied is false in the rover config), zero is free,
   anything else is rough. */
void write_grid_png(const nav::OccupancyMap &map, const std::string &path) {
  double min_x, min_y, max_x, max_y;
  map.bounds(min_x, min_y, max_x, max_y);
  const double res = map.resolution();
  const int rows = static_cast<int>(std::lround((max_x - min_x) / res));
  const int cols = static_cast<int>(std::lround((max_y - min_y) / res));
  constexpr int kPx = 4;
  cv::Mat img(rows * kPx, cols * kPx, CV_8UC3, cv::Scalar(80, 80, 80));
  const double unknown_cost = map.params().unknown_cost;
  for (int r = 0; r < rows; ++r) {
    const double x = max_x - (r + 0.5) * res; // top row is furthest forward
    for (int c = 0; c < cols; ++c) {
      const double y = max_y - (c + 0.5) * res; // left column is +y
      cv::Scalar colour(80, 80, 80);              // unknown, BGR
      if (map.occupied(x, y))
        colour = cv::Scalar(0, 0, 255);
      else {
        const double cost = map.traversal_cost(x, y);
        if (cost == 0.0)
          colour = cv::Scalar(0, 200, 0);
        else if (cost != unknown_cost)
          colour = cv::Scalar(0, 165, 255);
      }
      cv::rectangle(img, cv::Rect(c * kPx, r * kPx, kPx, kPx), colour,
                    cv::FILLED);
    }
  }
  /* The rover at the origin, and a 1 m tick forward of it. */
  const int r0 = static_cast<int>((max_x - 0.0) / res * kPx);
  const int c0 = static_cast<int>((max_y - 0.0) / res * kPx);
  cv::circle(img, {c0, r0}, 6, cv::Scalar(255, 0, 0), cv::FILLED);
  cv::line(img, {c0, r0}, {c0, r0 - static_cast<int>(1.0 / res * kPx)},
           cv::Scalar(255, 0, 0), 2);
  cv::imwrite(path, img);
}

} // namespace

int main(int argc, char **argv) {
  po::options_description desc("rs_nav_view: D435i -> OccupancyMap -> Rerun");
  desc.add_options()("help,h", "this message")(
      "gridmap_config",
      po::value<std::string>()->default_value("config/gridmap_rover.yaml"),
      "map config: resolution, size, sensor mount, passthrough, thresholds")(
      "rerun", po::value<std::string>()->default_value(
                   "rerun+http://127.0.0.1:9876/proxy"),
      "Rerun viewer URL")(
      "width", po::value<int>()->default_value(640), "stream width (mario: 640)")(
      "height", po::value<int>()->default_value(480),
      "stream height (mario: 480)")(
      "fps", po::value<int>()->default_value(30), "stream rate")(
      "seconds", po::value<double>()->default_value(0.0),
      "stop after this long; 0 runs until Ctrl-C")(
      "cloud_stride", po::value<int>()->default_value(8),
      "log every Nth point of the raw cloud; a full 640x480 cloud at 30 Hz "
      "is more than the viewer wants. The map always gets every point.")(
      "image_every", po::value<int>()->default_value(3),
      "log the colour image every Nth frame; 0 turns it off")(
      "imu", po::value<bool>()->default_value(true),
      "take the camera's heading, roll and pitch from the D435i's IMU, so "
      "turning it on the spot maps all round and a tilted camera is "
      "levelled. --imu false treats the camera as fixed, level and facing "
      "+x, as before.")(
      "sensor_height", po::value<double>(),
      "camera lens height above the floor, metres, if not the config's "
      "sensor.offset.z (0.62 on the rover) -- e.g. a camera on a desk. The "
      "map assumes the camera is level and looking forward, as on the rover.")(
      "snapshot", po::value<std::string>()->default_value(""),
      "3 s in, write color.png, depth.png (0-6 m, colour-mapped) and "
      "grid.png (the map from above, forward up, 4 px per cell: green "
      "free, orange rough, red obstacle, grey unknown, blue the rover) into "
      "this directory: what the camera sees and what the map made of it, "
      "without a viewer");

  po::variables_map vm;
  try {
    po::store(po::parse_command_line(argc, argv, desc), vm);
    po::notify(vm);
  } catch (const po::error &e) {
    std::fprintf(stderr, "%s\n\n", e.what());
    std::cerr << desc << '\n';
    return 2;
  }
  if (vm.count("help")) {
    std::cout << desc << '\n';
    return 0;
  }

  const int cloud_stride = std::max(1, vm["cloud_stride"].as<int>());
  const int image_every = std::max(0, vm["image_every"].as<int>());
  const double seconds = vm["seconds"].as<double>();
  const std::string snapshot = vm["snapshot"].as<std::string>();

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  /* The map, configured exactly as mario configures it for the depth
     camera: same params file, same field of view, same mount. */
  nav::MapParams map_params;
  try {
    map_params = nav::loadMapParams(vm["gridmap_config"].as<std::string>());
  } catch (const std::exception &e) {
    spdlog::error("rs_nav_view: cannot load {}: {}",
                  vm["gridmap_config"].as<std::string>(), e.what());
    return 1;
  }
  if (vm.count("sensor_height"))
    map_params.sensor_offset[2] = vm["sensor_height"].as<double>();
  nav::OccupancyMap occupancy_map(map_params);
  occupancy_map.setFieldOfView(occupancy_map.params().sensor_fov);

  Eigen::Affine3d T_base_sensor = Eigen::Affine3d::Identity();
  T_base_sensor.linear() = utils::T_camera_base.block<3, 3>(0, 0);
  T_base_sensor.translation() =
      Eigen::Vector3d(map_params.sensor_offset[0], map_params.sensor_offset[1],
                      map_params.sensor_offset[2]);
  const bool use_imu = vm["imu"].as<bool>();
  /* Turned by hand on the spot, the camera rotates about itself, not about a
     rover centre 0.40 m behind it: keep only the height. */
  if (use_imu)
    T_base_sensor.translation().head<2>().setZero();
  const Eigen::Matrix3d kCameraToFlu = utils::T_camera_base.block<3, 3>(0, 0);
  Eigen::Matrix4d T_world_base = Eigen::Matrix4d::Identity();
  spdlog::info("rs_nav_view: camera mount ({:.2f}, {:.2f}, {:.2f}) from {}",
               T_base_sensor.translation().x(),
               T_base_sensor.translation().y(),
               T_base_sensor.translation().z(),
               vm["gridmap_config"].as<std::string>());

  rerun::RecordingStream rec("rs_nav_view");
  if (const rerun::Error err = rec.connect_grpc(vm["rerun"].as<std::string>());
      err.is_err()) {
    spdlog::error("rs_nav_view: cannot reach Rerun at {}: {}",
                  vm["rerun"].as<std::string>(), err.description);
    return 1;
  }
  rec.log_static("world", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
  rec.log_static("GridMap", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);

  struct utils::rs_config rs_config{
      .height = static_cast<uint16_t>(vm["height"].as<int>()),
      .width = static_cast<uint16_t>(vm["width"].as<int>()),
      .fps = static_cast<uint8_t>(vm["fps"].as<int>()),
      .enable_imu = false};
  struct utils::rs_handler *rs = nullptr;
  try {
    rs = utils::setupRealsense(rs_config);
  } catch (const rs2::error &e) {
    spdlog::error("rs_nav_view: RealSense refused the stream: {}", e.what());
    return 1;
  }
  if (rs == nullptr) {
    spdlog::error("rs_nav_view: no RealSense found. Is it plugged in, and is "
                  "the udev rule (99-realsense-libusb.rules) installed?");
    return 1;
  }
  spdlog::info("rs_nav_view: streaming {}x{} @ {} fps", rs_config.width,
               rs_config.height, rs_config.fps);

  /* The IMU straight from its sensor on the device the video pipeline is
     already holding, so its 200-400 Hz of motion samples go to a callback
     and never compete with video for the one-slot frame queue
     setupRealsense() uses. (A second rs2::pipeline cannot get the device: the
     first one owns it.) */
  imu::Orientation imu;
  rs2::sensor imu_sensor;
  if (use_imu) {
    try {
      imu_sensor = imu::start(rs->selection.get_device(), imu);
    } catch (const std::exception &e) {
      spdlog::error("rs_nav_view: cannot start the IMU ({}). A D435 without "
                    "the i has none: run with --imu false.",
                    e.what());
      utils::destroyHandle(rs);
      return 1;
    }
  }

  auto cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(
      new pcl::PointCloud<pcl::PointXYZ>);
  std::vector<rerun::Position3D> shown;

  const auto start = std::chrono::steady_clock::now();
  auto last_report = start;
  auto last_grid_log = std::chrono::steady_clock::time_point{};
  int frames = 0, frames_since = 0, timeouts = 0;
  size_t valid_since = 0;
  double integrate_ms_since = 0.0;
  int rc = 0;

  while (g_running) {
    if (seconds > 0.0 && std::chrono::steady_clock::now() - start >
                              std::chrono::duration<double>(seconds))
      break;

    rs2::frame frame;
    try {
      frame = rs->frame_q.wait_for_frame(1000);
    } catch (const rs2::error &) {
      /* Five seconds of nothing is the same failure mario's warm-up
         names: a USB 2 port, or another process holding the camera. */
      if (++timeouts >= 5) {
        spdlog::error("rs_nav_view: no frames for 5 s. Check the camera is "
                      "on a USB 3 port and nothing else has it open.");
        rc = 1;
        break;
      }
      continue;
    }
    timeouts = 0;

    rs2::frameset fs = frame.as<rs2::frameset>();
    if (!fs)
      continue;
    rs2::frameset aligned = rs->align.process(fs);
    rs2::depth_frame depth = aligned.get_depth_frame();
    rs2::video_frame color = aligned.first(RS2_STREAM_COLOR);
    if (!depth)
      continue;

    if (!snapshot.empty() && frames == kSnapshotFrame && color) {
      const cv::Mat bgr(color.get_height(), color.get_width(), CV_8UC3,
                        const_cast<void *>(color.get_data()));
      const cv::Mat z16(depth.get_height(), depth.get_width(), CV_16UC1,
                        const_cast<void *>(depth.get_data()));
      /* Z16 in depth units (1 mm on a D435i); 0-6 m onto 0-255, and no
         return stays black. */
      const double mm = depth.get_units() * 1000.0;
      cv::Mat scaled, coloured;
      z16.convertTo(scaled, CV_8UC1, 255.0 * mm / 6000.0);
      cv::applyColorMap(scaled, coloured, cv::COLORMAP_JET);
      coloured.setTo(cv::Scalar(0, 0, 0), z16 == 0);
      cv::imwrite(snapshot + "/color.png", bgr);
      cv::imwrite(snapshot + "/depth.png", coloured);
      write_grid_png(occupancy_map, snapshot + "/grid.png");
      spdlog::info("rs_nav_view: wrote {}/color.png, depth.png and grid.png",
                   snapshot);
    }

    if (use_imu) {
      if (!imu.ready())
        continue; // first quarter-second: no gravity estimate yet
      /* World <- camera body (FLU), split into heading and tilt: the tilt
         goes into the sensor mount so the cloud is levelled in the base
         frame -- where the passthrough box and the ground estimate work --
         and the heading becomes the "rover's" yaw. */
      const imu::HeadingTilt ht = imu::split(imu.rotation(), kCameraToFlu);
      const Eigen::Matrix3d R_yaw =
          Eigen::AngleAxisd(ht.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      T_base_sensor.linear() = ht.tilt * kCameraToFlu;
      T_world_base.setIdentity();
      T_world_base.block<3, 3>(0, 0) = R_yaw;
    }

    rs2::points points = rs->pc.calculate(depth);
    const rs2::vertex *v = points.get_vertices();
    const size_t n = points.size();

    /* All of it goes to the map: OccupancyMap drops the (0,0,0) no-returns
       itself, in the sensor frame, as it does inside mario. */
    cloud->points.resize(n);
    cloud->width = static_cast<uint32_t>(n);
    cloud->height = 1;
    cloud->is_dense = false;
    shown.clear();
    size_t valid = 0;
    for (size_t i = 0; i < n; ++i) {
      cloud->points[i].x = v[i].x;
      cloud->points[i].y = v[i].y;
      cloud->points[i].z = v[i].z;
      if (v[i].z <= 0.0f || !std::isfinite(v[i].x) || !std::isfinite(v[i].y) ||
          !std::isfinite(v[i].z))
        continue;
      ++valid;
      if (valid % cloud_stride != 0)
        continue;
      const Eigen::Vector3d p =
          T_base_sensor * Eigen::Vector3d(v[i].x, v[i].y, v[i].z);
      shown.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                         static_cast<float>(p.z()));
    }

    rec.set_time_sequence("frame", frames);
    if (frames % 3 == 0) { // 10 Hz: enough to follow, light on the viewer
      /* Into the world frame, so it lies over the grid as the camera turns. */
      std::vector<rerun::Position3D> world_pts;
      world_pts.reserve(shown.size());
      const Eigen::Matrix3d R = T_world_base.block<3, 3>(0, 0);
      for (const auto &p : shown) {
        const Eigen::Vector3d w = R * Eigen::Vector3d(p.x(), p.y(), p.z());
        world_pts.emplace_back(static_cast<float>(w.x()),
                               static_cast<float>(w.y()),
                               static_cast<float>(w.z()));
      }
      rec.log("world/cloud", rerun::Points3D(world_pts).with_radii(
                                 rerun::components::Radius(0.01f)));
    }
    if (image_every > 0 && color && frames % image_every == 0)
      log_color(rec, color);

    const auto t0 = std::chrono::steady_clock::now();
    occupancy_map.integrate(cloud, T_world_base, T_base_sensor.matrix());
    integrate_ms_since += std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
    /* 5 Hz, as in mario: the grid is ~40k points and the viewer keeps all
       of history, so drawing it every frame makes the picture lag. */
    if (std::chrono::steady_clock::now() - last_grid_log >=
        std::chrono::milliseconds(200)) {
      occupancy_map.log(rec);
      last_grid_log = std::chrono::steady_clock::now();
    }

    ++frames;
    ++frames_since;
    valid_since += valid;

    const auto now = std::chrono::steady_clock::now();
    if (now - last_report >= std::chrono::seconds(1)) {
      const double dt = std::chrono::duration<double>(now - last_report).count();
      spdlog::info("rs_nav_view: {:.1f} fps, {} valid points/frame, "
                   "integrate {:.1f} ms/frame",
                   frames_since / dt, valid_since / std::max(frames_since, 1),
                   integrate_ms_since / std::max(frames_since, 1));
      if (use_imu) {
        /* Heading from T_world_base; pitch and roll from where the camera's
           forward axis and up axis sit in the levelled base frame. */
        const Eigen::Matrix3d R = T_base_sensor.linear() * kCameraToFlu.transpose();
        spdlog::info("rs_nav_view:   IMU heading {:.0f} deg, pitch {:.0f} deg "
                     "(+ is nose down), roll {:.0f} deg",
                     std::atan2(T_world_base(1, 0), T_world_base(0, 0)) * 180.0 / M_PI,
                     std::asin(-R(2, 0)) * 180.0 / M_PI,
                     std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI);
      }
      report_geometry(shown, map_params);
      spdlog::info("rs_nav_view:   ground plane at {:.2f} m (0 means the "
                   "camera sits where sensor.offset.z says)",
                   occupancy_map.groundLevel());
      last_report = now;
      frames_since = 0;
      valid_since = 0;
      integrate_ms_since = 0.0;
    }
  }

  if (!snapshot.empty()) {
    /* The map at the end too: with --imu, a sweep has filled more of it
       than the 3 s snapshot can show. */
    write_grid_png(occupancy_map, snapshot + "/grid_final.png");
    spdlog::info("rs_nav_view: wrote {}/grid_final.png", snapshot);
  }
  spdlog::info("rs_nav_view: {} frames, exiting", frames);
  imu::stop(imu_sensor);
  utils::destroyHandle(rs);
  return rc;
}
