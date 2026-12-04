#include <array>
#include <algorithm>
#include <atomic>
#include <boost/asio.hpp>
#include <boost/program_options.hpp>
#include <chrono>
#include <filesystem>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <format>
#include <fstream>
#include <iterator>
#include <librealsense2/h/rs_sensor.h>
#include <librealsense2/h/rs_types.h>
#include <librealsense2/hpp/rs_frame.hpp>
#include <librealsense2/rs.hpp>
#include <memory>
#include <mutex>
#include <opencv2/aruco.hpp>
#include <opencv2/core/check.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <pcl/common/transforms.h>
#include <pcl/impl/point_types.hpp>
#include <pcl/pcl_macros.h>
#include <queue>
#include <rerun.hpp>
#include <rerun/archetypes/image.hpp>
#include <rerun/archetypes/text_log.hpp>
#include <rerun/recording_stream.hpp>
#include <spdlog/common.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <string>
#include <sys/types.h>
#include <thread>
#include <tuple>
#include <unordered_set>
#include <yaml-cpp/yaml.h>
#include <zmq.hpp>
#include <zmq_addon.hpp>

#include "fsm.hpp"
#include "nav/occupancy_map.hpp"
#include "nav/planner_astar.hpp"
#include "pid.hpp"
#include "gps_filter.hpp"
#include "imu.hpp"
#include "serial.hpp"
#include "slam/backend.hpp"
#include "slam/mount.hpp"
#include "slam/stella_backend.hpp"
#include "utils.hpp"
#include "yolo.hpp"

namespace po = boost::program_options;

#define EARTH_RADIUS 6378137.0

/* zmq topic names */
const std::string topic_color = "color_frame";
const std::string topic_depth = "depth_frame";
const std::string topic_timestamp = "timestamp";
const std::string topic_pointcloud = "pointcloud";
const std::string topic_lidar = "lidar_pointcloud";

struct mapReadySignal {
  std::mutex mtx;
  std::condition_variable cv;
  bool flag = false;
} map_sync;

/* Cleared once the mission ends. The worker threads used to loop on
   `while (true)`, so main() joined them forever and the process had to be
   killed from outside -- sim/record_mission.sh watches the log rather than
   the process for exactly that reason. Every blocking call in the workers
   now has a timeout so they notice this within a second. */
std::atomic<bool> g_running{true};
constexpr int kRecvTimeoutMs = 500;

/* How often the occupancy grid is drawn in Rerun: 5 Hz. See mapping(). */
constexpr auto kGridLogInterval = std::chrono::milliseconds(200);

/* Nearest obstacle ahead, metres, in three lateral wedges (1e9 = clear). The
   mapping thread fills these from the raw depth cloud in the camera frame,
   before it needs a SLAM pose -- so GPS navigation gets obstacle avoidance even
   when stella_vslam cannot track. navigate_gps reads them to stop and turn
   toward the clearer side. */
std::atomic<double> g_obs_center{1e9};
std::atomic<double> g_obs_left{1e9};
std::atomic<double> g_obs_right{1e9};

/* Bumped by localize() each time SLAM publishes a fresh pose, so mapping()
   can tell a pose that is being tracked from the last one left standing
   after tracking was lost. */
std::atomic<uint64_t> g_pose_seq{0};

/* SLAM's newest pose and when it came, for gps_reader(): while SLAM is
   tracking, how far it says the rover moved bounds how far the GPS position
   may move. */
struct SlamMotion {
  std::mutex m;
  double x = 0.0, y = 0.0;
  std::chrono::steady_clock::time_point t{};
};
SlamMotion g_slam_motion;

/* Where mapping() is taking the heading from right now, for telemetry. */
std::atomic<const char *> g_map_heading{"none yet"};

/* What --telemetry_ms prints: the newest of everything the FSM decides and
   sends, gathered where it happens so one printer thread can show it all
   together. Behind one mutex -- it is touched a few times a second. */
struct Telemetry {
  std::mutex m;
  const char *state = "BOOT";
  float cmd_linear = 0.0f;  // m/s, last twist written to the Tarzan
  float cmd_angular = 0.0f; // rad/s
  uint64_t cmds_sent = 0;
  bool cmd_ok = true;       // did that write succeed
  struct tarzan::geodetic fix {}; // filtered (gps_reader), else as read
  bool fix_valid = false;
  struct tarzan::geodetic raw_fix {}; // the newest fix as the board sent it
  double gps_wander = -1.0; // m the raw fixes wander while still, -1 unknown
  const char *gps_motion = "unfiltered"; // what bounds the GPS motion
  /* Distance the drive commands have asked for, m: the integral of
     |linear| over time. gps_reader() bounds GPS motion with it when SLAM is
     not tracking. */
  double cmd_odom_m = 0.0;
  std::chrono::steady_clock::time_point cmd_t{}; // last command write
  double wp_lat = 0.0, wp_lon = 0.0;
  int wp_type = -1;
  bool wp_valid = false;
  /* The link from the board: every packet read, good or not. */
  uint64_t rx_ok = 0;       // packets read and decoded
  uint64_t rx_failed = 0;   // reads that timed out or failed
  uint64_t rx_no_fix = 0;   // packets read whose GPS had no fix
  std::chrono::steady_clock::time_point rx_last{}; // last good packet
  serial::Error rx_last_err = serial::ReadSuccess;
};
Telemetry g_tele;

/* Every drive command goes through here, so the telemetry shows exactly
   what reached the serial port -- the Tarzan turns this twist into wheel
   speeds. Same signature and result as serial::write_msg. */
/* Hard ceiling on every drive command, set from --max_motor (0.5): |linear|
   in m/s and |angular| in rad/s. Applied here, where every write to the
   Tarzan passes, so no controller, recovery or GPS-nav path can exceed it. */
std::atomic<float> g_max_motor{0.5f};
/* Turning has its own ceiling, --max_turn: on the rover the wheels do not
   turn the chassis on the spot below about 1.0 rad/s. */
std::atomic<float> g_max_turn{1.0f};
/* Obstacle scan band, camera optical frame: points nearer than --obs_z_min
   or lower than --obs_y_hi below the camera are ignored. */
std::atomic<float> g_obs_z_min{0.25f};
std::atomic<float> g_obs_y_hi{0.35f};
/* The motors ignore small commands: on the rover (2026-12-04, CN13 link)
   0.3 m/s and 0.5 rad/s did not move the wheels, 0.5 m/s and 1.0 rad/s did.
   --min_linear / --min_turn raise any non-zero command to at least this, so
   the controllers' small corrections still move the rover. 0 = off. */
std::atomic<float> g_min_linear{0.0f};
std::atomic<float> g_min_turn{0.0f};
/* Raise a non-zero command to the floor, keeping its sign. A command that is
   practically zero stays zero: that is a stop. */
static float lift(float v, float floor) {
  if (floor <= 0.0f || std::abs(v) < 0.02f || std::abs(v) >= floor)
    return v;
  return std::copysign(floor, v);
}

serial::Error drive_write(boost::asio::serial_port *s,
                          const struct tarzan::tarzan_msg &requested,
                          size_t len) {
  struct tarzan::tarzan_msg msg = requested;
  const float cap = g_max_motor.load();
  const float turn_cap = g_max_turn.load();
  const float lin = std::clamp(lift(requested.cmd.linear_x, g_min_linear.load()),
                               -cap, cap);
  const float ang = std::clamp(lift(requested.cmd.angular_z, g_min_turn.load()),
                               -turn_cap, turn_cap);
  if (lin != requested.cmd.linear_x || ang != requested.cmd.angular_z) {
    /* Rebuilt rather than edited: the crc covers the twist. */
    msg = tarzan::get_tarzan_msg(lin, ang);
    static auto last_warn = std::chrono::steady_clock::time_point{};
    if (std::chrono::steady_clock::now() - last_warn > std::chrono::seconds(2)) {
      spdlog::info("drive: adjusted linear {:+.2f} -> {:+.2f} m/s, angular "
                   "{:+.2f} -> {:+.2f} rad/s (limits {:.2f} m/s, {:.2f} rad/s; "
                   "minimums {:.2f}, {:.2f})",
                   requested.cmd.linear_x, lin, requested.cmd.angular_z, ang,
                   cap, turn_cap, g_min_linear.load(), g_min_turn.load());
      last_warn = std::chrono::steady_clock::now();
    }
  }
  const serial::Error err =
      serial::write_msg<struct tarzan::tarzan_msg>(s, msg, len);
  std::lock_guard<std::mutex> lk(g_tele.m);
  /* The previous command was in force until now; over half a second
     without a write the Tarzan has stopped on its own timeout. */
  const auto now = std::chrono::steady_clock::now();
  if (g_tele.cmd_t != std::chrono::steady_clock::time_point{})
    g_tele.cmd_odom_m +=
        std::abs(g_tele.cmd_linear) *
        std::min(0.5, std::chrono::duration<double>(now - g_tele.cmd_t).count());
  g_tele.cmd_t = now;
  g_tele.cmd_linear = msg.cmd.linear_x;
  g_tele.cmd_angular = msg.cmd.angular_z;
  g_tele.cmds_sent++;
  g_tele.cmd_ok = err == serial::Error::WriteSuccess;
  spdlog::debug("drive: sent linear {:+.3f} m/s angular {:+.3f} rad/s ({})",
                msg.cmd.linear_x, msg.cmd.angular_z,
                g_tele.cmd_ok ? "OK" : serial::get_error(err));
  return err;
}

/* Every packet read from the board goes through here, so the telemetry shows
   whether the board is talking at all -- the 2026-12-03 runs opened the port
   but never heard a byte. Same signature and result as serial::read_msg. */
serial::Error board_read(boost::asio::serial_port *s,
                         struct tarzan::base_station_msg *wire, size_t len) {
  const serial::Error err =
      serial::read_msg<struct tarzan::base_station_msg>(s, wire, len);
  std::lock_guard<std::mutex> lk(g_tele.m);
  g_tele.rx_last_err = err;
  if (err != serial::ReadSuccess) {
    g_tele.rx_failed++;
    spdlog::debug("board: read failed: {}", serial::get_error(err));
    return err;
  }
  g_tele.rx_ok++;
  g_tele.rx_last = std::chrono::steady_clock::now();
  const struct tarzan::geodetic g = tarzan::from_wire(*wire);
  if (!tarzan::has_fix(g))
    g_tele.rx_no_fix++;
  spdlog::debug("board: packet lat {:.7f} lon {:.7f} alt {:.1f} head {:.1f}{}",
                g.lat, g.lon, g.alt, g.head,
                tarzan::has_fix(g) ? "" : " (no fix)");
  return err;
}

void tele_fix(const struct tarzan::geodetic &f) {
  std::lock_guard<std::mutex> lk(g_tele.m);
  g_tele.fix = f;
  g_tele.fix_valid = true;
}

/* ---- GPS navigation shared state (FSM-over-GPS) ---------------------------
   A background reader keeps the newest filtered fix (once glitch-filtered
   only; now bounded by how far the rover can have moved), so plan() and
   traverse() never block on the serial read and the drive command stream stays
   smooth at 10 Hz. Separate read/write mutexes mean the reader and the drive
   writes do not contend. */
struct GpsShared {
  std::mutex m;
  struct tarzan::geodetic fix {}; // filtered: what navigation uses
  struct tarzan::geodetic raw {}; // the newest fix as read, for Rerun
  bool valid = false;
};
GpsShared g_gps;

/* Ground distance / compass bearing, equirectangular (the model the whole
   stack uses). Free functions so the reader thread and the FSM share them. */
static double geo_dist_m(double lat1, double lon1, double lat2, double lon2) {
  const double dLat = (lat2 - lat1) * M_PI / 180.0;
  const double dLon = (lon2 - lon1) * M_PI / 180.0;
  const double xe = dLon * std::cos(lat1 * M_PI / 180.0) * EARTH_RADIUS;
  const double yn = dLat * EARTH_RADIUS;
  return std::sqrt(xe * xe + yn * yn);
}
static double geo_bearing_deg(double lat1, double lon1, double lat2,
                              double lon2) {
  const double dLat = (lat2 - lat1) * M_PI / 180.0;
  const double dLon = (lon2 - lon1) * M_PI / 180.0;
  const double xe = dLon * std::cos(lat1 * M_PI / 180.0) * EARTH_RADIUS;
  const double yn = dLat * EARTH_RADIUS;
  double b = std::atan2(xe, yn) * 180.0 / M_PI;
  if (b < 0.0)
    b += 360.0;
  return b;
}

/* Reads the Tarzan's GPS continuously and publishes a filtered position to
   g_gps; include/gps_filter.hpp has the why. Before each fix it works out
   how far the rover can have moved since the last one: SLAM's displacement
   while SLAM has a fresh pose (on 2026-12-04 SLAM saw the rover stand still
   while the commands asked for 0.5 m/s), else the distance the drive
   commands asked for -- and never more than --max_motor allows. This used to
   drop only jumps faster than 2 m/s + 8 m, which every fix of a stationary
   rover's ~0.7 m/s GPS drift passed. Runs for the life of the mission in
   --gps_nav mode. */
auto gps_reader(boost::asio::serial_port *serial) -> void {
  gps::Filter filter;
  const auto t0 = std::chrono::steady_clock::now();
  auto prev_t = t0;
  double prev_odom = 0.0, prev_sx = 0.0, prev_sy = 0.0;
  bool prev_slam = false;
  auto last_warn = std::chrono::steady_clock::time_point{};
  while (g_running) {
    struct tarzan::base_station_msg wire {};
    if (board_read(
            serial, &wire, tarzan::GEODETIC_MSG_LEN) != serial::ReadSuccess)
      continue;
    const struct tarzan::geodetic f = tarzan::from_wire(wire);
    if (!tarzan::has_fix(f))
      continue;
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - prev_t).count();
    prev_t = now;

    double sx, sy;
    bool slam_fresh;
    {
      std::lock_guard<std::mutex> lk(g_slam_motion.m);
      sx = g_slam_motion.x;
      sy = g_slam_motion.y;
      slam_fresh = g_slam_motion.t != std::chrono::steady_clock::time_point{} &&
                   now - g_slam_motion.t < std::chrono::milliseconds(500);
    }
    double odom;
    {
      std::lock_guard<std::mutex> lk(g_tele.m);
      odom = g_tele.cmd_odom_m;
    }
    double moved;
    const char *source;
    if (slam_fresh && prev_slam) {
      /* 5 cm of SLAM jitter is not motion. */
      moved = std::max(0.0, std::hypot(sx - prev_sx, sy - prev_sy) - 0.05) * 1.2;
      source = "SLAM";
    } else {
      moved = (odom - prev_odom) * 1.2;
      source = "drive commands (SLAM not tracking)";
    }
    /* A SLAM reset or relocalisation jumps its pose; the rover cannot. */
    moved = std::min(moved, g_max_motor.load() * dt * 1.5 + 0.5);
    prev_slam = slam_fresh;
    prev_sx = sx;
    prev_sy = sy;
    prev_odom = odom;

    const auto r = filter.update(
        f.lat, f.lon, std::chrono::duration<double>(now - t0).count(), moved);
    struct tarzan::geodetic est = f;
    est.lat = filter.lat();
    est.lon = filter.lon();
    if (r == gps::Filter::Result::Resynced)
      spdlog::warn("GPS: a minute of fixes agree on a new place {:.0f} m away; "
                   "moving the position there", geo_dist_m(f.lat, f.lon,
                                                            est.lat, est.lon));
    else if (r == gps::Filter::Result::Rejected &&
             now - last_warn > std::chrono::seconds(5)) {
      last_warn = now;
      spdlog::warn("GPS: ignoring a fix {:.0f} m from where the rover can be",
                   geo_dist_m(f.lat, f.lon, est.lat, est.lon));
    }
    {
      std::lock_guard<std::mutex> lk(g_tele.m);
      g_tele.fix = est;
      g_tele.fix_valid = true;
      g_tele.raw_fix = f;
      g_tele.gps_wander = filter.stillWander();
      g_tele.gps_motion = source;
    }
    std::lock_guard<std::mutex> lk(g_gps.m);
    g_gps.fix = est;
    g_gps.raw = f;
    g_gps.valid = true;
  }
}

/* How close to a post URC wants the rover to finish. approach() aims to stop
   inside this by a margin (approach_stop_m); this is the hard line it will
   not let a target slip out of the frame beyond. */
constexpr float kUrcStopDistanceM = 2.0f;

/* function to capture & publish realsense frames */
auto capture_frame(struct utils::rs_handler *rs_ptr, zmq::socket_t &pub)
    -> void {

  rs2::frame frame;

  while (g_running) {
    int ret;

    try {
      frame = rs_ptr->frame_q.wait_for_frame(kRecvTimeoutMs);
    } catch (const rs2::error &) {
      continue; // timed out; check g_running and wait again
    }

    if (rs2::frameset fs = frame.as<rs2::frameset>()) {
      auto aligned_frames = rs_ptr->align.process(fs);

      rs2::video_frame colorFrame = aligned_frames.first(RS2_STREAM_COLOR);
      rs2::video_frame depthFrame = aligned_frames.get_depth_frame();

      const void *raw_colorFrame = colorFrame.get_data();
      const void *raw_depthFrame = depthFrame.get_data();

      size_t colorFrame_len = colorFrame.get_data_size();
      size_t depthFrame_len = depthFrame.get_data_size();

      /* librealsense stamps in milliseconds; stella_vslam and the sim bridge
         both speak seconds. */
      double timestamp = fs.get_timestamp() / 1000.0;

      rs2::points points = rs_ptr->pc.calculate(depthFrame);
      const rs2::vertex *vertices = points.get_vertices();
      std::vector<float> vertices_vector;
      vertices_vector.reserve(points.size() * 3);
      for (size_t i = 0; i < points.size(); i++) {
        /* realsense encodes "no depth here" as an exact (0,0,0) vertex. Those
           are finite, so no downstream PCL filter drops them — left in, they
           collapse onto the camera origin and become a phantom obstacle under
           the rover. */
        if (vertices[i].z <= 0.0f)
          continue;
        vertices_vector.push_back(vertices[i].x);
        vertices_vector.push_back(vertices[i].y);
        vertices_vector.push_back(vertices[i].z);
      }

      ret = utils::publish_msg(
          pub, topic_color, [raw_colorFrame, colorFrame_len]() {
            zmq::message_t msg(colorFrame_len);
            memcpy(msg.data(), raw_colorFrame, colorFrame_len);
            return msg;
          });
      if (!ret)
        spdlog::error("Error Publishing: topic_color");

      ret = utils::publish_msg(
          pub, topic_depth, [raw_depthFrame, depthFrame_len]() {
            zmq::message_t msg(depthFrame_len);
            memcpy(msg.data(), raw_depthFrame, depthFrame_len);
            return msg;
          });
      if (!ret)
        spdlog::error("Error Publishing: topic_depth");

      ret = utils::publish_msg(pub, topic_timestamp, [timestamp]() {
        std::string timestamp_string = std::to_string(timestamp);
        zmq::message_t msg(timestamp_string.size());
        memcpy(msg.data(), timestamp_string.data(), timestamp_string.size());
        return msg;
      });
      if (!ret)
        spdlog::error("Error Publishing: topic_timestamp");

      ret = utils::publish_msg(pub, topic_pointcloud, [vertices_vector]() {
        zmq::message_t msg(vertices_vector);
        return msg;
      });
      if (!ret)
        spdlog::error("Error Publishing: topic_pointcloud");
    }
  }
}

/* function to get slam pose. `camera_mount` is where the camera sits in the
   base frame (MapParams::sensor_offset): the backend reports the camera's
   pose, and everything downstream wants the body's -- see slam/mount.hpp. */
auto localize(slam::Backend &backend,
              utils::SharedLatest<struct slam::Pose> &poseState,
              zmq::socket_t &sub, const rerun::RecordingStream &rec,
              utils::rs_config realsense_config,
              std::array<float, 3> camera_mount) -> void {

  std::vector<zmq::message_t> colorFrameMsg;
  std::vector<zmq::message_t> depthFrameMsg;
  std::vector<zmq::message_t> timestampMsg;
  zmq::recv_result_t result_color;
  zmq::recv_result_t result_depth;
  zmq::recv_result_t result_timestamp;

  slam::Frame frame;
  /* rs_config's `height` and `width` used to be swapped relative to how they
     were handed to enable_stream -- a known bug, once on the out-of-scope
     list in tweaks/REFACTOR_NAV.md, when `height` was the field holding 640
     and so the image width, and this reproduced the size slam.cpp used to
     hardcode. utils.cpp hands them over the right way round now, so these
     read straight. */
  frame.width = realsense_config.width;
  frame.height = realsense_config.height;

  /* The publisher sends colour, depth, timestamp in that order, and this
     loop reads them positionally -- so it has to know when it is out of
     step. It used to trust the order blindly, which held only as long as
     nothing was ever dropped; now a recv can time out (rcvtimeo, so the
     thread can exit) with the triplet half read, and the next iteration
     would begin on the previous timestamp and hand SLAM a 17-byte string as
     a colour image from then on. Every part is checked against its topic.
     A part that is not the one expected is dropped *on its own* and the
     search for a colour frame starts over -- dropping the whole triplet
     would keep the same phase error forever. */
  auto topic_is = [](const std::vector<zmq::message_t> &msg,
                     const std::string &topic) {
    return msg.size() >= 2 && msg[0].to_string_view() == topic;
  };
  auto topic_of = [](const std::vector<zmq::message_t> &msg) {
    return msg.empty() ? std::string("<timeout>") : msg[0].to_string();
  };

  while (g_running) {
    colorFrameMsg.clear();
    depthFrameMsg.clear();
    timestampMsg.clear();

    result_color = zmq::recv_multipart(sub, std::back_inserter(colorFrameMsg));
    if (!result_color.has_value())
      continue;
    if (!topic_is(colorFrameMsg, topic_color)) {
      spdlog::warn("localize: expected {} but got {} -- resyncing",
                   topic_color, topic_of(colorFrameMsg));
      continue;
    }

    result_depth = zmq::recv_multipart(sub, std::back_inserter(depthFrameMsg));
    result_timestamp =
        zmq::recv_multipart(sub, std::back_inserter(timestampMsg));
    if (!result_depth.has_value() || !result_timestamp.has_value() ||
        !topic_is(depthFrameMsg, topic_depth) ||
        !topic_is(timestampMsg, topic_timestamp)) {
      spdlog::warn("localize: frame parts out of order ({}, {}, {}) -- "
                   "resyncing",
                   topic_of(colorFrameMsg), topic_of(depthFrameMsg),
                   topic_of(timestampMsg));
      continue;
    }

    /* Borrowed for the duration of track(), not owned. The old path
       heap-allocated a rawColorDepthPair and an RGBDFrame every iteration and
       freed neither. */
    frame.first = colorFrameMsg[1].data();
    frame.second = depthFrameMsg[1].data();
    frame.timestamp = std::stod(timestampMsg[1].to_string());

    struct slam::Pose pose;
    if (backend.track(frame, pose)) {
      pose = slam::baseFromCamera(pose, camera_mount[0], camera_mount[1]);
      poseState.set(pose);
      g_pose_seq.fetch_add(1);
      {
        std::lock_guard<std::mutex> lk(g_slam_motion.m);
        g_slam_motion.x = pose.x;
        g_slam_motion.y = pose.y;
        g_slam_motion.t = std::chrono::steady_clock::now();
      }

      std::string coordinates =
          std::format("x: {} y: {} yaw: {}", pose.x, pose.y, pose.yaw);
      rec.log("SlamPose", rerun::TextLog(coordinates));
    }
  }
}

/* function to create gridmap  */
auto mapping(nav::OccupancyMap &occupancy_map,
             utils::SharedLatest<struct slam::Pose> &poseState,
             zmq::socket_t &sub, const rerun::RecordingStream &rec,
             utils::rs_config realsense_config, bool use_lidar,
             const imu::Orientation *imu, bool imu_level) -> void {

  struct slam::Pose pose;
  std::vector<zmq::message_t> pointcloud_msg;
  zmq::recv_result_t result_pointcloud;
  std::vector<float> points_buffer;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZ>());

  /* Where the depth camera sits on the rover, in the base FLU frame. Constant
     for the life of the run, so it is built once out here.

     Identity first, not default-constructed: an Affine3d leaves its bottom row
     uninitialised, and transformPointCloud reads the whole 4x4.

     The translation is the part that used to be missing. T_camera_base only
     ever carried the optical->FLU rotation, so the cloud was folded in as
     though the camera were bolted to the ground at the base origin: flat
     ground came out at z = -0.62 m against a -0.25 m ditch threshold, and
     every square metre the camera could see was mapped as a negative
     obstacle. The 0.40 m of forward offset was missing too, which put every
     rock 40 cm nearer than it really was. */
  Eigen::Affine3d T_base_sensor = Eigen::Affine3d::Identity();
  /* Which sensor's wedge the map should reason about when a cell returns
     nothing: out of view is not the same as seen to be empty. */
  occupancy_map.setFieldOfView(use_lidar ? occupancy_map.params().lidar_fov
                                         : occupancy_map.params().sensor_fov);
  if (use_lidar) {
    /* A lidar cloud is already in the base FLU convention -- x forward, y
       left, z up -- so the mount is the whole transform and the rotation
       stays identity. Applying the optical->FLU rotation here as well would
       turn the scan on its side. */
    T_base_sensor.translation() =
        Eigen::Vector3d(occupancy_map.params().lidar_offset[0],
                        occupancy_map.params().lidar_offset[1],
                        occupancy_map.params().lidar_offset[2]);
    spdlog::info("GridMap: building from the lidar, mount ({:.2f}, {:.2f}, "
                 "{:.2f})",
                 T_base_sensor.translation().x(),
                 T_base_sensor.translation().y(),
                 T_base_sensor.translation().z());
  } else {
    T_base_sensor.linear() = utils::T_camera_base.block<3, 3>(0, 0);
    T_base_sensor.translation() =
        Eigen::Vector3d(occupancy_map.params().sensor_offset[0],
                        occupancy_map.params().sensor_offset[1],
                        occupancy_map.params().sensor_offset[2]);
    spdlog::info("GridMap: building from the depth camera, mount ({:.2f}, "
                 "{:.2f}, {:.2f})",
                 T_base_sensor.translation().x(),
                 T_base_sensor.translation().y(),
                 T_base_sensor.translation().z());
  }

  Eigen::Affine3d T_world_base = Eigen::Affine3d::Identity();
  auto last_grid_log = std::chrono::steady_clock::time_point{};

  /* Heading when SLAM is not tracking, from the camera's IMU (see the pose
     block in the loop). The mount as configured, kept to restore after
     levelling. */
  const Eigen::Matrix3d kCameraRot = utils::T_camera_base.block<3, 3>(0, 0);
  const Eigen::Matrix3d mount_rotation = T_base_sensor.linear();
  uint64_t anchor_seq = 0;
  double anchor_slam_yaw = 0.0, anchor_imu_yaw = 0.0;
  auto last_fresh_pose = std::chrono::steady_clock::time_point{};
  bool had_slam = false;
  double imu_origin_yaw = 0.0;
  bool imu_origin_set = false;

  while (g_running) {

    pointcloud_msg.clear();

    result_pointcloud =
        zmq::recv_multipart(sub, std::back_inserter(pointcloud_msg));

    if (!result_pointcloud.has_value() || pointcloud_msg.size() < 2)
      continue;

    points_buffer.resize(pointcloud_msg[1].size() / sizeof(float));
    std::memcpy(points_buffer.data(), pointcloud_msg[1].data(),
                pointcloud_msg[1].size());

    const size_t num_points = points_buffer.size() / 3;
    cloud->width = static_cast<uint32_t>(num_points);
    cloud->height = 1;
    cloud->is_dense = false;
    cloud->points.resize(num_points);
    for (size_t i = 0; i < num_points; ++i) {
      cloud->points[i].x = points_buffer[3 * i + 0];
      cloud->points[i].y = points_buffer[3 * i + 1];
      cloud->points[i].z = points_buffer[3 * i + 2];
    }

    /* SLAM-free forward obstacle scan, from the raw cloud in the camera's
       optical frame (x right, y down, z forward, metres). Points in the
       rover's vertical band (not the ground ~+0.6 m down, not overhead) within
       a forward range are split into left / centre / right wedges, and the
       nearest in each is published. This runs before the pose check below, so
       it works while SLAM is lost -- which is exactly when GPS nav needs it.
       The y band and widths are camera-mount dependent; tune on the rover. */
    if (!use_lidar) {
      const float z_min = g_obs_z_min.load(), z_max = 4.0f; // forward range
      const float y_lo = -0.6f, y_hi = g_obs_y_hi.load(); // vertical band,
                                                          // excludes ground
      const float half_w = 0.35f;              // centre wedge half-width (m)
      double c = 1e9, l = 1e9, r = 1e9;
      float cy = 0.0f, cx = 0.0f; // where the nearest centre point is
      for (size_t i = 0; i < num_points; ++i) {
        const float x = points_buffer[3 * i + 0];
        const float y = points_buffer[3 * i + 1];
        const float z = points_buffer[3 * i + 2];
        if (z < z_min || z > z_max)
          continue;
        if (y < y_lo || y > y_hi)
          continue; // skip ground and overhead
        if (std::fabs(x) <= half_w) {
          if (z < c) {
            c = z;
            cy = y;
            cx = x;
          }
        } else if (x < 0.0f) { // optical x>0 is right, x<0 is left
          if (z < l)
            l = z;
        } else {
          if (z < r)
            r = z;
        }
      }
      g_obs_center.store(c);
      g_obs_left.store(l);
      g_obs_right.store(r);
      static auto last_obs_log = std::chrono::steady_clock::time_point{};
      if (c < 1e8 &&
          std::chrono::steady_clock::now() - last_obs_log > std::chrono::seconds(1)) {
        last_obs_log = std::chrono::steady_clock::now();
        spdlog::debug("obstacle: nearest centre point x {:+.2f} y {:+.2f} (down) "
                      "z {:.2f} m (camera frame)", cx, cy, c);
      }
    }

    /* Where the rover is and which way it faces. SLAM owns position. The
       heading is SLAM's while it is tracking; when it is not, SLAM leaves
       its last pose standing and every new view used to be painted into
       that one frozen heading -- the map grew one wedge, however the camera
       turned. With the D435i's IMU the heading carries on from SLAM's last
       one by however far the gyro says the camera has turned since, and
       before SLAM has any pose (start-up, or just after a reset) the map
       builds at the origin on the gyro alone. Position does not move
       without SLAM: turn in place, the map follows; drive, it does not. */
    const bool have_slam = poseState.get(pose);
    const bool imu_ok = !use_lidar && imu != nullptr && imu->ready();
    imu::HeadingTilt ht;
    if (imu_ok)
      ht = imu::split(imu->rotation(), kCameraRot);

    if (!have_slam && !imu_ok) {
      spdlog::warn("GridMap : No pose available yet, skipping cloud");
      continue;
    }

    double yaw = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    const auto now = std::chrono::steady_clock::now();
    if (have_slam) {
      const uint64_t seq = g_pose_seq.load();
      if (seq != anchor_seq) {
        anchor_seq = seq;
        anchor_slam_yaw = pose.yaw;
        anchor_imu_yaw = ht.yaw;
        last_fresh_pose = now;
      }
      const bool stale = imu_ok && now - last_fresh_pose >
                                       std::chrono::milliseconds(300);
      yaw = stale ? anchor_slam_yaw +
                        utils::normalize_angle(ht.yaw - anchor_imu_yaw)
                  : pose.yaw;
      position = Eigen::Vector3d(pose.x, pose.y, pose.z);
      g_map_heading.store(stale ? "IMU (SLAM not tracking)" : "SLAM");
    } else {
      /* No SLAM pose. When one was just lost to a reset, SLAM's next frame
         starts where the camera is now, so start the IMU frame here too. */
      if (!imu_origin_set || had_slam) {
        imu_origin_yaw = ht.yaw;
        imu_origin_set = true;
      }
      yaw = utils::normalize_angle(ht.yaw - imu_origin_yaw);
      g_map_heading.store("IMU (no SLAM pose yet)");
    }
    had_slam = have_slam;

    /* Optionally level the cloud by gravity: right for a camera held or
       stood on a bench, where the "body" is the camera; on the rover the
       camera is bolted to the body and the map wants heights relative to
       the ground the rover stands on, so it stays off there. */
    if (!use_lidar)
      T_base_sensor.linear() =
          imu_level && imu_ok ? Eigen::Matrix3d(ht.tilt * kCameraRot)
                              : mount_rotation;

    /* Only the rover's own pose changes per frame. Dropping the yaw term
       stamps obstacles into the map as if the rover never turned. */
    T_world_base.linear() =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T_world_base.translation() = position;

    /* Follow the rover before folding the cloud in, so the points land on a
       grid that still covers it. The map used to be a fixed box around the
       SLAM origin, which put the rover off its own map once it got further
       than dim/2 -- 10 m with the sim config, against a first waypoint 14 m
       out. */
    occupancy_map.recenter(position.x(), position.y());

    /* Kept apart on purpose: the map applies the config's rover-relative
       passthrough limits in the base frame, between the two. */
    occupancy_map.integrate(cloud, T_world_base.matrix(),
                            T_base_sensor.matrix());
    /* The grid is ~40k cells, sent as points. Every frame at 30 Hz is over a
       million points a second into a viewer that keeps all of history, and
       it falls behind until what it shows is seconds old. The map itself
       still takes every frame; only the picture is throttled. */
    if (std::chrono::steady_clock::now() - last_grid_log >=
        kGridLogInterval) {
      occupancy_map.log(rec);
      last_grid_log = std::chrono::steady_clock::now();
    }

    /* Only the first grid is a milestone -- the FSM waits on it once before
       leaving BOOT. Signalling every iteration would be harmless but taking
       the lock every frame is not. A grid built on the IMU alone does not
       count: the FSM plans on SLAM's pose, so it waits for one. */
    if (!map_sync.flag && have_slam) {
      std::lock_guard<std::mutex> lock(map_sync.mtx);
      map_sync.flag = true;
      map_sync.cv.notify_all();
    }
  }
}

/* The ArUco dictionary URC tags use, as the cv::Ptr detectMarkers() takes.
   OpenCV 4.7 moved ArUco into objdetect and made getPredefinedDictionary()
   return a Dictionary by value; before that it returned the Ptr. The flake
   ships the newer OpenCV, ~/mario-deps and the rover the older, and the
   code has to build on both. */
static auto aruco_dictionary() -> cv::Ptr<cv::aruco::Dictionary> {
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  return cv::makePtr<cv::aruco::Dictionary>(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
#else
  return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
#endif
}

/* The newest complete message on a SUB socket, discarding everything queued
   behind it. The search and approach loops read the camera only while they
   run, so by the time a waypoint is reached the socket holds every frame
   published since the last search -- hundreds of them -- and approach() would
   count thirty stale marker-less frames as "lost the target" before it saw a
   single current one. Blocks for one message if the queue is empty. */
static auto recv_latest(zmq::socket_t &sub, std::vector<zmq::message_t> &msgs)
    -> bool {
  msgs.clear();
  if (!zmq::recv_multipart(sub, std::back_inserter(msgs)).has_value())
    return false;
  std::vector<zmq::message_t> newer;
  while (zmq::recv_multipart(sub, std::back_inserter(newer),
                             zmq::recv_flags::dontwait)
             .has_value()) {
    msgs.swap(newer);
    newer.clear();
  }
  return msgs.size() >= 2;
}

/* The transition graph lives in include/fsm.hpp so that test/fsm_test.cpp can
   drive the same table with scripted results. This class supplies the actions
   that graph calls -- everything below is the rover-side implementation. */
class StateMachine {
public:
  using State = fsm::State;
  using TraverseResult = fsm::TraverseResult;
  using PlanResult = fsm::PlanResult;
  using ApproachResult = fsm::ApproachResult;
  using WaypointType = fsm::WaypointType;
  using LedColor = fsm::LedColor;
  using Waypoint = fsm::Waypoint;

private:
  static constexpr auto state_name(State s) -> const char * {
    return fsm::state_name(s);
  }

  auto get_local_goal(struct tarzan::geodetic &current_gps,
                      double target_latitude, double target_longitude,
                      slam::Pose &pose) -> std::tuple<float, float> {
    double dLat = DEG2RAD(target_latitude - current_gps.lat);
    double dLon = DEG2RAD(target_longitude - current_gps.lon);

    double x_east = dLon * std::cos(DEG2RAD(current_gps.lat)) * EARTH_RADIUS;
    double y_north = dLat * EARTH_RADIUS;

    double total_distance = std::sqrt((x_east * x_east) + (y_north * y_north));

    double target_angle_global = std::atan2(y_north, x_east);
    double rover_angle_global = DEG2RAD(90.0 - current_gps.head);
    double relative_angle =
        utils::normalize_angle(target_angle_global - rover_angle_global);

    /* The map reaches dim/2 from the rover, not dim, and a goal planted on the
       very edge has no room for the safety margin either. Clamp to the
       half-extent of the shorter side, less a margin, so the goal is always
       somewhere the planner can actually reach. */
    const double half_extent =
        std::min(map_.params().dim[0], map_.params().dim[1]) / 2.0;
    const double reachable = std::max(
        half_extent - 4.0 * planner_params_.safety_margin, map_.resolution());
    double local_goal_dist = std::min(total_distance, reachable);

    double target_x = local_goal_dist * std::cos(relative_angle);
    double target_y = local_goal_dist * std::sin(relative_angle);

    /* Full 2D rotation into the world frame. The cross terms were dropped
       here, so the goal only landed correctly when the rover happened to be
       pointing along an axis -- a leg could look planned and still set off at
       an angle. */
    float local_goal_x =
        pose.x + (target_x * std::cos(pose.yaw) - target_y * std::sin(pose.yaw));
    float local_goal_y =
        pose.y + (target_x * std::sin(pose.yaw) + target_y * std::cos(pose.yaw));

    return std::make_tuple(local_goal_x, local_goal_y);
  }

public:
  /* ---- the actions fsm::run() calls ---------------------------------- */

  auto on_transition(State from, State to) -> void {
    if (from != to)
      spdlog::info(
          std::format("State: {} -> {}", state_name(from), state_name(to)));
    current_state = to;
    std::lock_guard<std::mutex> lk(g_tele.m);
    g_tele.state = state_name(to);
  }

  auto wait_map_ready() -> void {
    if (gps_mode_) // no SLAM map in GPS mode -- nothing to wait for
      return;
    std::unique_lock<std::mutex> lock(map_sync.mtx);
    map_sync.cv.wait(lock, [] { return map_sync.flag; });
  }

  auto load_waypoint() -> bool {
    if (waypoints.empty())
      return false;
    current_waypoint = waypoints.front();
    waypoints.pop();
    {
      std::lock_guard<std::mutex> lk(g_tele.m);
      g_tele.wp_lat = current_waypoint.lat;
      g_tele.wp_lon = current_waypoint.lon;
      g_tele.wp_type = static_cast<int>(current_waypoint.type);
      g_tele.wp_valid = true;
    }
    spdlog::info(std::format("Waypoint: lat={} lon={} type={}",
                             current_waypoint.lat, current_waypoint.lon,
                             (int)current_waypoint.type));
    return true;
  }

  auto current_waypoint_type() -> WaypointType { return current_waypoint.type; }

  /* One scan step: nudge the rover round and report whether the link held. */
  auto search_scan_step() -> bool {
    tarzan::tarzan_msg msg =
        tarzan::get_tarzan_msg(0.0, drive_cmd.angular_z * 0.3);
    return drive_write(
               serial, msg, tarzan::TARZAN_MSG_LEN) ==
           serial::Error::WriteSuccess;
  }

  auto slam_tracking() -> bool {
    if (gps_mode_) // SLAM is off in GPS mode; never fault to RECOVER_SLAM
      return true;
    return backend_.status() == slam::Tracking::Tracking;
  }

  auto clear_path() -> void { current_path.reset(); }

  auto on_mission_done() -> void {
    spdlog::info("State Machine: mission complete");
  }

  auto on_waypoint_skipped() -> void {
    spdlog::error(std::format("State Machine: giving up on waypoint lat={} "
                              "lon={} -- no path after every recovery",
                              current_waypoint.lat, current_waypoint.lon));
    plan_failures_ = 0;
  }

  /* One step of the SLAM recovery sweep: a slow turn on the spot, so the
     camera passes over views the backend may recognise. Slow, because
     relocalisation needs sharp frames and the rover may be next to whatever
     it lost tracking against. */
  auto slam_recover_step() -> bool {
    tarzan::tarzan_msg msg =
        tarzan::get_tarzan_msg(0.0f, (float)(drive_cmd.angular_z * 0.25));
    return drive_write(
               serial, msg, tarzan::TARZAN_MSG_LEN) ==
           serial::Error::WriteSuccess;
  }

  /* Throw away the SLAM map and the occupancy map together: the new pose
     frame has a new origin, so a map built in the old one is not merely
     stale. The mission survives this because every plan() re-projects its
     goal from the GPS fix and compass heading of the moment; nothing
     upstream of here remembers the old frame. */
  auto reset_slam() -> void {
    spdlog::warn("State Machine: SLAM did not relocalise -- resetting the "
                 "backend and clearing the map");
    poseState.invalidate();
    backend_.reset();
    map_.clear();
    current_path.reset();
    obstacle_trips_ = 0;
  }

  /* Change something before plan() is asked again. Attempt 1 gives the map
     a moment to fill in; after that, back out if the rover is boxed in, and
     otherwise turn so the camera puts new ground on the map. plan() also
     brings the local goal in by half for every failure in a row, so a goal
     that landed in a pocket of rocks is retried nearer and nearer. */
  auto recover_plan(int attempt) -> bool {
    if (gps_mode_) {
      /* In GPS mode plan() only returns NO_PATH when there is no fix yet;
         there is no map to recover, so just wait for the reader. */
      spdlog::warn("plan recovery {} (GPS: waiting for a fix)", attempt);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      return true;
    }
    slam::Pose pose;
    const bool boxed_in =
        poseState.get(pose) &&
        map_.clearance(pose.x, pose.y) < planner_params_.safety_margin;
    spdlog::warn("State Machine: plan recovery {} ({})", attempt,
                 boxed_in ? "boxed in, backing out"
                 : attempt == 1 ? "waiting for the map"
                                : "turning to look around");
    if (attempt == 1 && !boxed_in) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      return true;
    }
    if (boxed_in)
      return escape_stall();

    const auto turn_until =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1200);
    while (std::chrono::steady_clock::now() < turn_until) {
      tarzan::tarzan_msg msg =
          tarzan::get_tarzan_msg(0.0f, (float)(drive_cmd.angular_z * 0.5));
      if (drive_write(
              serial, msg, tarzan::TARZAN_MSG_LEN) !=
          serial::Error::WriteSuccess)
        return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    stop_motors();
    return true;
  }

  auto on_mission_abort(State in) -> void {
    spdlog::error(std::format("State Machine: aborted in {}", state_name(in)));
  }

  auto stop_motors() -> void {
    tarzan::tarzan_msg msg = tarzan::get_tarzan_msg(0.0, 0.0);
    drive_write(serial, msg,
                                                 tarzan::TARZAN_MSG_LEN);
  }

  /* LED protocol on Nucleo TBD — log only for now */
  auto signal_led(LedColor color) -> void {
    const char *name = color == LedColor::RED     ? "RED"
                       : color == LedColor::GREEN ? "GREEN"
                                                  : "BLUE";
    spdlog::info(std::format("LED: {}", name));
  }

  /* Escape manoeuvre for a rover that has stopped making progress. Backing
     off and turning is the only thing that changes what the camera can see,
     and therefore the only thing that can change the plan -- RECOVER_OBSTACLE
     pauses for half a second and replans from the same pose against the same
     map, which is how the rover spent 200 s replanning the same path into the
     same rock. */
  auto escape_stall() -> bool {
    spdlog::warn("State Machine: no progress -- backing off");
    const auto reverse_until =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1200);
    while (std::chrono::steady_clock::now() < reverse_until) {
      tarzan::tarzan_msg msg = tarzan::get_tarzan_msg(-0.25f, 0.0f);
      if (drive_write(
              serial, msg, tarzan::TARZAN_MSG_LEN) !=
          serial::Error::WriteSuccess)
        return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto turn_until =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(900);
    while (std::chrono::steady_clock::now() < turn_until) {
      tarzan::tarzan_msg msg =
          tarzan::get_tarzan_msg(0.0f, (float)(drive_cmd.angular_z * 0.6));
      if (drive_write(
              serial, msg, tarzan::TARZAN_MSG_LEN) !=
          serial::Error::WriteSuccess)
        return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    stop_motors();
    return true;
  }

  /* Drive one leg to current_waypoint by GPS (no SLAM): head for the bearing
     to the waypoint, estimating heading from the rover's own GPS course, with
     continuous forward + proportional steering (smooth, no stop-and-turn) and
     reactive depth obstacle avoidance. Returns REACHED within kGpsArrivalM,
     REPLAN_TIMEOUT after a long leg (the FSM re-plans and resumes),
     FAULT_SERIAL on a write failure. */
  auto traverse_gps() -> TraverseResult {
    const double max_linear = drive_cmd.linear_x;
    const double max_angular = drive_cmd.angular_z;
    const double linear_deadband = 1.2;  // ESCs stall below ~1 m/s
    const double obstacle_stop_m = 1.6;
    const double goal_lat = current_waypoint.lat;
    const double goal_lon = current_waypoint.lon;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(120);
    auto last_log = std::chrono::steady_clock::now();

    for (;;) {
      if (!g_running) {
        stop_motors();
        return TraverseResult::FAULT_SERIAL; // treated as abort upstream
      }
      if (std::chrono::steady_clock::now() > deadline) {
        stop_motors();
        return TraverseResult::REPLAN_TIMEOUT; // FSM re-plans and resumes
      }

      struct tarzan::geodetic fix, raw;
      bool have;
      {
        std::lock_guard<std::mutex> lk(g_gps.m);
        have = g_gps.valid;
        fix = g_gps.fix;
        raw = g_gps.raw;
      }
      if (!have) {
        stop_motors();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }

      const double dist = geo_dist_m(fix.lat, fix.lon, goal_lat, goal_lon);
      if (dist < kGpsArrivalM) {
        stop_motors();
        return TraverseResult::REACHED;
      }
      const double brg = geo_bearing_deg(fix.lat, fix.lon, goal_lat, goal_lon);

      /* Heading from GPS course over a clean baseline (persists across legs). */
      if (!gps_have_ref_) {
        gps_ref_lat_ = fix.lat;
        gps_ref_lon_ = fix.lon;
        gps_have_ref_ = true;
      } else if (geo_dist_m(gps_ref_lat_, gps_ref_lon_, fix.lat, fix.lon) >
                 1.5) {
        gps_est_head_ =
            geo_bearing_deg(gps_ref_lat_, gps_ref_lon_, fix.lat, fix.lon);
        gps_have_heading_ = true;
        gps_ref_lat_ = fix.lat;
        gps_ref_lon_ = fix.lon;
      }

      double herr = 0.0;
      if (gps_have_heading_) {
        herr = brg - gps_est_head_;
        while (herr > 180.0)
          herr -= 360.0;
        while (herr < -180.0)
          herr += 360.0;
      }
      double linear = std::max(max_linear, linear_deadband);
      double angular = std::clamp(-(herr / 45.0) * max_angular, -max_angular,
                                  max_angular);

      /* Reactive obstacle avoidance (depth cloud, no SLAM). */
      const double oc = g_obs_center.load();
      if (oc < obstacle_stop_m) {
        const double ol = g_obs_left.load(), orr = g_obs_right.load();
        linear = 0.0;
        angular = (ol >= orr) ? max_angular : -max_angular;
      }

      const auto now = std::chrono::steady_clock::now();
      if (now - last_log > std::chrono::seconds(1)) {
        last_log = now;
        spdlog::info("GPS: lat {:.7f} lon {:.7f}  dist {:.1f} m  bearing {:.0f}"
                     "  course {}  herr {:.0f}  obstacle {}",
                     fix.lat, fix.lon, dist, brg,
                     gps_have_heading_ ? std::format("{:.0f}", gps_est_head_)
                                       : std::string("(est)"),
                     herr,
                     oc < 1e8 ? std::format("{:.1f}m", oc) : std::string("clear"));
        if (!gps_have_origin_) {
          gps_org_lat_ = fix.lat;
          gps_org_lon_ = fix.lon;
          gps_have_origin_ = true;
        }
        auto local = [&](double la, double lo) {
          const double e = (lo - gps_org_lon_) * M_PI / 180.0 *
                           std::cos(gps_org_lat_ * M_PI / 180.0) * EARTH_RADIUS;
          const double n = (la - gps_org_lat_) * M_PI / 180.0 * EARTH_RADIUS;
          return rerun::Position2D{(float)e, (float)n};
        };
        const double re = (fix.lon - gps_org_lon_) * M_PI / 180.0 *
                          std::cos(gps_org_lat_ * M_PI / 180.0) * EARTH_RADIUS;
        const double rn = (fix.lat - gps_org_lat_) * M_PI / 180.0 * EARTH_RADIUS;
        gps_track_.push_back(rerun::Position2D{(float)re, (float)rn});
        if (gps_track_.size() > 5000)
          gps_track_.erase(gps_track_.begin());
        rec.log("map/rover",
                rerun::Points2D({rerun::Position2D{(float)re, (float)rn}})
                    .with_radii({0.4f})
                    .with_colors({rerun::Color(0, 128, 255)}));
        rec.log("map/track", rerun::LineStrips2D(rerun::LineStrip2D(gps_track_)));
        /* The fixes as the board sent them, faint: the track above is the
           filtered position (gps_reader). Drawn raw, a rover standing still
           on 2026-12-04 looked like it was driving 20 m around. */
        gps_raw_pts_.push_back(local(raw.lat, raw.lon));
        if (gps_raw_pts_.size() > 5000)
          gps_raw_pts_.erase(gps_raw_pts_.begin());
        rec.log("map/gps_raw", rerun::Points2D(gps_raw_pts_)
                                   .with_radii({0.15f})
                                   .with_colors({rerun::Color(150, 150, 150)}));
        rec.log("map/waypoint", rerun::Points2D({local(goal_lat, goal_lon)})
                                    .with_radii({(float)kGpsArrivalM})
                                    .with_colors({rerun::Color(0, 220, 0)}));
        if (oc < 1e8 && gps_have_heading_) {
          const double hr = gps_est_head_ * M_PI / 180.0;
          rec.log("map/obstacle",
                  rerun::Points2D({rerun::Position2D{
                                      (float)(re + oc * std::sin(hr)),
                                      (float)(rn + oc * std::cos(hr))}})
                      .with_radii({0.5f})
                      .with_colors({rerun::Color(230, 0, 0)}));
        }
      }

      tarzan::tarzan_msg msg =
          tarzan::get_tarzan_msg((float)linear, (float)angular);
      if (drive_write(
              serial, msg, tarzan::TARZAN_MSG_LEN) !=
          serial::Error::WriteSuccess) {
        stop_motors();
        return TraverseResult::FAULT_SERIAL;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 10 Hz
    }
  }

  auto traverse() -> TraverseResult {
    if (gps_mode_)
      return traverse_gps();

    if (!current_path || current_path->empty()) {
      spdlog::warn("State Machine: Path is empty or invalid");
      return TraverseResult::REACHED;
    }
    const nav::Path &path = *current_path;

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);

    uint64_t previous = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    size_t waypoint_idx = 1;
    const double max_linear = drive_cmd.linear_x;
    double angular_z = 0.0;
    /* The configured maximum, held separately. Clamping against angular_z
       itself uses the previous output as this iteration's bound, which
       ratchets the command down to zero over a few waypoints. */
    const double max_angular = drive_cmd.angular_z;

    /* A waypoint counts as captured inside this, rather than inside one cell.
       The pose updates at 10 Hz and the rover covers 6 cm between updates at
       0.6 m/s, so a 10 cm capture radius is a coin toss -- miss it and the
       rover turns round to fetch a waypoint it has already driven through.
       Observed: waypoint 4 overshot by 0.5 m, a U-turn, and the rest of the
       leg driven backwards. */
    const double capture_radius = std::max(2.5 * map_.resolution(), 0.25);
    /* Beyond the capture radius, a waypoint behind the rover's beam is still
       done with: chasing it means turning round. This is the test the capture
       radius cannot do on its own, and it is what actually stops the U-turn. */
    const double behind_slack = 1.5;
    /* Stop driving forward and turn on the spot past this heading error.
       Driving and turning at once is what turns a heading error into an arc
       that overshoots the next waypoint. */
    const double turn_in_place_error = 0.6;
    /* Ease off within this distance of the waypoint being chased. */
    const double slow_radius = 0.6;

    /* Stall detection. The rover sat at one position to the centimetre for
       200 s across seven plan/traverse cycles, each ending in a 30 s
       REPLAN_TIMEOUT that mapped straight back to PLAN_PATH -- a stuck rover
       looked exactly like a slow one, forever. */
    const double stall_distance = 0.08;
    const auto stall_window = std::chrono::seconds(4);
    auto stall_epoch = std::chrono::steady_clock::now();
    double stall_x = 0.0, stall_y = 0.0;
    bool stall_ref_valid = false;

    /* Real-time GPS while driving. plan() only reads the fix once per leg, so
       during a long traverse there is otherwise no live position. The Tarzan
       streams geodetic continuously, so a read here returns the newest frame
       at once; done every ~1 s and non-fatal so it never stalls the control
       loop. Writes (drive commands) and reads use separate mutexes, so this
       does not block the 10 Hz command stream. */
    auto last_gps_log = std::chrono::steady_clock::now();

    while (waypoint_idx < path.size()) {
      if (std::chrono::steady_clock::now() > deadline)
        return TraverseResult::REPLAN_TIMEOUT;

      if (std::chrono::steady_clock::now() - last_gps_log >
          std::chrono::seconds(1)) {
        last_gps_log = std::chrono::steady_clock::now();
        struct tarzan::base_station_msg wire{};
        if (board_read(
                serial, &wire, tarzan::GEODETIC_MSG_LEN) ==
            serial::ReadSuccess) {
          const struct tarzan::geodetic g = tarzan::from_wire(wire);
          if (tarzan::has_fix(g)) {
            spdlog::info("GPS: lat {:.7f} lon {:.7f} head {:.1f}", g.lat, g.lon,
                         g.head);
            rec.log("GPS", rerun::TextLog(std::format(
                               "lat {:.7f} lon {:.7f} head {:.1f}", g.lat,
                               g.lon, g.head)));
          }
        }
      }

      if (backend_.status() != slam::Tracking::Tracking)
        return TraverseResult::FAULT_SLAM;

      slam::Pose pose;
      if (!poseState.get(pose)) {
        spdlog::error("State Machine : No pose available yet");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }

      /* the pose read no longer blocks on a queue, so pace the control loop
         here instead — otherwise this spins and floods the serial port */
      std::this_thread::sleep_for(std::chrono::milliseconds(20));

      /* The trip wire, in metres, from the same measured rover radius the
         planner keeps its paths clear by. It used to be three grid cells --
         0.30 m against a rover 0.53 m in radius -- so the rover could be in
         contact with a rock and still be told it had clearance. */
      if (map_.clearance(pose.x, pose.y) < planner_params_.rover_radius) {
        /* Tripping the wire leaves traverse(), and RECOVER_OBSTACLE pauses for
           half a second and plans again from the same pose against the same
           map -- which produces the same path, which trips the wire again.
           51 recoveries in one 5-minute run, none of them going anywhere.

           The stall detector below cannot see it, because every trip resets
           the loop it lives in. So the count is kept on the object instead:
           three trips inside the same 0.4 m and the rover backs out rather
           than replanning into the same rock a fourth time. */
        if (std::hypot(pose.x - last_trip_x_, pose.y - last_trip_y_) < 0.4)
          obstacle_trips_++;
        else
          obstacle_trips_ = 1;
        last_trip_x_ = pose.x;
        last_trip_y_ = pose.y;

        if (obstacle_trips_ >= 3) {
          spdlog::warn("State Machine: {} obstacle trips at ({:.2f}, {:.2f}) "
                       "-- backing out instead of replanning",
                       obstacle_trips_, pose.x, pose.y);
          obstacle_trips_ = 0;
          if (!escape_stall())
            return TraverseResult::FAULT_SERIAL;
        }
        return TraverseResult::REPLAN_OBSTACLE;
      }

      /* Has the rover actually moved? Anything that stops it -- wedged on a
         rock, a wheel dug in, a command that never reached the motors -- looks
         the same from here, and all of them need the same answer. */
      if (!stall_ref_valid) {
        stall_x = pose.x;
        stall_y = pose.y;
        stall_epoch = std::chrono::steady_clock::now();
        stall_ref_valid = true;
      } else if (std::hypot(pose.x - stall_x, pose.y - stall_y) >
                 stall_distance) {
        stall_x = pose.x;
        stall_y = pose.y;
        stall_epoch = std::chrono::steady_clock::now();
        /* Moving again, so whatever the last trip was about is behind us. */
        obstacle_trips_ = 0;
      } else if (std::chrono::steady_clock::now() - stall_epoch >
                 stall_window) {
        if (!escape_stall())
          return TraverseResult::FAULT_SERIAL;
        return TraverseResult::REPLAN_OBSTACLE;
      }

      double dx = path[waypoint_idx].x - pose.x;
      double dy = path[waypoint_idx].y - pose.y;
      double distance = std::sqrt(dx * dx + dy * dy);

      /* Captured, or already passed. The dot product is the rover's heading
         against the direction to the waypoint: negative means it is behind
         the beam, and no amount of driving forward will reach it. */
      const double ahead = std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy;
      if (distance < capture_radius ||
          (ahead < 0.0 && distance < behind_slack)) {
        waypoint_idx++;
        continue;
      }

      double target_yaw = std::atan2(dy, dx);
      double angular_error = utils::normalize_angle(target_yaw - pose.yaw);

      uint64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();

      if (std::abs(angular_error) < 0.01)
        angular_z = 0.0;
      else
        angular_z = std::clamp(
            control::computeCommand(pid_ctx, angular_error, now - previous),
            -max_angular, max_angular);
      previous = now;

      /* Speed follows the heading error and the distance left: turn on the
         spot while badly aimed, ease off approaching the waypoint, full speed
         only when pointed at it with room ahead. A constant forward command
         is what made every heading correction an overshooting arc. */
      double linear_x = 0.0;
      if (std::abs(angular_error) < turn_in_place_error) {
        const double aim = 1.0 - std::abs(angular_error) / turn_in_place_error;
        const double approach = std::clamp(distance / slow_radius, 0.3, 1.0);
        linear_x = max_linear * aim * approach;
      }

      tarzan::tarzan_msg msg =
          tarzan::get_tarzan_msg((float)linear_x, (float)angular_z);
      serial::Error err = drive_write(
          serial, msg, tarzan::TARZAN_MSG_LEN);
      if (err != serial::Error::WriteSuccess)
        return TraverseResult::FAULT_SERIAL;
      spdlog::debug("State Machine: writing drive cmd");
    }

    /* The last twist written is still in effect, so stop before handing the
       FSM back -- otherwise the rover coasts through the replan. */
    stop_motors();
    return TraverseResult::REACHED;
  }

  auto search_object() -> bool {
    if (!detector) {
      /* No model was loaded, so this search can only time out into partial
         credit. Say so once rather than 60 s of silence. */
      if (!warned_no_detector_) {
        spdlog::warn("search: no object detector loaded; the object waypoint "
                     "will fall through on the search timeout");
        warned_no_detector_ = true;
      }
      return false;
    }
    std::vector<zmq::message_t> msgs;
    if (!recv_latest(color_sub, msgs))
      return false;

    cv::Mat frame(480, 640, CV_8UC3, msgs[1].data());
    if (frame.empty())
      return false;

    auto detections = detector->detect(frame);
    if (!detections.empty()) {
      detector->drawBoundingBox(frame, detections);
      spdlog::info(std::format("search: {} detections", detections.size()));
    }

    auto img_data = reinterpret_cast<const uint8_t *>(frame.data);
    rec.log("search/frame",
            rerun::Image::from_rgb24(
                rerun::Collection<uint8_t>::borrow(img_data,
                                                   frame.total() * 3),
                {640, 480}));
    return !detections.empty();
  }

  auto search_aruco() -> bool {
    std::vector<zmq::message_t> msgs;
    if (!recv_latest(color_sub, msgs))
      return false;

    cv::Mat frame(480, 640, CV_8UC3, msgs[1].data());
    if (frame.empty())
      return false;

    const auto dict = aruco_dictionary();
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(frame, dict, corners, ids);

    if (!ids.empty()) {
      cv::aruco::drawDetectedMarkers(frame, corners, ids);
      spdlog::info(std::format("aruco: {} markers", ids.size()));
    }

    auto img_data = reinterpret_cast<const uint8_t *>(frame.data);
    rec.log("search/frame",
            rerun::Image::from_rgb24(
                rerun::Collection<uint8_t>::borrow(img_data,
                                                   frame.total() * 3),
                {640, 480}));

    if (ids.empty())
      return false;
    if (current_waypoint.aruco_id < 0)
      return true;
    for (int id : ids)
      if (id == current_waypoint.aruco_id)
        return true;
    return false;
  }

  auto approach() -> ApproachResult {
    if (current_waypoint.type == WaypointType::GPS_OBJECT && !detector)
      return ApproachResult::LOST_TARGET;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    int lost_frames = 0;
    uint64_t previous = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();

    while (std::chrono::steady_clock::now() < deadline) {
      std::vector<zmq::message_t> msgs;
      if (!recv_latest(color_sub, msgs))
        continue;

      cv::Mat frame(480, 640, CV_8UC3, msgs[1].data());
      if (frame.empty())
        continue;

      float center_x = -1.0f;
      float bbox_area = 0.0f;
      float bbox_min_x = 0.0f, bbox_max_x = 0.0f;
      float bbox_min_y = 0.0f, bbox_max_y = 0.0f;

      if (current_waypoint.type == WaypointType::GPS_ARUCO) {
        const auto dict = aruco_dictionary();
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(frame, dict, corners, ids);
        for (size_t i = 0; i < ids.size(); i++) {
          if (current_waypoint.aruco_id < 0 ||
              ids[i] == current_waypoint.aruco_id) {
            bbox_min_x = bbox_max_x = corners[i][0].x;
            bbox_min_y = bbox_max_y = corners[i][0].y;
            for (auto &p : corners[i]) {
              bbox_min_x = std::min(bbox_min_x, p.x);
              bbox_max_x = std::max(bbox_max_x, p.x);
              bbox_min_y = std::min(bbox_min_y, p.y);
              bbox_max_y = std::max(bbox_max_y, p.y);
            }
            center_x = (bbox_min_x + bbox_max_x) / 2.0f;
            bbox_area = (bbox_max_x - bbox_min_x) * (bbox_max_y - bbox_min_y);
            break;
          }
        }
      } else {
        auto detections = detector->detect(frame);
        if (!detections.empty()) {
          auto &b = detections[0].box;
          bbox_min_x = b.x;
          bbox_max_x = b.x + b.width;
          bbox_min_y = b.y;
          bbox_max_y = b.y + b.height;
          center_x = b.x + b.width / 2.0f;
          bbox_area = b.area();
        }
      }

      if (center_x < 0) {
        if (++lost_frames > 30)
          return ApproachResult::LOST_TARGET;
        continue;
      }
      lost_frames = 0;

      /* When to stop. This used to be "bbox > 25% of frame ~ within 2m",
         and no approach in any recorded run ever satisfied it: a tag on a
         post above the camera climbs the image as the rover closes on it,
         and the sim's left the top of the frame at about 20 %, at which
         point ArUco -- which needs all four corners -- stopped seeing it and
         thirty frames later the approach was LOST_TARGET with the rover a
         metre from the post and the tag out of view for good. On the real
         rover it is worse: a URC 20 cm tag covers 25 % of a 640x480 frame
         at 0.45 m, which is the post.

         For a tag the size is known, so the range is known: a marker
         `marker_size_m` wide that spans `px` pixels is fx * size / px away.
         The longer side of the box is used so an oblique view, which
         shrinks the width and not the height, does not read as further.
         Stop at approach_stop_m, inside the 2 m URC asks for. */
      bool arrived = false;
      float range_m = -1.0f;
      if (current_waypoint.type == WaypointType::GPS_ARUCO) {
        const float px = std::max(bbox_max_x - bbox_min_x, bbox_max_y - bbox_min_y);
        range_m = camera_fx * marker_size_m / std::max(px, 1.0f);
        arrived = range_m <= approach_stop_m;
      } else {
        /* An object's size is not known, so the frame fraction stays for
           it, lowered to something a bottle or a mallet can reach before
           the rover is on top of it. */
        arrived = bbox_area > 640.0f * 480.0f * 0.15f;
      }
      /* Either way, a target at the *top or bottom* of the frame while
         already close is the same thing: the rover cannot get nearer
         without losing sight of it. That covers a post taller than this one
         or a camera mounted lower, and is what a tag going out of the top
         of the view looks like the frame before it does. The sides are
         different -- a tag at the side of the frame is what the search
         scan hands over, and a turn fixes that -- so they do not count.
         The margin is the white border the detector needs intact. */
      constexpr float kEdgePx = 24.0f;
      const bool at_edge = bbox_min_y <= kEdgePx || bbox_max_y >= 480.0f - kEdgePx;
      const bool near_enough = range_m >= 0.0f ? range_m <= kUrcStopDistanceM
                                               : bbox_area > 640.0f * 480.0f * 0.075f;
      if (at_edge && near_enough)
        arrived = true;
      if (arrived) {
        spdlog::info("approach: arrived, target {} px wide, range {:.2f} m",
                     bbox_max_x - bbox_min_x, range_m);
        return ApproachResult::ARRIVED;
      }

      /* Positive angular_z turns the rover left (it is the yaw rate, the
         same convention traverse() steers by), so the error has to be
         positive when the target is left of centre -- image x runs the
         other way. With the sign the old way round the rover steered away
         from every marker it found and lost it within 30 frames. */
      float error = (320.0f - center_x) / 320.0f;
      uint64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();
      double angular_z =
          std::clamp(control::computeCommand(pid_ctx, error, now - previous),
                     (double)(-drive_cmd.angular_z),
                     (double)drive_cmd.angular_z);
      previous = now;

      tarzan::tarzan_msg msg =
          tarzan::get_tarzan_msg(drive_cmd.linear_x * 0.5, angular_z);
      serial::Error err = drive_write(
          serial, msg, tarzan::TARZAN_MSG_LEN);
      if (err != serial::Error::WriteSuccess)
        return ApproachResult::FAULT_SERIAL;
    }
    return ApproachResult::LOST_TARGET;
  }

  /* How long plan() waits for the Nucleo to report a fix before calling the
     link faulty. Frames still arriving, just without a position, is the
     receiver still acquiring; FAULT_SERIAL retries after that, so a cold
     receiver gets a few minutes in all before the mission aborts. */
  std::chrono::seconds gps_fix_timeout{30};

  /* The newest fix the Nucleo has, waited for if it has none yet. A dead
     link -- nothing arriving, or frames that do not decode -- is reported as
     the link error it is; frames that arrive without a fix are waited on,
     motors stopped, until the deadline. plan() used to take the first frame
     it got: with the receiver still cold that was lat 0 lon 0, a goal ten
     thousand kilometres away, clamped to one hop in a meaningless direction
     and driven. */
  auto read_fix(struct tarzan::geodetic &fix) -> bool {
    const auto started = std::chrono::steady_clock::now();
    auto next_log = started;
    bool stopped = false;
    for (;;) {
      struct tarzan::base_station_msg wire{};
      serial::Error err = board_read(
          serial, &wire, tarzan::GEODETIC_MSG_LEN);
      if (err != serial::ReadSuccess) {
        spdlog::error("plan: {}", serial::get_error(err));
        return false;
      }
      /* Wire fix (deg * 1e9 int64) -> logical fix (degrees). */
      const struct tarzan::geodetic fix_now = tarzan::from_wire(wire);
      if (tarzan::has_fix(fix_now)) {
        fix = fix_now;
        tele_fix(fix_now);
        spdlog::info("GPS: lat {:.7f} lon {:.7f} alt {:.1f} head {:.1f}",
                     fix_now.lat, fix_now.lon, fix_now.alt, fix_now.head);
        rec.log("GPS", rerun::TextLog(std::format(
                            "lat {:.7f} lon {:.7f} head {:.1f}", fix_now.lat,
                            fix_now.lon, fix_now.head)));
        return true;
      }
      /* The last twist written may still be in effect: REPLAN_TIMEOUT hands
         straight back to PLAN_PATH without stopping. */
      if (!stopped) {
        stop_motors();
        stopped = true;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now - started > gps_fix_timeout) {
        spdlog::error("plan: no GPS fix in {} s (Tarzan reports lat {} lon {} "
                      "head {})",
                      gps_fix_timeout.count(), fix_now.lat, fix_now.lon,
                      fix_now.head);
        return false;
      }
      if (now >= next_log) {
        spdlog::warn("plan: waiting for a GPS fix (Tarzan reports lat {} "
                     "lon {} head {})",
                     fix_now.lat, fix_now.lon, fix_now.head);
        next_log = now + std::chrono::seconds(5);
      }
    }
  }

  /* One non-blocking GPS read: the newest frame if one is buffered, converted
     to a logical fix. Returns false on no valid frame this call. */
  auto read_one_fix(struct tarzan::geodetic &fix) -> bool {
    struct tarzan::base_station_msg wire{};
    if (board_read(
            serial, &wire, tarzan::GEODETIC_MSG_LEN) != serial::ReadSuccess)
      return false;
    fix = tarzan::from_wire(wire);
    return tarzan::has_fix(fix);
  }

  /* Ground distance, metres, equirectangular -- the same model get_local_goal
     and the Tarzan bridge use, so the round trip is consistent. */
  static auto gps_distance_m(double lat1, double lon1, double lat2, double lon2)
      -> double {
    const double dLat = DEG2RAD(lat2 - lat1), dLon = DEG2RAD(lon2 - lon1);
    const double xe = dLon * std::cos(DEG2RAD(lat1)) * EARTH_RADIUS;
    const double yn = dLat * EARTH_RADIUS;
    return std::sqrt(xe * xe + yn * yn);
  }

  /* Compass bearing from 1 to 2: 0 = north, 90 = east, clockwise, [0,360). */
  static auto gps_bearing_deg(double lat1, double lon1, double lat2,
                              double lon2) -> double {
    const double dLat = DEG2RAD(lat2 - lat1), dLon = DEG2RAD(lon2 - lon1);
    const double xe = dLon * std::cos(DEG2RAD(lat1)) * EARTH_RADIUS;
    const double yn = dLat * EARTH_RADIUS;
    double b = std::atan2(xe, yn) * 180.0 / M_PI;
    if (b < 0.0)
      b += 360.0;
    return b;
  }

  /* GPS-only navigation. SLAM cannot hold tracking on open low-texture ground,
     so this steers by GPS alone: it heads for the bearing from the current fix
     to the waypoint and stops within arrival_m. There is no compass, and the
     Tarzan's headMot is unreliable below walking pace, so heading is estimated
     from the rover's own GPS course -- the bearing between where it was
     heading_step_m ago and where it is now. Commands stream continuously at
     10 Hz (no stall/back-off logic and no SLAM), so the motion is smooth
     rather than the bursty reverse the SLAM stall detector produced. Open
     ground only: obstacle avoidance needs the map, which needs SLAM. */
  auto navigate_gps() -> int {
    const double arrival_m = 2.0;      // URC scores within 2 m
    const double heading_step_m = 1.5; // clean baseline for a GPS course
    const double max_linear = drive_cmd.linear_x;   // e.g. 1.5 m/s
    const double max_angular = drive_cmd.angular_z;  // e.g. 5.0 rad/s
    const double linear_deadband = 1.2;              // ESCs stall below ~1 m/s
    const auto wp_timeout = std::chrono::seconds(180);

    /* A background reader keeps the newest fix, so the 10 Hz drive loop never
       blocks on a serial read. Reading in the loop was starving the command
       stream (a read can wait seconds), the ESCs timed out, and the wheels
       moved in bursts. Reads use read_mtx and writes use write_mtx, so the
       reader thread and the drive loop do not contend. */
    struct SharedFix {
      std::mutex m;
      struct tarzan::geodetic fix{};
      bool valid = false;
    } shared;
    std::atomic<bool> reading{true};
    std::thread gps_thread([&] {
      /* The GPS module glitches: now and then it reports a position tens of
         metres off, which (untrusted) made the rover "arrive" 30 m early and
         wander. The rover cannot physically move more than ~2 m/s, so a fix
         that jumps more than that (plus a noise margin) since the last good
         one is a glitch and is dropped. If many in a row disagree, the module
         has genuinely re-fixed (or we had a bad reference), so one is accepted
         to resync rather than freezing on a stale point. */
      struct tarzan::geodetic last{};
      bool have_last = false;
      auto last_t = std::chrono::steady_clock::now();
      int rejects = 0;
      while (reading.load() && g_running) {
        struct tarzan::geodetic f;
        if (!read_one_fix(f))
          continue;
        const auto now = std::chrono::steady_clock::now();
        if (have_last) {
          const double dt = std::chrono::duration<double>(now - last_t).count();
          const double jump = gps_distance_m(last.lat, last.lon, f.lat, f.lon);
          const double max_jump = 2.0 * dt + 8.0; // m: rover speed + GPS noise
          if (jump > max_jump && rejects < 8) {
            rejects++;
            spdlog::warn("GPS: rejecting glitch fix ({:.0f} m jump)", jump);
            continue;
          }
        }
        rejects = 0;
        last = f;
        last_t = now;
        have_last = true;
        std::lock_guard<std::mutex> lk(shared.m);
        shared.fix = f;
        shared.valid = true;
      }
    });

    /* A 2D map for Rerun so the navigation is actually visible (SLAM is off in
       this mode, so there is no occupancy grid). Everything is in metres in a
       local east/north frame fixed on the first fix: the rover's live position,
       the track it has driven, the waypoints, and any detected obstacle. */
    bool have_origin = false;
    double org_lat = 0, org_lon = 0;
    std::vector<rerun::Position2D> track;
    auto to_local = [&](double lat, double lon) -> rerun::Position2D {
      const double e = DEG2RAD(lon - org_lon) * std::cos(DEG2RAD(org_lat)) *
                       EARTH_RADIUS;
      const double n = DEG2RAD(lat - org_lat) * EARTH_RADIUS;
      return rerun::Position2D{(float)e, (float)n};
    };

    int result = 1;
    while (load_waypoint()) {
      const double goal_lat = current_waypoint.lat;
      const double goal_lon = current_waypoint.lon;
      spdlog::info("GPS nav: heading to waypoint lat {:.7f} lon {:.7f}",
                   goal_lat, goal_lon);
      signal_led(LedColor::BLUE);

      bool have_ref = false;
      double ref_lat = 0, ref_lon = 0;
      bool have_heading = false;
      double est_head = 0;
      const auto started = std::chrono::steady_clock::now();
      auto last_log = started;
      bool interrupted = false;
      int near_count = 0; // consecutive in-range fixes, to debounce arrival

      /* FSM-style state readout for the log and Rerun: GPS nav has its own
         phases (no taskflow FSM here), and this surfaces them. */
      std::string nav_state;
      auto set_state = [&](const std::string &s) {
        if (s != nav_state) {
          nav_state = s;
          spdlog::info("STATE: {}", s);
          rec.log("state", rerun::TextLog(s));
        }
      };

      for (;;) {
        if (!g_running) {
          stop_motors();
          interrupted = true;
          break;
        }

        struct tarzan::geodetic fix;
        bool have_fix;
        {
          std::lock_guard<std::mutex> lk(shared.m);
          have_fix = shared.valid;
          fix = shared.fix;
        }
        if (!have_fix) { // no fix yet -- hold still until the reader has one
          set_state("WAITING_GPS");
          stop_motors();
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
          continue;
        }

        const double dist =
            gps_distance_m(fix.lat, fix.lon, goal_lat, goal_lon);
        const double brg =
            gps_bearing_deg(fix.lat, fix.lon, goal_lat, goal_lon);

        /* Arrival is debounced: three fixes in a row inside arrival_m. The
           glitch filter already drops wild jumps, and this guards the rest --
           one noisy fix that happens to land near the goal will not end the
           leg 30 m short. */
        if (dist < arrival_m) {
          if (++near_count >= 3) {
            set_state("REACHED");
            stop_motors();
            spdlog::info("GPS nav: reached waypoint ({:.1f} m)", dist);
            signal_led(LedColor::GREEN);
            break;
          }
        } else {
          near_count = 0;
        }
        if (std::chrono::steady_clock::now() - started > wp_timeout) {
          stop_motors();
          spdlog::warn("GPS nav: timeout on this waypoint ({:.1f} m short)",
                       dist);
          break;
        }

        /* Heading from the rover's own GPS course, over a clean baseline. */
        if (!have_ref) {
          ref_lat = fix.lat;
          ref_lon = fix.lon;
          have_ref = true;
        } else if (gps_distance_m(ref_lat, ref_lon, fix.lat, fix.lon) >
                   heading_step_m) {
          est_head = gps_bearing_deg(ref_lat, ref_lon, fix.lat, fix.lon);
          have_heading = true;
          ref_lat = fix.lat;
          ref_lon = fix.lon;
        }

        /* Continuous forward + proportional steering. It never stops to turn,
           so the command stream and the motion stay smooth and the rover keeps
           moving -- which keeps its GPS course (the only heading source) fresh.
           At 1.5 m/s and 5 rad/s a diff-drive arcs in ~0.3 m, tight enough to
           correct any error while driving. Before a course exists it just goes
           straight to establish one. */
        double herr = 0.0;
        if (have_heading) {
          herr = brg - est_head;
          while (herr > 180.0)
            herr -= 360.0;
          while (herr < -180.0)
            herr += 360.0;
        }
        double linear = std::max(max_linear, linear_deadband);
        double angular = std::clamp(-(herr / 45.0) * max_angular, -max_angular,
                                    max_angular);

        /* Obstacle override (SLAM-free, from the depth cloud). If something is
           within obstacle_stop_m straight ahead, stop driving and turn in place
           toward the clearer side until the centre is open again, then the GPS
           steering above resumes. Commands keep streaming (angular != 0), so
           the ESCs stay armed. Open-ground avoidance -- it steers around a lone
           obstacle, not through a maze. */
        const double obstacle_stop_m = 1.6;
        const double obs_c = g_obs_center.load();
        if (obs_c < obstacle_stop_m) {
          const double obs_l = g_obs_left.load();
          const double obs_r = g_obs_right.load();
          linear = 0.0;
          angular = (obs_l >= obs_r) ? max_angular   // left clearer -> turn left
                                     : -max_angular;  // right clearer -> turn right
          set_state("AVOID_OBSTACLE");
        } else if (!have_heading) {
          set_state("ESTABLISH_HEADING");
        } else if (std::fabs(herr) > 45.0) {
          set_state("TURN_TO_BEARING");
        } else {
          set_state("DRIVE_TO_WAYPOINT");
        }

        const auto now = std::chrono::steady_clock::now();
        if (now - last_log > std::chrono::seconds(1)) {
          last_log = now;
          const double oc = g_obs_center.load();
          spdlog::info(
              "GPS: lat {:.7f} lon {:.7f}  dist {:.1f} m  bearing {:.0f}  "
              "course {}  herr {:.0f}  obstacle {}",
              fix.lat, fix.lon, dist, brg,
              have_heading ? std::format("{:.0f}", est_head)
                           : std::string("(est)"),
              herr,
              oc < 1e8 ? std::format("{:.1f} m ahead", oc)
                       : std::string("clear"));
          rec.log("GPS", rerun::TextLog(std::format(
                             "lat {:.7f} lon {:.7f} dist {:.1f}m bearing {:.0f}",
                             fix.lat, fix.lon, dist, brg)));

          /* 2D map view (metres, east/north from the first fix). */
          if (!have_origin) {
            org_lat = fix.lat;
            org_lon = fix.lon;
            have_origin = true;
          }
          const double rover_e =
              DEG2RAD(fix.lon - org_lon) * std::cos(DEG2RAD(org_lat)) *
              EARTH_RADIUS;
          const double rover_n = DEG2RAD(fix.lat - org_lat) * EARTH_RADIUS;
          track.push_back(rerun::Position2D{(float)rover_e, (float)rover_n});
          if (track.size() > 5000)
            track.erase(track.begin());

          rec.log("map/rover",
                  rerun::Points2D({rerun::Position2D{(float)rover_e,
                                                     (float)rover_n}})
                      .with_radii({0.4f})
                      .with_colors({rerun::Color(0, 128, 255)}));
          rec.log("map/track", rerun::LineStrips2D(rerun::LineStrip2D(track)));
          rec.log("map/waypoint",
                  rerun::Points2D({to_local(goal_lat, goal_lon)})
                      .with_radii({(float)arrival_m})
                      .with_colors({rerun::Color(0, 220, 0)}));
          if (oc < 1e8 && have_heading) {
            const double hr = est_head * M_PI / 180.0; // compass -> rad
            rec.log("map/obstacle",
                    rerun::Points2D({rerun::Position2D{
                                        (float)(rover_e + oc * std::sin(hr)),
                                        (float)(rover_n + oc * std::cos(hr))}})
                        .with_radii({0.5f})
                        .with_colors({rerun::Color(230, 0, 0)}));
          }
        }

        tarzan::tarzan_msg msg =
            tarzan::get_tarzan_msg((float)linear, (float)angular);
        drive_write(serial, msg,
                                                     tarzan::TARZAN_MSG_LEN);
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 10 Hz
      }

      if (interrupted) {
        result = 0;
        break;
      }
    }

    reading.store(false);
    if (gps_thread.joinable())
      gps_thread.join();
    stop_motors();
    spdlog::info("GPS nav: done");
    return result; // fsm::run convention: 1 = done, 0 = abort
  }
  auto plan() -> PlanResult {
    /* GPS mode: no OMPL, no SLAM map. Just check we have a fix and whether the
       current waypoint is already within arrival range (AT_GOAL -> the FSM goes
       to WAYPOINT_REACHED for a gps leg, or SEARCH for an aruco/object leg);
       otherwise PATH_FOUND and traverse() drives there by GPS. */
    if (gps_mode_) {
      struct tarzan::geodetic fix;
      bool have;
      {
        std::lock_guard<std::mutex> lk(g_gps.m);
        have = g_gps.valid;
        fix = g_gps.fix;
      }
      if (!have) {
        spdlog::warn("plan (GPS): no fix yet");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        return PlanResult::NO_PATH; // not a serial fault; RECOVER_PLAN retries
      }
      const double dist = geo_dist_m(fix.lat, fix.lon, current_waypoint.lat,
                                     current_waypoint.lon);
      if (dist < kGpsArrivalM)
        return PlanResult::AT_GOAL;
      return PlanResult::PATH_FOUND;
    }

    slam::Pose pose;
    if (!poseState.get(pose)) {
      spdlog::error("plan: unable to fetch pose");
      return PlanResult::FAULT;
    }

    struct tarzan::geodetic fix;
    if (!read_fix(fix))
      return PlanResult::FAULT;

    double target_latitude = current_waypoint.lat;
    double target_longitude = current_waypoint.lon;

    double dLat = DEG2RAD(target_latitude - fix.lat);
    double dLon = DEG2RAD(target_longitude - fix.lon);
    double x_east = dLon * std::cos(DEG2RAD(fix.lat)) * EARTH_RADIUS;
    double y_north = dLat * EARTH_RADIUS;
    double total_distance = std::sqrt((x_east * x_east) + (y_north * y_north));

    if (total_distance < 2.0)
      return PlanResult::AT_GOAL;

    auto [local_x, local_y] =
        get_local_goal(fix, target_latitude, target_longitude, pose);

    /* Every failure in a row halves the hop. A goal that landed behind a
       boulder field is retried a little nearer each time until the planner
       can see a way to it; a success puts the full reach back. */
    if (plan_failures_ > 0) {
      const double scale = std::pow(0.5, std::min(plan_failures_, 3));
      local_x = pose.x + (local_x - pose.x) * scale;
      local_y = pose.y + (local_y - pose.y) * scale;
    }

    auto path = planner_.plan({pose.x, pose.y}, {local_x, local_y});
    if (!path) {
      plan_failures_++;
      /* Which end refused matters and the old line did not say. A* will not
         leave a start cell inside safety_margin of an obstacle, and it will
         not accept a goal in one either, and the two want completely
         different answers -- back out, versus pick a different goal. */
      spdlog::warn("State Machine: no path from ({:.2f}, {:.2f}) "
                   "[clearance {:.2f} m, occupied={}] to ({:.2f}, {:.2f}) "
                   "[clearance {:.2f} m, occupied={}], margin {:.2f} m",
                   pose.x, pose.y, map_.clearance(pose.x, pose.y),
                   map_.occupied(pose.x, pose.y), local_x, local_y,
                   map_.clearance(local_x, local_y),
                   map_.occupied(local_x, local_y),
                   planner_params_.safety_margin);
      return PlanResult::NO_PATH;
    }

    plan_failures_ = 0;
    current_path = std::move(path);
    return PlanResult::PATH_FOUND;
  }

  /* Obstacle trips that produced no movement, and where the last one was.
     traverse() returns on every trip, so this cannot live in its loop. */
  int obstacle_trips_ = 0;
  double last_trip_x_ = 1e9, last_trip_y_ = 1e9;
  /* Consecutive plan() calls that found nothing; scales the next hop. */
  int plan_failures_ = 0;
  bool warned_no_detector_ = false;

public:
  nav::OccupancyMap &map_;
  nav::Planner &planner_;
  /* Kept alongside the planner because get_local_goal has to size the local
     goal against the same margin the planner will demand of the path. */
  nav::PlannerParams planner_params_;
  struct control::Pid *pid_ctx;
  boost::asio::serial_port *serial;
  utils::SharedLatest<struct slam::Pose> &poseState;
  tarzan::DiffDriveTwist drive_cmd;
  slam::Backend &backend_;
  std::optional<nav::Path> current_path;
  std::queue<Waypoint> waypoints;
  zmq::socket_t &color_sub;
  const rerun::RecordingStream &rec;
  YOLO8Detector *detector;
  /* What approach() ranges a tag with: the colour camera's focal length in
     pixels (from the SLAM config's Camera.fx, the same number stella tracks
     on), the printed size of the ArUco pattern, and how far from it to
     stop. URC prints 20 cm tags; the sim's board carries a 0.336 m one. */
  float camera_fx = 617.0f;
  float marker_size_m = 0.20f;
  float approach_stop_m = 1.5f;
  /* FSM-over-GPS: drive the legs by GPS (no SLAM), keeping the FSM's waypoint
     types, ArUco search/approach and recovery. Set from --gps_nav. */
  bool gps_mode_ = false;
  static constexpr double kGpsArrivalM = 2.0; // URC scores within 2 m
  /* Persistent GPS-nav state (across legs): the course-over-ground heading
     estimate and the Rerun map's origin + track. Heading is the rover's real
     physical heading, continuous over the whole mission, so it is not reset
     per waypoint. */
  bool gps_have_ref_ = false;
  double gps_ref_lat_ = 0, gps_ref_lon_ = 0;
  bool gps_have_heading_ = false;
  double gps_est_head_ = 0;
  bool gps_have_origin_ = false;
  double gps_org_lat_ = 0, gps_org_lon_ = 0;
  std::vector<rerun::Position2D> gps_track_;   // filtered position
  std::vector<rerun::Position2D> gps_raw_pts_; // fixes as read

  /* Retry counts and search deadlines are fsm::run()'s bookkeeping now; this
     only tracks the current state so aborts can name where they happened. */
  State current_state = State::BOOT;
  Waypoint current_waypoint{};

  StateMachine(nav::OccupancyMap &map, nav::Planner &planner,
               const nav::PlannerParams &planner_params,
               struct control::Pid *pid, boost::asio::serial_port *ser,
               utils::SharedLatest<struct slam::Pose> &pose_state,
               tarzan::DiffDriveTwist cmd, slam::Backend &backend,
               zmq::socket_t &csub, const rerun::RecordingStream &r,
               YOLO8Detector *det)
      : map_(map), planner_(planner), planner_params_(planner_params),
        pid_ctx(pid), serial(ser), poseState(pose_state), drive_cmd(cmd),
        backend_(backend), color_sub(csub), rec(r), detector(det) {};

  /* The graph itself is in include/fsm.hpp, shared with test/fsm_test.cpp. */
  auto run() -> int { return fsm::run(*this); }
};

int main(int argc, char *argv[]) {

  spdlog::set_level(spdlog::level::info);

  po::options_description desc("Allowed Options");
  desc.add_options()("help", "produce help message")(
      "serial", po::value<std::string>(), "serial port")(
      "br", po::value<int>(), "baudrate")(
      "rerun_ip", po::value<std::string>(), "rerun viewer ip")(
      "gridmap_config", po::value<std::string>(), "gridmap parameters file")(
      "p", po::value<double>(), "proportional gain")(
      "i", po::value<double>(), "integral gain")(
      "d", po::value<double>(), "differential gain")(
      "gnss", po::value<std::string>(), "file path of gnss targets")(
      "linear", po::value<float>(), "max linear velocity")(
      "angular", po::value<float>(), "max angular velocity")(
      "yolo_model", po::value<std::string>()->default_value(""),
      "path to YOLO ONNX model. Optional: without one, object waypoints "
      "cannot be detected and fall through on the search timeout")(
      "yolo_labels", po::value<std::string>()->default_value(""),
      "path to YOLO class labels")(
      "sim", po::bool_switch(),
      "simulation mode: frames come from an external publisher (the Webots "
      "mario_bridge controller) instead of an attached RealSense")(
      "zmq_endpoint", po::value<std::string>()->default_value("inproc://realsense"),
      "frame transport endpoint; must not be inproc:// when --sim is set")(
      "slam_config", po::value<std::string>()->default_value("stellaconf.yaml"),
      "stella_vslam camera config")(
      "slam_vocab", po::value<std::string>()->default_value("orb_vocab.fbow"),
      "stella_vslam ORB vocabulary")(
      "cloud_source", po::value<std::string>()->default_value("depth"),
      "which cloud the occupancy map is built from: 'depth' (the RGB-D "
      "camera's 55-degree wedge) or 'lidar' (the 360-degree scanner). The "
      "lidar needs sensor.lidar_offset in the gridmap config.")(
      "marker_size", po::value<float>()->default_value(0.20f),
      "printed width of the ArUco pattern in metres (URC: 0.20; the sim's "
      "board carries 0.336). approach() ranges the tag from it.")(
      "approach_stop", po::value<float>()->default_value(1.5f),
      "how far from an ArUco post to stop, metres. URC scores inside 2.0.")(
      "imu_heading", po::value<bool>()->default_value(true),
      "real camera only: while SLAM is not tracking, turn the map with the "
      "D435i's gyro instead of painting every view into SLAM's last heading "
      "(one wedge); before SLAM's first pose, map at the origin on the gyro. "
      "Position still comes only from SLAM.")(
      "imu_level", po::bool_switch(),
      "real camera only: level the cloud by gravity from the D435i's "
      "accelerometer before mapping. For a camera held by hand or stood on "
      "a bench; leave off on the rover, where heights should be relative "
      "to the ground the rover stands on.")(
      "max_motor", po::value<float>()->default_value(0.5f),
      "hard limit on |linear| m/s of every drive command sent to the "
      "Tarzan, whatever --linear or any controller asks for.")(
      "obs_z_min", po::value<float>()->default_value(0.25f),
      "obstacle scan ignores points nearer than this, m (camera forward).")(
      "obs_y_hi", po::value<float>()->default_value(0.35f),
      "obstacle scan ignores points more than this far below the camera, m "
      "(keeps the ground out).")(
      "max_turn", po::value<float>()->default_value(1.0f),
      "hard limit on |angular| rad/s of every drive command.")(
      "min_linear", po::value<float>()->default_value(0.0f),
      "raise any non-zero |linear| below this up to it (motor dead band); "
      "0 = off.")(
      "min_turn", po::value<float>()->default_value(0.0f),
      "raise any non-zero |angular| below this up to it (motor dead band); "
      "0 = off.")(
      "log_level", po::value<std::string>()->default_value("info"),
      "info, or debug for every drive command and board packet, or trace")(
      "telemetry_ms", po::value<int>()->default_value(500),
      "print a telemetry block this often, ms: FSM state, the drive command "
      "sent to the Tarzan, SLAM status and pose, GPS, distance and bearing "
      "to the waypoint, depth obstacles and the map's ground plane. Also "
      "logged to Rerun as 'telemetry'. 0 turns it off.")(
      "gps_nav", po::bool_switch(),
      "steer by GPS alone (no SLAM): head for each waypoint's bearing and stop "
      "within 2 m. Use outdoors where stella_vslam cannot hold tracking; open "
      "ground only, since obstacle avoidance needs the SLAM-built map.");

  po::variables_map vm;
  po::store(po::parse_command_line(argc, argv, desc), vm);
  po::notify(vm);

  if (vm.count("help")) {
    std::cout << desc << "\n";
    return 1;
  }

  if (const auto lvl = spdlog::level::from_str(vm["log_level"].as<std::string>());
      lvl != spdlog::level::off)
    spdlog::set_level(lvl);
  else
    spdlog::warn("--log_level {}: not a level, staying at info",
                 vm["log_level"].as<std::string>());

  /* Everything below reads these with vm[...].as<>(), which throws on a
     missing option rather than telling you which one you forgot. */
  for (const char *opt : {"serial", "br", "rerun_ip", "gridmap_config", "p",
                          "i", "d", "gnss", "linear", "angular"}) {
    if (!vm.count(opt)) {
      spdlog::error("Missing required option: --{}", opt);
      return -1;
    }
  }

  const std::string cloud_source = vm["cloud_source"].as<std::string>();
  if (cloud_source != "depth" && cloud_source != "lidar") {
    spdlog::error("--cloud_source must be 'depth' or 'lidar', got {}",
                  cloud_source);
    return -1;
  }
  const bool use_lidar = cloud_source == "lidar";

  /* In sim the Webots mario_bridge controller owns the PUB socket, so frames
     have to cross a process boundary -- inproc:// cannot reach it. */
  const bool sim_mode = vm["sim"].as<bool>();
  /* GPS-only navigation does not use SLAM, so in that mode the heavy
     stella_vslam tracking thread is never started -- the single biggest CPU
     cost on the LattePanda. The depth cloud is still captured and the mapping
     thread still scans it for obstacles (that runs before the pose check), so
     obstacle avoidance survives. */
  const bool gps_nav = vm["gps_nav"].as<bool>();
  g_max_motor.store(std::abs(vm["max_motor"].as<float>()));
  g_max_turn.store(std::abs(vm["max_turn"].as<float>()));
  g_obs_z_min.store(vm["obs_z_min"].as<float>());
  g_obs_y_hi.store(vm["obs_y_hi"].as<float>());
  g_min_linear.store(std::abs(vm["min_linear"].as<float>()));
  g_min_turn.store(std::abs(vm["min_turn"].as<float>()));
  spdlog::info("Drive commands: linear up to {:.2f} m/s (minimum {:.2f}), "
               "angular up to {:.2f} rad/s (minimum {:.2f})",
               g_max_motor.load(), g_min_linear.load(), g_max_turn.load(),
               g_min_turn.load());
  const std::string zmq_endpoint = vm["zmq_endpoint"].as<std::string>();
  if (sim_mode && zmq_endpoint.rfind("inproc://", 0) == 0) {
    spdlog::error("--sim needs an inter-process --zmq_endpoint "
                  "(e.g. tcp://127.0.0.1:5599), got {}",
                  zmq_endpoint);
    return -1;
  }

  /* zmq vars */
  zmq::context_t ctx(1);
  zmq::socket_t pub(ctx, ZMQ_PUB);
  zmq::socket_t slam_sub(ctx, ZMQ_SUB);
  zmq::socket_t mapping_sub(ctx, ZMQ_SUB);
  zmq::socket_t color_sub(ctx, ZMQ_SUB);

  /* realsense vars */
  struct utils::rs_config realsense_config{
      .height = 480, .width = 640, .fps = 30, .enable_imu = false};
  struct utils::rs_handler *rs_ptr = nullptr;

  /* slam vars.

     Held as a Backend, so which SLAM system this is stops being visible past
     this line. Swapping in AirSlamBackend is a change to this construction
     and to how the RealSense is configured -- backend->wants() says which
     pair of images it needs -- and to nothing else. See
     docs/AIRSLAM_INTEGRATION.md for what that costs today.

     Constructed below, once the camera is up: on the real RealSense the
     backend is handed the device's own calibration. */
  std::unique_ptr<slam::Backend> backend;
  utils::SharedLatest<struct slam::Pose> poseState;

  /* mapping & path planning vars */
  const std::string nav_cfg = vm["gridmap_config"].as<std::string>();
  nav::MapParams map_params = nav::loadMapParams(nav_cfg);
  nav::PlannerParams planner_params = nav::loadPlannerParams(nav_cfg);

  nav::OccupancyMap occupancy_map(map_params);
  std::unique_ptr<nav::Planner> planner =
      std::make_unique<nav::AStarPlanner>(occupancy_map, planner_params);

  /* rerun vars */
  const auto rec = rerun::RecordingStream("TEAM RUDRA AUTONOMOUS - mario");
  const std::string rerun_url =
      std::format("rerun+http://{}/proxy", vm["rerun_ip"].as<std::string>());

  /* pid vars */
  struct control::Pid *pid_ctx =
      control::initPid(vm["p"].as<double>(), vm["i"].as<double>(),
                       vm["d"].as<double>());

  /* yolo detector. Optional: the tree ships no model, and a rover that
     cannot look for the object can still drive the course and find the
     marker. Constructing YOLO8Detector on a missing file throws from inside
     onnxruntime, which used to be how every run without a model ended. */
  YOLO8Detector *detector = nullptr;
  {
    const std::string model = vm["yolo_model"].as<std::string>();
    const std::string labels = vm["yolo_labels"].as<std::string>();
    if (model.empty()) {
      spdlog::warn("No --yolo_model given: object waypoints will search and "
                   "time out");
    } else if (!std::filesystem::exists(model)) {
      spdlog::error("YOLO model {} does not exist; running without a detector",
                    model);
    } else {
      try {
        detector = new YOLO8Detector(model, labels);
        spdlog::info("YOLO detector loaded from {}", model);
      } catch (const std::exception &e) {
        spdlog::error("YOLO model {} failed to load: {}; running without a "
                      "detector",
                      model, e.what());
      }
    }
  }

  /* CONFIGURING PERIPHERALS */
  spdlog::info("Configuring Rover Peripherals...");

  /* CONFIGURING REALSENSE */
  if (sim_mode) {
    spdlog::info("Sim mode: skipping Realsense, expecting frames on {}",
                 zmq_endpoint);
  } else {
    rs_ptr = utils::setupRealsense(realsense_config);
    if (not rs_ptr) {
      spdlog::error("Unable to setup Realsense");
      return -1;
    }
    spdlog::info("Successful setup of Realsense");

    /* stella_vslam tracks on the intrinsics in its YAML, which were typed in
       from one particular D435i. Every unit is calibrated differently at the
       factory, and a wrong fx puts every landmark at the wrong depth, which
       comes out as scale drift the map cannot tell from real motion. The
       device knows its own numbers; say if the config disagrees. */
    const rs2_intrinsics &ci = realsense_config.color_i;
    spdlog::info("Realsense colour intrinsics: {}x{} fx {:.1f} fy {:.1f} "
                 "cx {:.1f} cy {:.1f}",
                 ci.width, ci.height, ci.fx, ci.fy, ci.ppx, ci.ppy);
    try {
      const YAML::Node cam =
          YAML::LoadFile(vm["slam_config"].as<std::string>())["Camera"];
      const double fx = cam["fx"].as<double>(), fy = cam["fy"].as<double>();
      const double cx = cam["cx"].as<double>(), cy = cam["cy"].as<double>();
      const int cols = cam["cols"].as<int>(), rows = cam["rows"].as<int>();
      auto off = [](double a, double b) { return std::abs(a - b) / b > 0.02; };
      if (cols != ci.width || rows != ci.height)
        spdlog::error("slam_config says {}x{} but the camera streams {}x{}",
                      cols, rows, ci.width, ci.height);
      if (off(fx, ci.fx) || off(fy, ci.fy) || off(cx, ci.ppx) ||
          off(cy, ci.ppy))
        spdlog::warn("slam_config intrinsics (fx {:.1f} fy {:.1f} cx {:.1f} "
                     "cy {:.1f}) differ from this camera's by more than 2%. "
                     "SLAM is given the camera's own numbers, so {} only "
                     "matters for the sim -- but it is not this unit's.",
                     fx, fy, cx, cy, vm["slam_config"].as<std::string>());
    } catch (const std::exception &e) {
      spdlog::warn("could not read Camera intrinsics from slam_config: {}",
                   e.what());
    }

    /* Warm-up frames discarded so auto-exposure settles before anything
       downstream sees one. Bounded so a camera that enumerates but never
       delivers does not park mario here forever. The FIRST frame gets a long
       deadline: on a slow board with the libusb (RSUSB) backend, streaming
       can take several seconds to actually start after pipe.start() returns,
       even though the device is on USB 3. Later frames come at frame rate, so
       a short deadline is enough and the warm-up is only ~30 frames. If the
       first frame never arrives, it is streaming that failed (power on an SBC,
       or a held device), not enumeration. */
    rs2::frame frame;
    for (int i = 0; i < 30; i++) {
      const unsigned deadline_ms = (i == 0) ? 20000 : 2000;
      try {
        frame = rs_ptr->frame_q.wait_for_frame(deadline_ms);
      } catch (const rs2::error &) {
        spdlog::error("No frame from the Realsense in {} s (frame {}): it "
                      "enumerated but is not streaming -- on an SBC this is "
                      "usually power (try a powered USB 3 hub) or another "
                      "process holding it.",
                      deadline_ms / 1000, i);
        return -1;
      }
    }
    spdlog::info("Realsense streaming (warm-up frames received)");
  }

  /* The SLAM backend. On the real camera, stella tracks on the device's
     factory calibration rather than the YAML's, which was typed in from one
     particular D435i: another unit's fx and cy (2 % and 12 px apart on the
     bench laptop's camera) leave stella failing to initialise. Distortion is
     only taken when the camera's model is OpenCV's (Brown-Conrady) or has no
     distortion at all -- the D435i colour stream reports Inverse
     Brown-Conrady with zero coefficients. The sim keeps its YAML, which was
     written for its camera. */
  if (!sim_mode && rs_ptr != nullptr) {
    const rs2_intrinsics &ci = realsense_config.color_i;
    slam::CameraIntrinsics camera;
    camera.width = ci.width;
    camera.height = ci.height;
    camera.fx = ci.fx;
    camera.fy = ci.fy;
    camera.cx = ci.ppx;
    camera.cy = ci.ppy;
    bool all_zero = true;
    for (float c : ci.coeffs)
      all_zero = all_zero && c == 0.0f;
    if (ci.model == RS2_DISTORTION_BROWN_CONRADY || all_zero) {
      for (int i = 0; i < 5; ++i)
        camera.dist[i] = ci.coeffs[i];
      camera.dist_valid = true;
    } else {
      spdlog::warn("Realsense colour distortion model {} is not OpenCV's; "
                   "keeping the slam_config's distortion coefficients",
                   rs2_distortion_to_string(ci.model));
    }
    backend = std::make_unique<slam::StellaBackend>(
        vm["slam_config"].as<std::string>(), vm["slam_vocab"].as<std::string>(),
        &camera);
  } else {
    backend = std::make_unique<slam::StellaBackend>(
        vm["slam_config"].as<std::string>(), vm["slam_vocab"].as<std::string>());
  }

  /* The camera's IMU, for the map's heading while SLAM is not tracking and
     for --imu_level. Real camera only: the sim publishes no motion data. */
  imu::Orientation imu_orientation;
  rs2::sensor imu_sensor;
  const bool imu_level = vm["imu_level"].as<bool>();
  bool imu_running = false;
  if (!sim_mode && rs_ptr != nullptr &&
      (vm["imu_heading"].as<bool>() || imu_level)) {
    try {
      imu_sensor = imu::start(rs_ptr->selection.get_device(), imu_orientation);
      imu_running = true;
    } catch (const std::exception &e) {
      spdlog::warn("No IMU ({}): the map follows SLAM's heading only", e.what());
    }
  }

  /* CONFIGURING NUCLEO COM */
  std::string SERIAL_PORT = vm["serial"].as<std::string>();
  int BAUDRATE = vm["br"].as<int>();
  boost::asio::io_context io;
  boost::asio::serial_port *serial = serial::open(io, SERIAL_PORT, BAUDRATE);
  if (not serial) {
    spdlog::error("Unable to setup serial port");
    return -1;
  }
  spdlog::info(std::format("Successful connection to {}", SERIAL_PORT));

  StateMachine sm(occupancy_map, *planner, planner_params, pid_ctx, serial,
                  poseState,
                  tarzan::DiffDriveTwist{vm["linear"].as<float>(),
                                         vm["angular"].as<float>()},
                  *backend, color_sub, rec, detector);
  sm.marker_size_m = vm["marker_size"].as<float>();
  sm.approach_stop_m = vm["approach_stop"].as<float>();
  sm.gps_mode_ = gps_nav; // FSM-over-GPS: drive legs by GPS, keep search/approach
  try {
    sm.camera_fx = YAML::LoadFile(vm["slam_config"].as<std::string>())["Camera"]["fx"]
                       .as<float>();
  } catch (const std::exception &e) {
    spdlog::warn("could not read Camera.fx from slam_config ({}); approach() "
                 "will range tags with fx = {}",
                 e.what(), sm.camera_fx);
  }
  spdlog::info("approach: fx {:.1f} px, marker {:.3f} m, stop at {:.2f} m",
               sm.camera_fx, sm.marker_size_m, sm.approach_stop_m);

  /* CONFIGURING ZMQ SOCKETS */
  /* Only bind when we are the publisher. In sim the bridge has already bound
     this endpoint and binding it again would fail. */
  if (!sim_mode) {
    try {
      pub.bind(zmq_endpoint);
    } catch (zmq::error_t &e) {
      spdlog::error(e.what());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  /* Bounded waits, so the workers can notice g_running going false. */
  slam_sub.set(zmq::sockopt::rcvtimeo, kRecvTimeoutMs);
  mapping_sub.set(zmq::sockopt::rcvtimeo, kRecvTimeoutMs);
  color_sub.set(zmq::sockopt::rcvtimeo, kRecvTimeoutMs);

  try {
    slam_sub.connect(zmq_endpoint);
    slam_sub.set(zmq::sockopt::subscribe, topic_color);
    slam_sub.set(zmq::sockopt::subscribe, topic_depth);
    slam_sub.set(zmq::sockopt::subscribe, topic_timestamp);
  } catch (zmq::error_t &e) {
    spdlog::error(e.what());
  }

  try {
    mapping_sub.connect(zmq_endpoint);
    mapping_sub.set(zmq::sockopt::subscribe,
                    use_lidar ? topic_lidar : topic_pointcloud);
  } catch (zmq::error_t &e) {
    spdlog::error(e.what());
  }

  try {
    color_sub.connect(zmq_endpoint);
    color_sub.set(zmq::sockopt::subscribe, topic_color);
  } catch (zmq::error_t &e) {
    spdlog::error(e.what());
  }

  /* CONFIGURING RERUN */
  rec.connect_grpc(rerun_url).exit_on_failure();

  /* LAUNCHING BACKGROUND THREADS */
  /* In sim the bridge publishes the frames, so there is nothing to capture. */
  std::thread capture_thread;
  if (!sim_mode)
    capture_thread = std::thread(capture_frame, rs_ptr, std::ref(pub));
  /* SLAM runs in all modes so its pose and the occupancy grid stay visible in
     Rerun. In GPS mode it is for visualization only -- navigation uses GPS
     (sm.gps_mode_), slam_tracking() stays true so a tracking loss never faults
     the drive, and wait_map_ready() does not block on the map. (This is the
     heaviest thread on the N4120; if CPU is a problem, that is the knob.) */
  std::thread localize_thread(
      localize, std::ref(*backend), std::ref(poseState), std::ref(slam_sub),
      std::ref(rec), realsense_config,
      std::array<float, 3>{map_params.sensor_offset[0],
                           map_params.sensor_offset[1],
                           map_params.sensor_offset[2]});
  std::thread mapping_thread(mapping, std::ref(occupancy_map),
                             std::ref(poseState), std::ref(mapping_sub),
                             std::ref(rec), realsense_config, use_lidar,
                             imu_running ? &imu_orientation : nullptr,
                             imu_level);
  /* GPS reader: in GPS mode the FSM's plan()/traverse() steer by GPS, fed by
     this background, glitch-filtered reader so the serial read never stalls the
     drive loop. */
  std::thread gps_thread;
  if (gps_nav)
    gps_thread = std::thread(gps_reader, serial);

  /* TELEMETRY: one block every --telemetry_ms with everything at once. */
  std::thread telemetry_thread;
  if (const int every_ms = vm["telemetry_ms"].as<int>(); every_ms > 0) {
    telemetry_thread = std::thread([&, every_ms] {
      auto tracking_name = [](slam::Tracking t) {
        switch (t) {
        case slam::Tracking::Tracking:
          return "Tracking";
        case slam::Tracking::Lost:
          return "LOST";
        default:
          return "Initialising";
        }
      };
      auto dist_text = [](double d) {
        return d > 1e8 ? std::string("none") : std::format("{:.2f} m", d);
      };
      while (g_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(every_ms));
        if (!g_running)
          break;
        Telemetry t;
        {
          std::lock_guard<std::mutex> lk(g_tele.m);
          t.state = g_tele.state;
          t.cmd_linear = g_tele.cmd_linear;
          t.cmd_angular = g_tele.cmd_angular;
          t.cmds_sent = g_tele.cmds_sent;
          t.cmd_ok = g_tele.cmd_ok;
          t.fix = g_tele.fix;
          t.fix_valid = g_tele.fix_valid;
          t.raw_fix = g_tele.raw_fix;
          t.gps_wander = g_tele.gps_wander;
          t.gps_motion = g_tele.gps_motion;
          t.wp_lat = g_tele.wp_lat;
          t.wp_lon = g_tele.wp_lon;
          t.wp_type = g_tele.wp_type;
          t.wp_valid = g_tele.wp_valid;
          t.rx_ok = g_tele.rx_ok;
          t.rx_failed = g_tele.rx_failed;
          t.rx_no_fix = g_tele.rx_no_fix;
          t.rx_last = g_tele.rx_last;
          t.rx_last_err = g_tele.rx_last_err;
        }
        std::string board_text = std::format(
            "{} packets OK, {} failed, {} without a fix, last good {}",
            t.rx_ok, t.rx_failed, t.rx_no_fix,
            t.rx_ok == 0
                ? std::string("never")
                : std::format("{:.1f} s ago",
                              std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - t.rx_last)
                                  .count()));
        if (t.rx_last_err != serial::ReadSuccess)
          board_text += std::format("   (last read: {})",
                                    serial::get_error(t.rx_last_err));
        struct slam::Pose pose {};
        const bool have_pose = poseState.get(pose);
        const char *slam_state = tracking_name(backend->status());

        std::string pose_text =
            have_pose ? std::format("x {:+.2f} y {:+.2f} z {:+.2f} m, yaw "
                                    "{:+.1f} deg",
                                    pose.x, pose.y, pose.z,
                                    pose.yaw * 180.0 / M_PI)
                      : std::string("no pose yet");
        std::string gps_text =
            t.fix_valid ? std::format("lat {:.7f} lon {:.7f} alt {:.1f} m, "
                                      "heading {:.1f} deg",
                                      t.fix.lat, t.fix.lon, t.fix.alt,
                                      t.fix.head)
                        : std::string("no fix yet");
        /* gps_reader's filter: how far the raw fix is from the position
           used, what bounds the motion, and whether the GPS can be trusted
           -- how far its fixes wander while the rover stands still. */
        if (t.fix_valid && std::string_view(t.gps_motion) != "unfiltered") {
          gps_text += std::format(
              "\n            filtered; raw fix {:.1f} m off; motion from {}",
              geo_dist_m(t.fix.lat, t.fix.lon, t.raw_fix.lat, t.raw_fix.lon),
              t.gps_motion);
          if (t.gps_wander >= 0.0)
            gps_text += std::format(
                "\n            {}raw fixes wander {:.1f} m while standing still",
                t.gps_wander > 5.0 ? "GPS UNRELIABLE: " : "", t.gps_wander);
        }
        std::string wp_text = "none loaded";
        if (t.wp_valid) {
          static const char *kTypes[] = {"gps", "aruco", "object"};
          wp_text = std::format("{:.7f} {:.7f} ({})", t.wp_lat, t.wp_lon,
                                t.wp_type >= 0 && t.wp_type < 3
                                    ? kTypes[t.wp_type]
                                    : "?");
          if (t.fix_valid)
            wp_text += std::format(
                ", {:.1f} m away at bearing {:.0f} deg",
                geo_dist_m(t.fix.lat, t.fix.lon, t.wp_lat, t.wp_lon),
                geo_bearing_deg(t.fix.lat, t.fix.lon, t.wp_lat, t.wp_lon));
        }
        const std::string block = std::format(
            "\n  STATE     {}\n"
            "  MOTOR     linear {:+.3f} m/s   angular {:+.3f} rad/s   "
            "({} commands sent, last write {})\n"
            "  SLAM      {}   pose {}\n"
            "  BOARD     {}\n"
            "  GPS       {}\n"
            "  WAYPOINT  {}\n"
            "  OBSTACLE  left {}   centre {}   right {}\n"
            "  MAP       ground plane {:+.2f} m   heading from {}",
            t.state, t.cmd_linear, t.cmd_angular, t.cmds_sent,
            t.cmd_ok ? "OK" : "FAILED", slam_state, pose_text, board_text, gps_text,
            wp_text, dist_text(g_obs_left.load()),
            dist_text(g_obs_center.load()), dist_text(g_obs_right.load()),
            occupancy_map.groundLevel(), g_map_heading.load());
        spdlog::info("TELEMETRY{}", block);
        rec.log("telemetry", rerun::TextLog(block));
      }
    });
  }

  /* PARSE GNSS WAYPOINTS */
  {
    std::ifstream gnss_file(vm["gnss"].as<std::string>());
    if (!gnss_file.is_open()) {
      spdlog::error("Unable to open GNSS file");
      return -1;
    }
    std::string line;
    while (std::getline(gnss_file, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      std::istringstream ss(line);
      double lat, lon;
      std::string type_str = "gps";
      int aruco_id = -1;
      if (!(ss >> lat >> lon)) {
        spdlog::warn(std::format("Skipping malformed GNSS line: {}", line));
        continue;
      }
      ss >> type_str;
      ss >> aruco_id;
      StateMachine::WaypointType type = StateMachine::WaypointType::GPS_ONLY;
      if (type_str == "aruco")
        type = StateMachine::WaypointType::GPS_ARUCO;
      else if (type_str == "object")
        type = StateMachine::WaypointType::GPS_OBJECT;
      sm.waypoints.push({lat, lon, type, aruco_id});
    }
    gnss_file.close();
  }
  spdlog::info(std::format("Loaded {} GNSS waypoints", sm.waypoints.size()));

  /* Arm the ESCs. They want a continuous neutral signal before they respond
     to anything; the Tarzan firmware only sends one neutral pulse at boot, so
     a cold auto command is ignored (the RC path keeps them armed in manual).
     Send ~2 s of zero-velocity frames here, before the FSM drives, or the
     first leg's commands do nothing. Confirmed on the bench 2026-09-29:
     without this the wheels stay still, with it they drive. */
  {
    spdlog::info("Arming ESCs (2 s neutral)...");
    tarzan::tarzan_msg zero = tarzan::get_tarzan_msg(0.0f, 0.0f);
    for (int i = 0; i < 20 && g_running; i++) {
      drive_write(serial, zero,
                                                   tarzan::TARZAN_MSG_LEN);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  /* GPS-only navigation bypasses the SLAM FSM: on open ground where
     stella_vslam cannot track, mario steers straight by GPS instead. */
  /* Always the FSM now; GPS mode just swaps its driving (plan/traverse) to GPS
     via sm.gps_mode_, keeping the waypoint types, ArUco search/approach and the
     recovery states. */
  const int mission_ok = sm.run();

  /* CLEANUP */
  g_running = false;
  if (capture_thread.joinable())
    capture_thread.join();
  if (localize_thread.joinable())
    localize_thread.join();
  mapping_thread.join();
  if (gps_thread.joinable())
    gps_thread.join();
  if (telemetry_thread.joinable())
    telemetry_thread.join();
  imu::stop(imu_sensor);

  delete pid_ctx;
  delete detector;
  if (rs_ptr)
    utils::destroyHandle(rs_ptr);
  serial::close(serial);

  spdlog::info("mario: exiting ({})", mission_ok ? "mission done" : "aborted");

  /* Everything that matters is joined and closed above; what remains is the
     destructors, and one of them can block: the Rerun stream's tries to
     shut its gRPC client down gracefully, and against a peer that accepts
     the connection but never answers -- a frozen viewer, or a stand-in that
     only drains bytes -- it waits forever, and stella_vslam's shutdown never
     runs behind it. Seen on the first run that got this far: "mission
     complete" logged, process still alive minutes later. The result is
     already decided, so let the orderly way out have ten seconds and then
     take the door with the same code. _Exit skips the remaining destructors
     on purpose; nothing left at that point holds anything worth flushing. */
  const int exit_code = mission_ok ? 0 : 2;
  std::thread([exit_code] {
    std::this_thread::sleep_for(std::chrono::seconds(10));
    std::fputs("mario: shutdown stalled for 10 s -- exiting hard\n", stderr);
    std::_Exit(exit_code);
  }).detach();
  return exit_code;
}
