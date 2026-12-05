#include "nav.hpp"
#include <cmath>
#include <grid_map_core/TypeDefs.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <limits>
#include <memory>
#include <ompl/base/Path.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/RealVectorBounds.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <rerun.hpp>
#include <rerun/archetypes/points3d.hpp>
#include <rerun/components/color.hpp>
#include <rerun/components/position3d.hpp>
#include <rerun/components/radius.hpp>
#include <rerun/recording_stream.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

namespace nav {

struct navContext *setupNav(std::string config_file) {

  struct navContext *nav(new navContext());

  nav->params = loadParameters(config_file);

  nav->layer = "elevation";

  nav->map = new grid_map::GridMap();

  nav->map->setFrameId("cost_map");

  nav->map->setGeometry(grid_map::Length(nav->params.grid_map_dim[0],
                                         nav->params.grid_map_dim[1]),
                        nav->params.grid_map_res);

  nav->map->add(nav->layer, 0.0);

  nav->space = std::make_shared<ob::RealVectorStateSpace>(2);

  ob::RealVectorBounds bounds(2);
  // x-bounds
  bounds.setLow(0, -1 * (nav->params.grid_map_dim[0] / 2));
  bounds.setHigh(0, (nav->params.grid_map_dim[0] / 2));
  // y-bounds
  bounds.setLow(1, -1 * (nav->params.grid_map_dim[1] / 2));
  bounds.setHigh(1, nav->params.grid_map_dim[1] / 2);
  // set bounds to state
  nav->space->as<ob::RealVectorStateSpace>()->setBounds(bounds);

  // creating SpaceInformation & set State Validity Checker
  nav->si = std::make_shared<ob::SpaceInformation>(nav->space);
  nav->si->setStateValidityChecker(
      std::make_shared<ValidityChecker>(nav->si, nav));

  // creating Problem Definition
  nav->pdef = std::make_shared<ob::ProblemDefinition>(nav->si);

  // creating RRT-Connect Planner
  nav->planner = std::make_shared<og::RRTConnect>(nav->si);

  return nav;
}

parameters loadParameters(const std::string &filename) {
  parameters params;
  YAML::Node config = YAML::LoadFile(filename);

  // Parse Grid Map settings
  if (config["grid_map"]) {
    const YAML::Node &gm = config["grid_map"];
    params.grid_map_dim[0] = gm["x"].as<float>();
    params.grid_map_dim[1] = gm["y"].as<float>();
    params.grid_map_res = gm["resolution"].as<float>();
    params.min_grid_points = gm["min_grid_points"].as<int>();
    params.occupancy_threshold[0] = gm["pos_obstacle_threshold"].as<float>();
    params.occupancy_threshold[1] = gm["neg_obstacle_threshold"].as<float>();
    params.camera_height = gm["camera_height"].as<float>();
  }

  // Parse Filters
  if (config["filters"]) {
    const YAML::Node &filters = config["filters"];

    params.min_filtering_points = filters["min_filtering_points"].as<int>();

    // Passthrough Filter (Map of arrays)
    if (filters["passthrough_filter"]) {
      const YAML::Node &pt = filters["passthrough_filter"];

      for (YAML::const_iterator it = pt.begin(); it != pt.end(); ++it) {
        std::string axis = it->first.as<std::string>();
        float min_val = it->second["min_limit"].as<float>();
        float max_val = it->second["max_limit"].as<float>();

        params.pass_filter[axis] = {min_val, max_val};
      }
    }

    // Voxel Filter
    if (filters["voxel_size"]) {
      const YAML::Node &vs = filters["voxel_size"];
      params.voxel_leaf_size[0] = vs["x"].as<float>();
      params.voxel_leaf_size[1] = vs["y"].as<float>();
      params.voxel_leaf_size[2] = vs["z"].as<float>();
    }
  }

  // Planner
  if (config["planner"]) {
    const YAML::Node &planner = config["planner"];
    params.tts = planner["time_to_solve"].as<float>();
    params.clearance = planner["clearance"].as<float>();
  }

  return params;
}

void preProcessPointCloud(navContext *ctx,
                          pcl::PointCloud<pcl::PointXYZ>::Ptr rawInputCloud,
                          const Eigen::Matrix<double, 4, 4> T_matrix) {

  // transform pcl cloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(
      new pcl::PointCloud<pcl::PointXYZ>());
  pcl::transformPointCloud(*rawInputCloud, *transformed_cloud, T_matrix);

  // filtering
  if (transformed_cloud->size() < ctx->params.min_filtering_points) {
    spdlog::info(std::format(
        "Skipping filters: Pointcloud size ({}) is below minimum "
        "threshold ({})",
        transformed_cloud->size(), ctx->params.min_filtering_points));
    *rawInputCloud = *transformed_cloud;
    return;
  }

  spdlog::info(
      std::format("Before filtering: {} points", transformed_cloud->size()));

  pcl::PassThrough<pcl::PointXYZ> passthrough_filter;

  for (auto filter : ctx->params.pass_filter) {
    passthrough_filter.setInputCloud(transformed_cloud);
    passthrough_filter.setFilterFieldName(filter.first);
    passthrough_filter.setFilterLimits(filter.second[0], filter.second[1]);
    passthrough_filter.filter(*transformed_cloud);
  }

  pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
  voxel_filter.setInputCloud(transformed_cloud);
  voxel_filter.setLeafSize(ctx->params.voxel_leaf_size[0],
                           ctx->params.voxel_leaf_size[1],
                           ctx->params.voxel_leaf_size[2]);
  voxel_filter.filter(*transformed_cloud);
  *rawInputCloud = *transformed_cloud;

  spdlog::info(
      std::format("After filtering: {} points", transformed_cloud->size()));
};

void processGridMapCells(navContext *ctx,
                         pcl::PointCloud<pcl::PointXYZ>::Ptr pointCloud) {

  if (pointCloud->points.size() < ctx->params.min_grid_points) {
    spdlog::error(std::format("Unable to create elevation Layer: Pointcloud "
                              "size ({}) is below minimum "
                              "threshold ({})",
                              pointCloud->size(), ctx->params.min_grid_points));
    return;
  }
  ctx->occupancy_list.clear();
  if (!ctx->map->exists(ctx->layer)) {
    ctx->map->add(ctx->layer, std::numeric_limits<float>::quiet_NaN());
  }
  long long count = 0;
  grid_map::Matrix height_sum =
      grid_map::Matrix::Zero(ctx->map->getSize()(0), ctx->map->getSize()(1));
  grid_map::Matrix point_count =
      grid_map::Matrix::Zero(ctx->map->getSize()(0), ctx->map->getSize()(1));
  for (const auto &point : pointCloud->points) {
    grid_map::Position position(point.x, point.y);
    grid_map::Index index;
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    if (!ctx->map->getIndex(position, index)) {
      // float &cell_height = ctx->map->at(ctx->layer, index);
      // if (point.z < cell_height || point.z > cell_height) {
      //   cell_height = point.z;
      // }
      continue;
    }
    height_sum(index(0), index(1)) += point.z;
    point_count(index(0), index(1))++;
  }

  // store Indices classified as obstacles
  for (grid_map::GridMapIterator iterator(*ctx->map); !iterator.isPastEnd();
       ++iterator) {
    const grid_map::Index current_index = *iterator;
    if (point_count(current_index(0), current_index(1)) > 0) {
      ctx->map->at(ctx->layer, current_index) =
          height_sum(current_index(0), current_index(1)) /
          point_count(current_index(0), current_index(1));
    }
    float &elevation = ctx->map->at(ctx->layer, current_index);
    if (elevation > ctx->params.occupancy_threshold[0] ||
        elevation < ctx->params.occupancy_threshold[1])
      ctx->occupancy_list.push_back(current_index);
  }
  spdlog::info(std::format("Finished evaluating layer : {}", ctx->layer));
  spdlog::info("Map Dimensions: {} x {} ", ctx->map->getSize()(0),
               ctx->map->getSize()(1));
  spdlog::info("Valid occupied cells: {}", ctx->occupancy_list.size());
}

bool ValidityChecker::isValid(const ob::State *state) const {
  return this->clearance(state) >
         nav_ctx->params.clearance; // rover radius plus margin
}

double ValidityChecker::clearance(const ob::State *state) const {
  // cast state to a R^2 vector
  const auto *state2D = state->as<ob::RealVectorStateSpace::StateType>();

  // create a position obj for grid_map
  grid_map::Position position(state2D->values[0], state2D->values[1]);

  // get corresponding index of state position
  grid_map::Index index;
  if (!nav_ctx->map->getIndex(position, index))
    return 0.0;

  // get the closest obstacle
  double min_dist = std::numeric_limits<double>::max();
  for (auto &i : nav_ctx->occupancy_list) {
    double dist = sqrt(pow((index(0) - i(0)), 2) + pow((index(1) - i(1)), 2));
    if (dist < min_dist)
      min_dist = dist;
  }
  // cells to metres
  return min_dist * nav_ctx->params.grid_map_res;
}

void log_gridmap(navContext *ctx, const rerun::RecordingStream &rec) {

  std::vector<rerun::Position3D> free_position;

  std::vector<rerun::Position3D> occupied_position;

  for (grid_map::GridMapIterator iterator(*ctx->map); !iterator.isPastEnd();
       ++iterator) {

    const grid_map::Index current_index = *iterator;

    float elevation = ctx->map->at(ctx->layer, current_index);

    if (elevation < ctx->params.occupancy_threshold[0] &&
        elevation > ctx->params.occupancy_threshold[1]) {
      free_position.push_back(
          rerun::Position3D(current_index(0), current_index(1), 0));
    } else {
      occupied_position.push_back(
          rerun::Position3D(current_index(0), current_index(1), 0));
    }
  }
  // log once per map, not once per cell
  rerun::components::Radius radii(0.5);
  rec.log("GridMap/free", rerun::Points3D(free_position)
                              .with_radii(radii)
                              .with_colors(rerun::components::Color(0, 255, 0)));
  rec.log("GridMap/occupied",
          rerun::Points3D(occupied_position)
              .with_radii(radii)
              .with_colors(rerun::components::Color(255, 0, 0)));
}

ob::PathPtr get_path(nav::navContext *ctx, ob::ScopedState<> &start,
                     ob::ScopedState<> &goal) {

  // planner bounds follow the map
  grid_map::Position centre = ctx->map->getPosition();
  ob::RealVectorBounds bounds(2);
  bounds.setLow(0, centre.x() - ctx->params.grid_map_dim[0] / 2);
  bounds.setHigh(0, centre.x() + ctx->params.grid_map_dim[0] / 2);
  bounds.setLow(1, centre.y() - ctx->params.grid_map_dim[1] / 2);
  bounds.setHigh(1, centre.y() + ctx->params.grid_map_dim[1] / 2);
  ctx->space->as<ob::RealVectorStateSpace>()->setBounds(bounds);

  // set start and goal states in problem definition
  ctx->pdef->setStartAndGoalStates(start, goal);

  // drop last plan, else old solution comes back
  ctx->pdef->clearSolutionPaths();
  ctx->planner->clear();
  ctx->planner->setProblemDefinition(ctx->pdef);

  ctx->planner->setup();

  ob::PlannerStatus status = ctx->planner->ob::Planner::solve(ctx->params.tts);

  if (status)
    return ctx->pdef->getSolutionPath();
  else
    return nullptr;
}
} // namespace nav

#ifdef NAV_TEST
#include <iostream>
#include <librealsense2/rs.hpp>

struct real_sense_data {
  rs2::frame_queue fq;
  rs2::pointcloud pc;
  rs2::align al;
  rs2::pipeline pipe;
  rs2::pipeline_profile selection;
  real_sense_data() : fq(), pc(), pipe(), al(RS2_STREAM_COLOR), selection() {}
};

struct rs_config {
  uint16_t height, width;
  uint8_t fps;
  bool enable_imu;
  rs2_intrinsics color_i;
  rs2_intrinsics depth_i;
  rs2_extrinsics color_e;
  rs2_extrinsics depth_e;
};

struct real_sense_data *setup_frames(struct rs_config *conf) {
  struct real_sense_data *handle = new real_sense_data();
  rs2::context ctx;
  rs2::config stream_config;
  auto devices = ctx.query_devices();
  if (devices.size() == 0) {
    delete handle;
    return nullptr;
  }
  stream_config.enable_stream(rs2_stream::RS2_STREAM_COLOR, 0, conf->width,
                              conf->height, rs2_format::RS2_FORMAT_BGR8,
                              conf->fps);
  stream_config.enable_stream(rs2_stream::RS2_STREAM_DEPTH, 0, conf->width,
                              conf->height, rs2_format::RS2_FORMAT_Z16,
                              conf->fps);
  if (conf->enable_imu) {
    stream_config.enable_stream(rs2_stream::RS2_STREAM_ACCEL,
                                RS2_FORMAT_MOTION_XYZ32F);
    stream_config.enable_stream(rs2_stream::RS2_STREAM_GYRO,
                                RS2_FORMAT_MOTION_XYZ32F);
  }
  try {
    handle->selection = handle->pipe.start(stream_config);
    auto color_stream = handle->selection.get_stream(RS2_STREAM_COLOR)
                            .as<rs2::video_stream_profile>();
    auto depth_stream = handle->selection.get_stream(RS2_STREAM_DEPTH)
                            .as<rs2::video_stream_profile>();
    conf->color_i = color_stream.get_intrinsics();
    conf->depth_i = depth_stream.get_intrinsics();
    conf->color_e = color_stream.get_extrinsics_to(depth_stream);
    conf->depth_e = depth_stream.get_extrinsics_to(color_stream);
    spdlog::info("Depth and color frames captured");
    int index = 0;
    for (rs2::sensor sensor : handle->selection.get_device().query_sensors()) {
      if (sensor.supports(RS2_CAMERA_INFO_NAME)) {
        ++index;
        if (index == 1) {
          sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1);
          sensor.set_option(RS2_OPTION_EMITTER_ENABLED, 1);
        }
        if (index == 2) {
          sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1);
        }
      }
    }
    spdlog::info("Real sense params et successfully ");
  } catch (const rs2::error &e) {
    spdlog::error("Real sense error : {}", e.what());
    delete handle;
    return nullptr;
  }
  return handle;
}
int main() {
  spdlog::info("Nav test code without slam integration for now ");
  rerun::RecordingStream rec("nav_test");
  try {
    rec.connect_grpc("rerun+http://127.0.0.1:9876/proxy");
  } catch (rerun::Error &e) {
    spdlog::error("Error in opening rerun properly ");
  }
  std::this_thread::sleep_for(std::chrono::seconds(10));
  struct rs_config config{};
  config.height = 720;
  config.width = 1280;
  config.fps = 30;
  config.enable_imu = false;
  struct real_sense_data *rs_thing;
  rs_thing = setup_frames(&config);
  if (rs_thing == nullptr) {
    std::cout << "Error in initializing the real sense" << std::endl;
    return 1;
  }
  std::cout << "Real sense initialized successfully" << std::endl;
  // rs2::frame frame = rs_thing->fq.wait_for_frame();
  // if (!frame) {
  // spdlog::error("Error is recieving frames");
  // delete rs_thing;
  // return 1;
  //}
  // spdlog::info("Recieved frame . Frameset : {}", frame.is<rs2::frameset>());
  while (true) {
    rs2::frameset frames;
    try {
      frames = rs_thing->pipe.wait_for_frames();
    } catch (const rs2::error &e) {
      spdlog::error("Failed to recieve frameset : {}", e.what());
      delete rs_thing;
      return 1;
    }
    if (!frames) {
      spdlog::error("Recieved frame is not a frameset ");
      delete rs_thing;
      return 1;
    }
    spdlog::info("Frameset size {}", frames.size());
    rs2::depth_frame depth = frames.get_depth_frame();
    if (!depth) {
      spdlog::error("Failed to retrieve depth frame");
      delete rs_thing;
      return 1;
    }
    rs2::points points = rs_thing->pc.calculate(depth);
    spdlog::info("Point cloud generated: {} points", points.size());
    auto vertices = points.get_vertices();
    std::vector<rerun::components::Position3D> positions;
    positions.reserve(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &v = vertices[i];

      if (std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) &&
          v.z > 0.0f) {
        positions.emplace_back(v.x, v.y, v.z);
      }
    }
    rec.log("realsense/point_cloud", rerun::Points3D(positions));
    spdlog::info("Logged {} valid points to Rerun", positions.size());
  }
  delete rs_thing;
  return 0;
}
#endif
