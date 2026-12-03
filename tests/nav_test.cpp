#include "nav.hpp"
#include <iostream>
#include <librealsense2/rs.hpp>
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

struct real_sense_frames {
  rs2::pointcloud pc;
  rs2::points point;
  rs2::pipeline pipe;
}

void capture_frames(){
  rd::frame =
}

int main() {
  printf("Navigation code test \n");

  return 0;
}
