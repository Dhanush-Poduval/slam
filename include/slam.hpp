#ifndef SLAM_HPP
#define SLAM_HPP

#include "utils.hpp"
#include <Eigen/Dense>
#include <librealsense2/rs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>
#include <stella_vslam/config.h>
#include <stella_vslam/system.h>

namespace slam {

// init this struct in main
struct slamHandle {
  std::shared_ptr<stella_vslam::config> slam_cfg;
  stella_vslam::system slam;

  /* Paths are parameters so the Webots sim can point at
     sim/config/stellaconf_sim.yaml without a working-directory trick.
     Defaults preserve the previous hardcoded behaviour. */
  explicit slamHandle(const std::string &config_path = "stellaconf.yaml",
                      const std::string &vocab_path = "orb_vocab.fbow")
      : slam_cfg(std::make_shared<stella_vslam::config>(config_path)),
        slam(slam_cfg, vocab_path) {
    slam.startup();
  }

  /* A config already built -- StellaBackend uses this to hand stella the
     YAML with the connected camera's own calibration patched in. */
  slamHandle(std::shared_ptr<stella_vslam::config> cfg,
             const std::string &vocab_path)
      : slam_cfg(std::move(cfg)), slam(slam_cfg, vocab_path) {
    slam.startup();
  }

  /* stella_vslam::system owns the mapping and global-optimisation threads and
     only joins them in shutdown(). Destroying the handle without it leaves
     two joinable std::threads, and ~thread calls std::terminate: any clean
     exit path aborts. mario itself never returns from main (its worker
     threads loop forever), which is why nothing noticed. */
  ~slamHandle() {
    if (!slam.terminate_is_requested())
      slam.shutdown();
  }
};

struct slamPose {
	float x; 
	float y; 
	float z;
	float yaw;
};

struct rawColorDepthPair {
  const void *colorFrame;
  const void *depthFrame;
  double timestamp;
};

struct RGBDFrame {
  cv::Mat color_cv;
  cv::Mat depth_cv;
  double timestamp_cv;
};

float yawfromPose(Eigen::Matrix<double, 4, 4> &pose);

std::string getStatus(slamHandle *handle);

struct RGBDFrame *getColorDepthPair(struct rawColorDepthPair *frame);

void resetLocalization(slamHandle *handle);

bool localizationLoopAdjustmentRunning(slamHandle *handle);

auto runLocalization(RGBDFrame *frame_cv, slamHandle *handle)
    -> Eigen::Matrix<double, 4, 4>;
} // namespace slam
#endif
