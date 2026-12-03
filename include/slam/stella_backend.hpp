#ifndef SLAM_STELLA_BACKEND_HPP
#define SLAM_STELLA_BACKEND_HPP

#include <memory>
#include <string>

#include "slam/backend.hpp"

namespace slam {

/* stella_vslam in RGBD mode -- what the rover has flown with so far.

   Every stella_vslam type is hidden behind Impl, so including this header
   costs a caller <memory> and <string> and nothing else. Before the seam,
   slam.hpp put the whole of stella_vslam into any translation unit that
   wanted a pose, and utils.hpp included slam.hpp. */
/* A camera's own calibration, for overriding the YAML's Camera block. The
   YAML's numbers were typed in from one particular D435i; every unit is
   calibrated differently at the factory, and stella_vslam tracking on
   another unit's fx/cy fails to initialise or drifts in scale. `dist` is
   OpenCV's k1 k2 p1 p2 k3 and is only applied when dist_valid. */
struct CameraIntrinsics {
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double dist[5] = {0, 0, 0, 0, 0};
  bool dist_valid = false;
};

class StellaBackend : public Backend {
public:
  /* With `camera` set, the YAML's Camera fx/fy/cx/cy/cols/rows (and the
     distortion, when dist_valid) are replaced by it before stella sees the
     config; the file on disk is left alone. Without it, the YAML as is --
     which is what the sim wants, since its camera matches its config. */
  StellaBackend(const std::string &config_path, const std::string &vocab_path,
                const CameraIntrinsics *camera = nullptr);
  ~StellaBackend() override;

  FramePair wants() const override { return FramePair::ColourDepth; }
  bool track(const Frame &frame, Pose &pose) override;
  Tracking status() const override;
  void reset() override;
  bool busy() const override;
  const char *name() const override { return "stella_vslam"; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace slam

#endif
