#ifndef MARIO_IMU_HPP
#define MARIO_IMU_HPP

/* The D435i's own IMU: which way the camera points, with no SLAM.

   Used two ways. mario's mapping thread takes heading from it while SLAM is
   not tracking, so the map keeps turning with the camera instead of painting
   every view into the last good heading (one wedge); rs_nav_view takes all
   of its orientation from it. Either can level the cloud by gravity.

   Header-only: librealsense, Eigen and spdlog, all of which both users
   already link. */

#include <cmath>
#include <mutex>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <librealsense2/rs.hpp>
#include <spdlog/spdlog.h>

namespace imu {

/* Gyro integrated for the fast part, gravity from the accelerometer pulling
   roll and pitch back as they drift (Mahony's complementary filter,
   proportional term only). Heading has nothing to pull it back, so it
   drifts slowly -- a degree or two a minute, fine for bridging a SLAM loss
   or a bench sweep, not for navigating on.

   D435i motion data is in the depth sensor's optical frame (x right, y down,
   z forward), and at rest the accelerometer reads the reaction to gravity,
   so the measured vector points up. The orientation maps that optical frame
   into a world with z up and x where the camera faced when the filter
   started. Thread-safe: the sensor callback writes, the mapping thread
   reads. */
class Orientation {
public:
  void accel(const Eigen::Vector3d &a) {
    std::lock_guard<std::mutex> lk(m_);
    accel_ = a;
    have_accel_ = true;
    if (ready_)
      return;
    sum_ += a;
    if (++samples_ < kInitSamples)
      return;
    init(sum_ / samples_);
  }

  void gyro(const Eigen::Vector3d &w, double t_ms) {
    std::lock_guard<std::mutex> lk(m_);
    const double dt = (t_ms - last_gyro_ms_) / 1000.0;
    last_gyro_ms_ = t_ms;
    if (!ready_ || dt <= 0.0 || dt > 0.1)
      return;
    Eigen::Vector3d omega = w;
    const double g = accel_.norm();
    /* Only trust the accelerometer as "up" while it reads about 1 g: a
       camera being swung about measures its own acceleration too. */
    if (have_accel_ && std::abs(g - 9.81) < 1.5) {
      const Eigen::Vector3d up_measured = accel_ / g;
      const Eigen::Vector3d up_predicted =
          q_.conjugate() * Eigen::Vector3d::UnitZ();
      omega += kKp * up_measured.cross(up_predicted);
    }
    const double angle = omega.norm() * dt;
    if (angle > 0.0)
      q_ = q_ *
           Eigen::Quaterniond(Eigen::AngleAxisd(angle, omega.normalized()));
    q_.normalize();
  }

  bool ready() const {
    std::lock_guard<std::mutex> lk(m_);
    return ready_;
  }

  /* World <- camera optical. */
  Eigen::Matrix3d rotation() const {
    std::lock_guard<std::mutex> lk(m_);
    return q_.toRotationMatrix();
  }

private:
  static constexpr int kInitSamples = 50; // ~0.25 s at 200 Hz
  static constexpr double kKp = 2.0;      // rad/s per unit of tilt error

  void init(const Eigen::Vector3d &a) {
    const Eigen::Vector3d up = a.normalized();
    /* World x: the camera's forward axis with the vertical taken out. If it
       is pointed straight up or down, fall back to its "up the image"
       axis. */
    Eigen::Vector3d fwd(0, 0, 1);
    if (std::abs(fwd.dot(up)) > 0.95)
      fwd = Eigen::Vector3d(0, -1, 0);
    const Eigen::Vector3d x = (fwd - fwd.dot(up) * up).normalized();
    const Eigen::Vector3d y = up.cross(x);
    Eigen::Matrix3d R; // rows: world axes expressed in the camera frame
    R.row(0) = x;
    R.row(1) = y;
    R.row(2) = up;
    q_ = Eigen::Quaterniond(R);
    ready_ = true;
    spdlog::info("imu: up, gravity reads ({:.2f}, {:.2f}, {:.2f}) m/s^2 in "
                 "the camera frame",
                 a.x(), a.y(), a.z());
  }

  mutable std::mutex m_;
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d accel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d sum_ = Eigen::Vector3d::Zero();
  bool have_accel_ = false;
  bool ready_ = false;
  int samples_ = 0;
  double last_gyro_ms_ = 0.0;
};

/* The camera body's orientation (FLU: x forward, y left, z up) split into
   heading and tilt. `camera_to_flu` is the optical->FLU rotation
   (utils::T_camera_base). tilt is the body's orientation with the heading
   taken out -- what levels a cloud in a frame that turns with the camera. */
struct HeadingTilt {
  double yaw = 0.0;
  Eigen::Matrix3d tilt = Eigen::Matrix3d::Identity();
};

inline HeadingTilt split(const Eigen::Matrix3d &R_world_optical,
                         const Eigen::Matrix3d &camera_to_flu) {
  const Eigen::Matrix3d R_world_body =
      R_world_optical * camera_to_flu.transpose();
  HeadingTilt out;
  out.yaw = std::atan2(R_world_body(1, 0), R_world_body(0, 0));
  out.tilt = Eigen::AngleAxisd(-out.yaw, Eigen::Vector3d::UnitZ())
                 .toRotationMatrix() *
             R_world_body;
  return out;
}

/* Starts the accelerometer (200 Hz) and gyro (400 Hz) straight from their
   sensor on a device a pipeline is already streaming video from, feeding
   `orientation` from a callback. A second rs2::pipeline cannot get the
   device -- the first owns it -- and sharing the video pipeline's one-slot
   frame queue would drop frames. Throws std::runtime_error when the camera
   has no IMU (a D435 without the i). Stop with stop(). */
inline rs2::sensor start(const rs2::device &device, Orientation &orientation) {
  rs2::sensor imu_sensor;
  for (rs2::sensor sensor : device.query_sensors())
    if (sensor.is<rs2::motion_sensor>())
      imu_sensor = sensor;
  if (!imu_sensor)
    throw std::runtime_error("this camera has no motion sensor");
  std::vector<rs2::stream_profile> wanted;
  for (const rs2::stream_profile &prof : imu_sensor.get_stream_profiles()) {
    const auto type = prof.stream_type();
    if ((type == RS2_STREAM_ACCEL && prof.fps() == 200) ||
        (type == RS2_STREAM_GYRO && prof.fps() == 400))
      wanted.push_back(prof);
  }
  if (wanted.size() != 2)
    throw std::runtime_error("no 200 Hz accel / 400 Hz gyro profile");
  imu_sensor.open(wanted);
  imu_sensor.start([&orientation](const rs2::frame &f) {
    const auto m = f.as<rs2::motion_frame>();
    if (!m)
      return;
    const rs2_vector d = m.get_motion_data();
    const Eigen::Vector3d v(d.x, d.y, d.z);
    if (m.get_profile().stream_type() == RS2_STREAM_GYRO)
      orientation.gyro(v, m.get_timestamp());
    else
      orientation.accel(v);
  });
  return imu_sensor;
}

inline void stop(rs2::sensor &imu_sensor) {
  if (!imu_sensor)
    return;
  try {
    imu_sensor.stop();
    imu_sensor.close();
  } catch (const rs2::error &) {
  }
}

} // namespace imu

#endif
