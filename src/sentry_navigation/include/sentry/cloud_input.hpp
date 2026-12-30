#pragma once
#include "sentry/deskew.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace sentry {
// The driver may rotate BOTH point and IMU data before publishing them.
// Restore the native axes before applying IMU calibration or the existing
// scanner-to-yaw mount. Never try to infer a rotation from a frame name.
struct InputConvention {
  bool livox_dual=false;
  double driver_roll_rad=0.;
  Eigen::Matrix3d nativeFromDriver() const;
  Imu nativeImu(const Imu& sample) const;
  const char* imuFrame() const {return livox_dual?"livox_frame":"imu_link";}
};
// Contract of the frozen single-row scanner and the evaluation relay.
// A timing field is mandatory. Unknown clocks must not silently fall back to
// either azimuth-derived times or a snapshot during chassis spin.
enum class CloudError {none,layout,clock,empty};
CloudError decodeCloud(const sensor_msgs::msg::PointCloud2& msg,TimedScan& result,
                       double minimum_exposure=0.,const InputConvention& input={});
} // namespace sentry
