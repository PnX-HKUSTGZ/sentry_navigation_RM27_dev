#pragma once
#include "sentry/common.hpp"

namespace sentry {
// CAD bounds in the calibrated scanner, yaw, chassis and roll frames. Only
// classify returns before compensating world motion. A body echo does not
// represent a stationary landmark, even when the chassis centre is fixed.
enum class Echo {outside,chassis,yaw,roll};
class BodyEcho {
 public:
  BodyEcho(double yaw,double roll);
  Echo identify(const Eigen::Vector3f& point,double pad) const;
  // Evaluation-only use: carry a measured surface with its own link.
  V3 carry(const V3& point,Echo link,const BodyEcho& target) const;
 private:
  Eigen::Matrix3d base_from_yaw_,roll_from_yaw_;
};
} // namespace sentry
