#pragma once
#include "sentry/common.hpp"
#include <span>

namespace sentry {
struct Imu {
  double t;
  V3 omega, acc;  // rad/s and m/s^2 at the laser origin, in laser axes
};
struct InertialState {
  double t=0;
  Pose sensor;
  V3 velocity=V3::Zero();  // world-frame velocity of the laser, including the yaw arm
};

// The time reference for the entire navigation pipeline is the END of the
// exposure. Offsets are measured from start, irrespective of packet order.
constexpr double maxExposure=.120;
constexpr double maxImuGap=.032;
struct TimedScan {
  double start=0, duration=0;
  Cloud points;
  std::vector<float> offsets;
  double end() const {return start+duration;}
  bool rolling() const {return duration>0.;}
};

// A known calibration, never inferred from a single accelerometer reading.
// imu_in_laser maps IMU coordinates to the scanner. Biases use raw IMU axes,
// in SI units. No yaw-joint transform belongs here.
struct ImuCalibration {
  Pose imu_in_laser;
  double scale=1.;
  V3 gyro_bias=V3::Zero(), acc_bias=V3::Zero();
  double clock_offset=0;
  bool valid() const;
};
class ImuAdapter {
 public:
  explicit ImuAdapter(const ImuCalibration& cfg={});
  std::optional<Imu> convert(const Imu& raw);
  void clear(){previous_.reset();}
  size_t warmups() const {return warmups_;}
 private:
  ImuCalibration cfg_;
  std::optional<Imu> previous_;
  size_t warmups_=0;
};

// Returns false before modifying the cloud if the interval is unobservable.
// A missing end prediction permits the stationary-base boot approximation only.
bool deskew(TimedScan& scan,std::span<const Imu> samples,
            const std::optional<InertialState>& prediction);
} // namespace sentry
