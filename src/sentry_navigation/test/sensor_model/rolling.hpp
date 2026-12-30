#pragma once
#include "sentry/deskew.hpp"
#include <functional>
#include <random>

// An evaluation-only model. Inputs are two consecutive, instantaneous
// *measured* lidar packets and high-rate specific force / body rates.
// No TF, robot state, map, localization result or simulator pose.
namespace sentry::fixture {
struct Conditions {
  unsigned returns;
  double blind_m,sector_rad,range_std,angular_std,spurious;
  double gyro_std,acc_std,imu_loss,clock_jitter,laser_delay,encoder_delay;
  unsigned skip_every;
  bool calibrated;
  bool centered=false;
  double encoder_period=0.;
  double after_snapshot=.050;
  bool select_visible=false;
  double optical_hold=0.;
  static Conditions profile(const std::string& name);
};

struct Head {double t=0.,yaw=0.,roll=0.;};
struct SweepEnd {std::vector<Imu> imu;Head head;};
using EndReader=std::function<std::optional<SweepEnd>()>;
inline constexpr double pipeline_lead=.025;

struct Exposure {
  TimedScan scan;
  double distance=0.,rotation=0.,fit_residual=0.;
  bool paired=false;
  unsigned attached=0;
  unsigned visible=0;
  double held=0.;
};

// Integrate clean angular rates, constrain translation by scan-to-scan
// matching, interpolate accelerated motion, then synthesize new returns.
// This model does not call the navigation deskewer or its pose estimator.
class RollingScanner {
 public:
  RollingScanner(Conditions c,uint32_t seed):conditions_(c),random_(seed){}
  std::optional<Exposure> add(TimedScan frame,std::span<const Imu> imu,Head head,Head end,
                              EndReader read_end={});
 private:
  Conditions conditions_;
  std::mt19937 random_;
  std::normal_distribution<double> noise_;
  TimedScan last_;
  Head head_;
  Cloud reference_;
  V3 velocity_=V3::Zero(),up_=mount(0.).q.conjugate()*V3::UnitZ();
  int rejected_=0;
};

class InertialSensor {
 public:
  InertialSensor(Conditions c,uint32_t seed):conditions_(c),random_(seed^0xa38c510bu){}
  std::optional<Imu> measure(const Imu& input);
 private:
  Conditions conditions_;
  std::mt19937 random_;
  std::normal_distribution<double> noise_;
  std::optional<Imu> previous_;
};
} // namespace sentry::fixture
