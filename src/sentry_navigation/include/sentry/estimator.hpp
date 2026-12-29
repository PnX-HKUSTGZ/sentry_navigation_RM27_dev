#pragma once
#include "sentry/localizer.hpp"
#include "sentry/scan_pair.hpp"
#include <deque>
namespace sentry {
struct Imu {
  double t;
  V3 omega, acc; // raw, in imu_link
};
struct Joints {
  double t, yaw, roll, dyaw, droll;
};
// Information about one accepted scan. An IMU prediction has no new
// registration. An acquisition does not have a preceding local segment.
struct Registration {
  double from=-1.;
  V2 predicted=V2::Zero(),velocity_step=V2::Zero();
};
struct Motion {
  double t=0;
  Pose sensor,base,map_from_odom;
  V3 velocity=V3::Zero(),omega=V3::Zero(); // map-frame velocity and body angular rate
  Registration registration{};
};
struct InertialState {
  double t=0;
  Pose sensor;
  V3 velocity=V3::Zero();
};

// Boot has no inertial position reference. The second exposure must pass
// another global search, with no seed supplied by the first solution.
struct BootFix {
  double t;
  Pose base;
  bool corroborates(const BootFix& other) const {
    const double dt=t-other.t;
    return dt>=.05 && dt<=.42 && (base.p-other.base.p).norm()<.070 &&
           base.q.angularDistance(other.base.q)<.080;
  }
};

class Estimator {
 public:
  Estimator(const World& world,bool cuda,int side) : matcher_(world,cuda), cuda_(cuda), side_(side) {
    if(side < -1 || side > 1) throw std::invalid_argument("invalid team side");
  }
  std::string backend() const {return matcher_.backend();}
  std::string fallback() const {return matcher_.fallback();}
  void push(const Imu& m);
  void push(const Joints& m);
  // The only observations available to this class are IMU rates/specific force,
  // encoders, time and the instantaneous scanner frame.
  std::optional<Motion> correct(double stamp,const Cloud& scan);
  std::optional<Motion> predict(double stamp) const;
  bool trusted(double now) const;
  bool initialized() const {return state_.has_value();}
  // Only a known, level starting zone permits opening the turret without
  // a map pose. A previous trusted fix permanently disables this on course.
  bool needsStartView(double now) const {
    return side_ && !previous_ && !state_ && first_obscured_>=0. &&
           last_obscured_-first_obscured_>=.35 && now-first_obscured_<16. &&
           now>=last_start_scan_-.03 && now-last_start_scan_<.36 &&
           std::abs(now-imuStamp())<.06 && std::abs(now-jointStamp())<.06;
  }
  double lastScan() const {return state_ ? state_->t : -1.;}
  double imuStamp() const {return imu_.empty()?-1.:imu_.back().t;}
  double jointStamp() const {return joints_.empty()?-1.:joints_.back().t;}
  const Joints* joint() const {return joints_.empty()?nullptr:&joints_.back();}
  void reset(bool forget);
  SearchResult acquisition;
  PairMatch pair;
  Match match;
  std::string reason="WAIT_SENSORS";
  int corrections=0,rejected=0,acquisitions=0,tilt_retries=0,axis_updates=0;
  double innovation=0.;
 private:
  Localizer matcher_;
  bool cuda_;
  int side_;
  struct Sample : Imu { Q accumulated; };
  std::deque<Sample> imu_;
  std::deque<Joints> joints_;
  std::optional<InertialState> state_;
  std::optional<Pose> previous_;
  double previous_t_=-1,gyro_break_=-1;
  Q gyro_reference_=Q::Identity();
  struct LidarHint {
    double t;
    Pose base, sensor;
    V3 velocity;
    int confirmed=0;
    V3 base_velocity=V3::Zero();
    double yaw_rate=0;
  };
  std::optional<LidarHint> lidar_hint_;
  std::optional<InertialState> distant_candidate_;
  std::optional<BootFix> boot_candidate_;
  struct BootScan {
    double t,yaw;
    Cloud points;
  };
  std::optional<BootScan> rest_scan_;
  double first_obscured_=-1.,last_obscured_=-1.,last_start_scan_=-1.;
  Cloud reference_scan_;
  bool observeDuringHold(double t,const Cloud& scan,const Joints& joint);
  bool recoverGap(double t,const Cloud& scan,const Joints& joint);
  void correctAxes(const Cloud& scan);
  std::optional<Q> accumulated(double t) const;
  Pose map_from_odom_;
  int streak_=0,misses_=0;
  double next_search_=-1;
  std::optional<Q> gravity(double t,double joint) const;
  std::optional<Q> restGravity(double t,const Joints& joint,const Cloud& scan,
                               const std::optional<Q>& level);
  std::optional<Q> sweepGravity(double t,const Joints& joint) const;
  std::optional<Joints> sample(double stamp) const;
  std::optional<InertialState> integrate(double t,double horizon=1.) const;
};
}  // namespace sentry
