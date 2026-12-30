#pragma once
#include "sentry/deskew.hpp"
#include "sentry/localizer.hpp"
#include "sentry/scan_pair.hpp"
#include <deque>
#include <functional>
#include <future>
namespace sentry {
struct Joints {
  double t, yaw, roll, dyaw, droll;
};
// On level stops a tilted scanner can see mostly ground. Form two
// non-overlapping groups of recent exposures, in their instantaneous
// chassis frames. Neither a planned stop nor an estimated pose supplies
// the translation measured between them.
class StopWindow {
 public:
  void clear(){frames_.clear();}
  void push(double t,const Pose& base,const Pose& arm,const Cloud& scan);
  std::optional<V3> velocity() const;
  // A small long-term displacement can hide a reversal under braking.
  // Inertial velocity variation can only veto the optical measurement.
  static bool steady(std::span<const V2> velocities);
 private:
  struct Frame {
    double t;
    Pose veto;
    Cloud local;
  };
  static constexpr size_t group=6;
  std::deque<Frame> frames_;
};
// Only for testing overlap of old views on a stopped chassis. This
// transform cannot replace inertial deskew on the navigation path.
std::optional<Cloud> centredView(const TimedScan& scan,const std::deque<Joints>& joints,double yaw);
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

// A sequence of overlapping scans may show that the stopped vehicle
// remained in the same place during a communications outage. It contains
// no global pose. Only a fresh acquisition can disambiguate and resume.
class StationaryViews {
 public:
  void add(double last_fix,double t,double joint,const Cloud& points);
  std::optional<double> unobserved(double last_fix,double now,double joint,const Cloud& fresh) const;
  int count() const {return count_;}
  bool split() const {return !earlier_.empty();}
  double span() const {return last_-first_;}
  const PairMatch& overlap() const {return overlap_;}
 private:
  static bool align(const Cloud& reference,const Pose& base,double joint,
                    const Cloud& points,PairMatch& relative);
  PairMatch overlap_;
  Cloud reference_,earlier_;
  Pose mount_,earlier_mount_;
  double first_=0.,last_=0.,blind_=0.,second_seen_=0.;
  int count_=0,recent_=0;
};

// A second, stricter geometric check for a chassis that coasts and
// rotates gradually after the stop command. Only a conservative duration
// is exposed to the recovery search. Never feed these poses into odometry.
class BrakingViews {
 public:
  void add(double last_fix,double t,double joint,const Cloud& points,bool anchored=false);
  std::optional<double> unobserved(double last_fix,double now,double joint,const Cloud& fresh,
                                   bool anchored=false) const;
  bool late(double last_fix) const {return count_ && first_-last_fix>1.8;}
  int count() const {return count_;}
  double settled() const {return tail_.empty()?0.:last_-tail_.front().first;}
  // A dense view of the floor can dilute the fractional contribution
  // of the two vertical walls. Require both the fraction and the actual
  // strength of the weakest horizontal direction in both registrations.
  static bool reciprocal(const PairMatch& forward,size_t n,const PairMatch& back,size_t m,
                         const Pose& loop);
  static bool constrained(const PairMatch& fit);
  // Two estimates of the same slow displacement in opposite directions.
  // Both must constrain horizontal translation after allowing rotation.
  static bool agreesAtRest(const PairMatch& forward,const PairMatch& back,
                           const Pose& origin,const Pose& old_arm,const Pose& arm,double dt);
 private:
  std::optional<Pose> relative(double gap,const Pose& sensor,const Cloud& points,
                               bool fresh=false,bool* inconclusive=nullptr) const;
  Cloud reference_;
  Pose mount_,last_view_;
  std::deque<std::pair<double,Pose>> tail_;
  int count_=0,recent_=0;
  bool missed_=false,pending_=false;
  double first_=0.,last_=0.,blind_=0.;
};

// Signed seconds from the exposure midpoint after encoder centring.
// Old interruption journals do not contain point times. They can use
// full scans only, never a time estimate inferred from point order.
struct ExposureEdges {
  Cloud early,late;
  static bool valid(float t){
    return std::isfinite(t) && std::abs(t)<=.5*maxExposure+1.e-6;
  }
  static ExposureEdges split(const Cloud& scan,const std::vector<float>& times);
};

// Supplement the relative stop proof on a surveyed map. Several blind
// intervals can jointly span the two halves even when no individual
// interval can. Each absolute check must independently exclude the mirror
// from the preceding checked position. These poses are never odometry.
class GapContinuity {
 public:
  void observe(const Localizer& matcher,bool cuda,double fix,const Pose& origin,
               double stamp,double joint,const Cloud& scan,bool relative_ready=true,
               const std::vector<float>& times={});
  bool append(double fix,const Pose& origin,double stamp,const SearchResult& fit,double joint,
              const std::optional<Q>& slope={});
  std::optional<double> horizon(double fix,const Pose& origin,double now) const;
  void intersect(Reach& reach,double fix,const Pose& origin,double now) const;
  bool corroborates(const Pose& base) const;
  bool inclined() const {return inclined_;}
  int timedLinks() const {return links_;}
  int count() const {return count_;}
 private:
  std::optional<SearchResult> bridge(const Localizer& matcher,bool cuda,double gap,
                  double joint,const Cloud& early,const Cloud& scan) const;
  Cloud late_;
  double late_yaw_=0.;
  int links_=0;
  Pose first_,last_,station_;
  bool inclined_=false;
  double anchor_=-1.,start_=-1.,stamp_=-1.;
  int count_=0;
};

// A narrowly bounded, endpoint-based quadrature for one missing cluster.
// This does not advance a timestamp or publish an IMU measurement.
struct ImuBracket {
  static bool usable(const Imu& a,const Imu& b,double receipt,double speed,double joint_rate){
    const double dt=b.t-a.t;
    return dt>maxImuGap && dt<=.041 && receipt>=b.t && receipt-b.t<=.010 &&
           speed>=0. && speed<1.30 && std::abs(joint_rate)<.18 &&
           a.omega.norm()<1.25 && b.omega.norm()<1.25 &&
           dt*(b.omega-a.omega).norm()<.015 &&
           std::abs(a.acc.norm()-9.81)<6. && std::abs(b.acc.norm()-9.81)<6. &&
           .5*dt*dt*(b.acc-a.acc).norm()<.005;
  }
  static Imu midpoint(const Imu& a,const Imu& b){
    return {.5*(a.t+b.t),.5*(a.omega+b.omega),.5*(a.acc+b.acc)};
  }
};

class Estimator {
 public:
  Estimator(const World& world,bool cuda,int side,bool field_stops=false)
    : matcher_(world,cuda), cuda_(cuda), side_(side), field_stops_(field_stops), world_(world) {
    if(side < -1 || side > 1) throw std::invalid_argument("invalid team side");
  }
  std::string backend() const {return matcher_.backend();}
  std::string fallback() const {return matcher_.fallback();}
  void push(const Imu& m,std::optional<double> bracket_receipt={});
  void push(const Joints& m);
  // A malformed exposure invalidates motion authorization immediately.
  // Keep the last anchor for recovery, then require three new corrections.
  void invalidateClock(){
    pending_fix_=-1.;
    delayed_={};
    coast_={};
    continuity_={};
    streak_=0;clearStops();calibration_view_.reset();reason="INVALID_SCAN_TIME";
  }
  bool removeBody(TimedScan& scan) const;
  bool compensate(TimedScan& scan) const;
  void checkDelayed(const TimedScan& frame,double now);
  // Offline journal only. An encoder-centred exposure can contribute
  // to the proof after the recorded break, never to the filter state.
  void replayDelayed(double fix,double t,double joint,const Cloud& scan,
                     const std::vector<float>& times={});
  // Passive replay tap for explicit diagnostic recordings. Receives only
  // time, encoder yaw and the actual scans examined by the overlap check.
  std::function<void(bool,double,double,double,const Cloud&,const std::vector<float>&)> record_view;
  int delayedViews() const {return delayed_.count();}
  bool splitViews() const {return delayed_.split();}
  int brakingViews() const {return coast_.count();}
  double settledSpan() const {return coast_.settled();}
  int coast_searches=0,late_searches=0;
  int checkedStops() const {return continuity_.count();}
  int timedChecks() const {return continuity_.timedLinks();}
  bool inclinedChecks() const {return continuity_.inclined();}
  int continuity_searches=0;
  double delayedSpan() const {return delayed_.span();}
  const PairMatch& delayedFit() const {return delayed_.overlap();}
  int delayed_checks=0,delayed_searches=0,delayed_turns=0;
  int skipped_checks=0,busy_fresh=0;
  double slowest_review_ms=0.;
  int bounded_intervals=0;
  double bounded_max_s=0.;
  double gap_bound_s=0.;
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
  // Explicit stationary restart only. An IMU break or an automatic reset
  // must never inherit this short-range prior.
  void restartAtRest(double now);
  // This request is independent of the start-zone side prior and is
  // disabled by any break in the sensor window or a completed restart.
  bool needsStationView(double now) const {
    return manual_anchor_>=0. && !state_ && previous_ && gyro_break_<=manual_anchor_ &&
           station_rivals_>=2 && now-manual_anchor_>=.55 && now-manual_anchor_<6. &&
           now>=station_scan_-.03 && now-station_scan_<.26 &&
           std::abs(now-imuStamp())<.06 && std::abs(now-jointStamp())<.06;
  }
  static bool sameStation(const Cloud& before,const Pose& then,const Cloud& after,
                          const Pose& current,const Q& rotation);
  int anchored_searches=0,anchored_fixes=0;
  SearchResult acquisition;
  PairMatch pair;
  Match match;
  std::string reason="WAIT_SENSORS";
  int corrections=0,rejected=0,acquisitions=0,tilt_retries=0,axis_updates=0;
  int slow_updates=0,slow_checks=0;
  int stacked_updates=0;
  int relative_updates=0;
  const V3& gyroBias() const {return gyro_bias_;}
  double innovation=0.;
 private:
  Localizer matcher_;
  bool cuda_;
  int side_;
  bool field_stops_;
  struct Sample : Imu { Q accumulated; bool bracketed=false; };
  double last_sparse_=-1.;
  std::deque<Sample> imu_;
  std::deque<Joints> joints_;
  std::optional<InertialState> state_;
  std::optional<Pose> previous_;
  double previous_t_=-1,gyro_break_=-1;
  double manual_anchor_=-1.,station_scan_=-1.;
  int station_rivals_=0;
  std::optional<BootFix> anchored_candidate_;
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
  StationaryViews delayed_;
  BrakingViews coast_;
  GapContinuity continuity_;
  // At most one historical view can be outstanding. The subscriber owns
  // the accepted proof. The task owns its copy and a separate search
  // cache. It cannot mutate the estimator or hold up a stop command.
  struct Review {
    StationaryViews rest;
    BrakingViews braking;
    GapContinuity chain;
    double ms=0.;
    void add(const Localizer& model,bool cuda,const Pose& origin,double fix,
             double t,double yaw,const Cloud& scan,const std::vector<float>& times);
  };
  const World& world_;
  std::shared_ptr<Localizer> review_matcher_;
  double pending_fix_=-1.;
  std::future<Review> review_;
  bool collectReview();
  std::optional<InertialState> distant_candidate_;
  std::optional<BootFix> boot_candidate_;
  struct BootScan {
    double t,yaw;
    Cloud points;
  };
  std::optional<BootScan> rest_scan_;
  std::optional<BootScan> calibration_view_;
  V3 gyro_bias_=V3::Zero();
  void calibrateAtRest(double t,const Joints& joint,const Cloud& raw);
  double first_obscured_=-1.,last_obscured_=-1.,last_start_scan_=-1.;
  Cloud reference_scan_;
  struct StillView {
    double t;
    Pose base,sensor;
    Cloud scan;
    bool rocking=false;
  };
  std::deque<StillView> quiet_;
  StopWindow stop_window_;
  void clearStops(){quiet_.clear();stop_window_.clear();}
  bool quietBrake(double t,const Pose& arm) const;
  void correctLowSpeed(const Cloud& scan,const Joints& joint,Registration& registration);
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
