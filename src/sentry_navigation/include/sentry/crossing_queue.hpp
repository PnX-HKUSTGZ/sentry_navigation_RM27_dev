#pragma once
#include "sentry/planner.hpp"
#include <deque>

namespace sentry {
// A dense, stable near face can remain visible after the rear and
// both sides have disappeared. Bound only that plane, on the side
// occupied by the sensor. This never infers a complete parked box.
class StoppedEdge {
 public:
  std::optional<Track::Face> observe(const Track& o,const V2& p,const V2& goal,double t);
 private:
  int id_=0;
  double begin_=-1.,left_=0.,right_=0.,near_=0.;
  Track::Face face_{};
  struct Reading {double t=-1.,left=0.,right=0.,plane=0.;};
  std::array<Reading,6> recent_{};
  bool overlap(const Track& car,const V2& goal,double low,double high,double near);
};

// Recent, directly measured positions of vehicles passing across our
// path. A vehicle can reverse before the velocity estimate catches up.
// Old positions may veto entering its lane, never suggest motion, fill
// in a missed observation or establish that the road is clear.
class RecentLane {
  struct Mark {
    V2 p=V2::Zero();
    double t=-1.,radius=0.;
    int id=0;
  };
 public:
  // Inert data only. A hold still clears the live lane, the escape
  // side, the view and all plans. No mark can outlive its timestamp.
  class BrakeTrail {
    friend class RecentLane;
    std::array<Mark,9> points{};
    int count=0;
    double held=-1.;
  };
  std::optional<BrakeTrail> suspend(double now,double scan) const;
  bool restore(const BrakeTrail&,const std::vector<Track>& tracks,double now);
  void observe(const Track&,double t);
  void leaving(const Track& face,const V2& p,double t);
  V2 escapeSide(const V2& p,double t) const;
  bool entering(const Track&,const V2& p,const V2& v,const V2& command,
                double t,double delay) const;
  std::optional<V2> blindApproach(const V2& p,const V2& v,const V2& command,
                                   const std::vector<Track>& tracks,double t,double delay,
                                   bool* ahead=nullptr) const;
 private:
  bool closingOnLane(const Track& car,const V2& p,const V2& v,const V2& coast,
                     const V2& step,double t) const;
  std::optional<V2> unseenAhead(const Mark& last,const V2& p,const V2& coast,
                                const V2& step,double age) const;
  // Independent of the centroid trail. A clipped corner can still be
  // associated under the old ID while its leading edge has disappeared.
  struct Silhouette {
    double t=-1.;
    V2 low=V2::Zero(),high=V2::Zero(),v=V2::Zero();
  };
  struct Outline {
    int id=0;
    std::array<Silhouette,4> frames{};
    std::optional<V2> hiddenEdge(const V2& coast,const V2& step,double t) const;
    std::optional<V2> passingSide(const V2& coast,const V2& step,
                                  const std::vector<Track>& tracks,double t) const;
  };
  std::array<Outline,6> outlines_{},sides_{};
  Mark initial_{};
  V2 away_=V2::Zero(),heading_=V2::Zero();
  std::array<Mark,64> marks_{};
  size_t next_=0;
};

// Only used to price a route. Do not extend the lifetime of a track,
// a brake reservation or a clearance decision through an occlusion.
class ReversalHistory {
 public:
  void observe(const Track& car,double t);
  void observeNearGoal(const std::vector<Track>& tracks,const V2& goal,double t);
  const ReversingLane* lane(double t) const {
    return lane_ && t>=lane_->stamp && t-lane_->stamp<=Track::return_time?&*lane_:nullptr;
  }
  // Route cost only. Never used to steer a view, hold an existing
  // manoeuvre or establish that a vehicle has reversed.
  std::optional<ReversingLane> repeatedSection(double t) const;
 private:
  struct Mark {V2 p,v;double t;};
  int id_=0;
  std::deque<Mark> samples_;
  std::optional<ReversingLane> lane_;
};

// Watch a crossing that repeatedly blocks the last few metres on a
// flat floor. A vehicle moving away from the goal end of its lane may
// leave a second, entirely level route behind it. Measure the lane
// locally in one track. It never substitutes for the current scan.
class CrossingQueue {
 public:
  // Select a unique nearby car for view control only. Callers keep
  // the complete track list for every collision and route check.
  static const Track* watchTarget(const std::vector<Track>& tracks,
                                  const V2& p,const V2& goal,double t);
  // Aiming only. Never supplies a view time or grants a departure.
  static std::optional<V2> departureView(const V2& p,const V2& command,
                                          const Track& subject,double t,
                                          const ParkedApproach* parked=nullptr);
  static std::optional<V2> sharedView(const std::vector<Track>& tracks,const V2& p,
                                       const Track& subject,double t);
  static std::optional<V2> groupView(const std::vector<Track>& tracks,const V2& p,
                                     const V2& goal,double t);
  static std::optional<V2> brakingView(const std::vector<Track>& tracks,const V2& p,
                                       const V2& command,double t);
  static std::optional<V2> detourView(const ReversingLane& lane,const Track& car,
                                      const V2& p,const V2& command,double t);
  static const Track* conflict(const std::vector<Track>& tracks,
                               const V2& p,const V2& end,double t);
  struct Step {
    V2 end,look;
    bool across;
    bool prepare=false;
  };
  static std::optional<Step> alongFace(const V2& p,const V2& v,const V2& goal,
                                       const Track& car,double t);
  static std::optional<Step> parallelWait(const V2& p,const V2& v,const V2& goal,
                                          const std::vector<Track>& tracks,double t);

  void observe(const Track& o,double t);
  // The stop mask projects the car onto its entire possible return
  // lane at once. While actually crossing, check the same sensed car
  // at the time of each position on the way out, including reversal.
  // Never start a crossing, change sides or use a missed scan here.
  struct Exit {V2 command,look;};
  std::optional<V2> exitView(const V2& p,const V2& velocity,const V2& command,
                             const Track& o,double t) const;
  std::optional<V2> retreatView(const V2& p,const V2& velocity,const V2& command,
                                const Track& o,double t) const;
  std::optional<Exit> clearing(const V2& p,const V2& v,const V2& previous,const Track& o,
                               double t,double cap,double delay,double dt,
                               const char** veto=nullptr) const;
  bool crossingAt(double t) const {return passing_>=0. && t>=passing_ && t-passing_<=1.24;}
  bool observingExit(double t) const {return passing_>=0. && t>=passing_ && t-passing_<=1.90;}
  bool staged() const {return have_shoulder_ && passing_<0.;}
  std::optional<Step> shelter(const V2& p,const V2& v,const Track& o,double t) const;
  std::optional<V2> stationaryView(const V2& p,const V2& v,
                                   const std::vector<Track>& tracks,double t) const;
  bool keepBearing(const V2& p,const V2& low,const Track& o,double t);
  bool recheckShoulder(const V2& p,const V2& v,const V2& low,const Track& o,double t);
  const V2& exit() const {return end_;}

  // Screen a potential chord with a short rollout including command
  // transport, drive response and a stop or reversal along the observed
  // lane. These bounds are planning assumptions only. The live sweep,
  // visibility, braking and turn interlocks always retain their veto.
  static bool opening(const V2& p,const V2& v,const V2& end,const V2& lane,
                      const Track& o,double t,double cap,double delay);

  static bool levelWheels(const World& w,const V2& stop);
  std::optional<Step> choose(const V2& p,const V2& v,const V2& goal,const Track& o,
                            double t,double cap,double delay,const std::function<bool(const V2&)>& clear,
                            const World* support=nullptr);

  void shoulder(const V2& end){
    shoulder_=end;
    have_shoulder_=true;
  }

  void crossing(const V2& end,const V2& p,double t){
    if(passing_>=0. || (end-p).norm()<.20) return;
    end_=end;out_=(p-end).normalized();passing_=t;
  }
 private:
  V2 shoulder_=V2::Zero();
  bool have_shoulder_=false;
  int id_=0,direction_=0,turns_=0;
  double last_=-1.,begin_=-1.,extreme_=0.,passing_=-1.;
  double interrupted_=-1.;
  V2 origin_=V2::Zero(),axis_=V2::Zero(),a_=V2::Zero(),b_=V2::Zero();
  V2 end_=V2::Zero(),out_=V2::Zero();
};
} // namespace sentry
