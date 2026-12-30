#pragma once
#include "sentry/planner.hpp"

namespace sentry {
// Recent, directly measured positions of vehicles passing across our
// path. A vehicle can reverse before the velocity estimate catches up.
// Old positions may veto entering its lane, never suggest motion, fill
// in a missed observation or establish that the road is clear.
class RecentLane {
 public:
  void observe(const Track&,double t);
  bool entering(const Track&,const V2& p,const V2& v,const V2& command,
                double t,double delay) const;
 private:
  struct Mark {
    V2 p=V2::Zero();
    double t=-1.,radius=0.;
    int id=0;
  };
  std::array<Mark,64> marks_{};
  size_t next_=0;
};

// Watch a crossing that repeatedly blocks the last few metres on a
// flat floor. A vehicle moving away from the goal end of its lane may
// leave a second, entirely level route behind it. Measure the lane
// locally in one track. It never substitutes for the current scan.
class CrossingQueue {
 public:
  // Select a unique nearby car for view control only. Callers keep
  // the complete track list for every collision and route check.
  static const Track* conflict(const std::vector<Track>& tracks,
                               const V2& p,const V2& end,double t);
  struct Step {
    V2 end,look;
    bool across;
  };

  void observe(const Track& o,double t);
  // The stop mask projects the car onto its entire possible return
  // lane at once. While actually crossing, check the same sensed car
  // at the time of each position on the way out, including reversal.
  // Never start a crossing, change sides or use a missed scan here.
  struct Exit {V2 command,look;};
  std::optional<Exit> clearing(const V2& p,const V2& v,const V2& previous,const Track& o,
                               double t,double cap,double delay,double dt,
                               const char** veto=nullptr) const;
  bool crossingAt(double t) const {return passing_>=0. && t>=passing_ && t-passing_<=1.24;}
  bool staged() const {return have_shoulder_ && passing_<0.;}
  std::optional<Step> shelter(const V2& p,const V2& v,const Track& o,double t) const;
  std::optional<V2> stationaryView(const V2& p,const V2& v,
                                   const std::vector<Track>& tracks,double t) const;
  const V2& exit() const {return end_;}

  // Screen a potential chord with a short rollout including command
  // transport, drive response and a stop or reversal along the observed
  // lane. These bounds are planning assumptions only. The live sweep,
  // visibility, braking and turn interlocks always retain their veto.
  static bool opening(const V2& p,const V2& v,const V2& end,const V2& lane,
                      const Track& o,double t,double cap,double delay);

  std::optional<Step> choose(const V2& p,const V2& v,const V2& goal,const Track& o,
                            double t,double cap,double delay,const std::function<bool(const V2&)>& clear);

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
  V2 origin_=V2::Zero(),axis_=V2::Zero(),a_=V2::Zero(),b_=V2::Zero();
  V2 end_=V2::Zero(),out_=V2::Zero();
};
} // namespace sentry
