#pragma once
#include "sentry/perception.hpp"
#include "sentry/spin.hpp"

namespace sentry {
struct Gimbal {
  bool connected=false,want_upright=false,spinning=false;
  Joints joints{};
  double ack_t=-1;
  bool ack_up=false;
  double last_excursion=-1.;
  bool withinStops() const {
    return std::abs(wrap(joints.yaw))<.025 && joints.roll>-.004 && joints.roll<.017;
  }
  void observe(const Joints& sample) {
    if(sample.t<=joints.t) return;
    joints=sample;
    // The encoder runs much faster than the control loop. Retain actual
    // excursions across ticks even when the current sample has settled.
    if(!withinStops()) last_excursion=sample.t;
  }
  bool locked() const {
    // The frozen roll joint has a physical stop at zero. Predict opening
    // for 40 ms, never continue a negative impact velocity through that
    // stop. Actual lower-limit excursions are checked independently.
    const double opening=std::max(0.,joints.roll)+.04*std::max(0.,joints.droll);
    return connected && !spinning && !want_upright && withinStops() &&
           joints.t-last_excursion>.030 && std::isfinite(joints.droll) && opening<.025;
  }
  bool raisedForView() const {
    return connected && want_upright && std::abs(joints.roll-kPi/2)<.022 &&
           std::abs(joints.droll)<.05;
  }
  bool ready(bool up) const {
    return connected && !spinning && want_upright==up &&
      std::abs(wrap(joints.yaw))<.025 && std::abs(joints.dyaw)<.06 &&
      std::abs(joints.roll-(up?kPi/2:0))<.022 && std::abs(joints.droll)<.05;
  }
};
// Convert the two ROS timestamps separately. At 50 Hz a subtraction
// such as 1.20 - 1.04 can lose a whole control tick to roundoff.
inline bool dwellElapsed(double begin,double end,double required){
  const auto ns=[](double t){return std::llround(t*1.e9);};
  return begin>=0. && end>=begin && ns(end)-ns(begin)>=ns(required);
}

struct Command {
  V2 world=V2::Zero();
  double yaw_rate=0;
  std::optional<bool> request_up;
  bool success=false,abort=false,rest=false;
};
struct Goal {
  V2 p;
  double yaw;
};
enum class Phase { idle, plan, drive, align, fold, cross, raise, settle, wait, turn, look, park,
                   orient, narrow, dock };
const char* name(Phase p);

// A temporary conflict in the predicted lane can otherwise cause two
// complete changes of viewing direction while the robot decelerates.
class RouteHold {
 public:
  bool active() const {return until_>=0.;}
  void clear(){until_=-1.;}
  bool safe(const Motion& m,const std::vector<Track>& tracks,double t) const;
  bool wait(const Plan& route,const Plan& detour,const Motion& m,
            const std::vector<Track>& tracks,double t);
 private:
  double until_=-1.;
};

// Estimate the velocity bias left by braking across the observed rail.
// The planar drive has a 10.2 kg / 80 N per (m/s) response time. This
// observer operates only during a fast lateral arrival outside a gate.
struct SideBrake {
  double rate=0.,bias=0.;
  bool approaching=false;
  // Expected lateral error after releasing a loaded brake. The planar
  // velocity response contributes about 0.13 s of coast. Friction and
  // integral decay shorten both the coast and the 0.5 s of stored load.
  // This is only a release trigger. The wall estimate and measured stop
  // are still required before folding.
  static double coast(double offset,double speed,double resistance){
    return offset+.105*speed+.38*resistance;
  }
  // On a lateral arrival the chassis can coast through the whole
  // alignment band before the next scan. Apply a small brake only
  // while the motion still points towards the centre. An opposing
  // integral load can stop it short, so leave that case to coast().
  double trim(double offset,double speed) const {
    if(!approaching || offset*speed>=0. || std::abs(speed)<=.21 ||
       std::abs(speed)>=1.09 || std::abs(offset)<=.006 ||
       std::abs(offset)>=.125 || bias*std::copysign(1.,speed)<=-.045) return 0.;
    const double overrun=.118*std::abs(speed)-std::abs(offset);
    return -std::copysign(std::clamp(10.*(overrun-.004),0.,.05),speed);
  }
  double update(double dt,double offset,double speed,double command,bool measured){
    if(!measured || offset*speed>.001 || dt<=0. || dt>.045){
      *this={};
      return 0.;
    }
    if(approaching){
      const double residual=.5*(rate+speed)-command+(10.2/80.)*(speed-rate)/dt;
      bias+=dt/(.085+dt)*(std::clamp(residual,-.30,.30)-bias);
    } else if(std::abs(offset)>.05 && std::abs(speed)>.36) approaching=true;
    rate=speed;
    if(bias*offset<=0.) return 0.;
    return std::clamp(bias,-.115,.115);
  }
};

// Identify residual planar drive effort from a sustained deceleration.
// Arm on a moving approach. Once armed, a zero crossing of the command
// during deceleration is informative too. Reset on a gap or a new phase.
struct StopLoad {
  V2 previous=V2::Zero(),load=V2::Zero();
  double age=-1.;
  // On an axial approach the tyres can straddle a small lip until
  // braking ends. While the chassis is banked the observed resistance
  // includes that contact. Fully compensating it will keep pulling to
  // one side after levelling. Use only a sustained, same-side tilt and
  // taper off within the measured alignment band before a release.
  double bank_time=0.;
  double railLoad(double dt,double bank,double error,double speed,double residual,bool axial){
    if(!axial || dt<.008 || dt>.038 || std::abs(bank)<.010 || std::abs(bank)>.022 ||
       std::abs(error)>.010 || std::abs(speed)>.060 || bank*bank_time<0.){
      bank_time=0.;
      return residual;
    }
    bank_time+=std::copysign(dt,bank);
    if(std::abs(bank_time)<.10 || residual*bank<=0. || std::abs(residual)>.052)
      return residual;
    const double coast=std::copysign(1.,bank)*(error+.12*speed);
    const double margin=std::clamp((.009-coast)/.004,0.,1.);
    return residual-margin*std::clamp(3.3*bank,-.046,.046);
  }
  // Support a stop beside a stationary vehicle only while both
  // position and motion are well constrained. Check the full final
  // chord, not just its ends. Keep an expanded rectangle around each
  // measured body, or require generous clearance from the entire disk.
  static bool beside(const Track& o,const V2& p,const V2& goal,double t){
    if(o.surface() || o.unseen || !o.parked() || o.departing || !o.v.isZero() ||
       o.hits<6 || t-o.stamp<0. || t-o.stamp>1.65) return false;
    const V2 step=goal-p;
    const double u=std::clamp((o.p-p).dot(step)/std::max(1.e-8,step.squaredNorm()),0.,1.);
    if((p+u*step-o.p).norm()>kRadius+o.radius+.34) return true;
    if(o.confirmedFace(t))
      return std::min(o.faceSeparation(p),o.faceSeparation(goal))>kRadius+.065;
    if(!o.shapeKnown() || o.box.observations<5) return false;
    const V2 gap=(o.box.low-p.cwiseMax(goal)).cwiseMax(p.cwiseMin(goal)-o.box.high);
    return gap.cwiseMax(0.).norm()>kRadius+.070+.065;
  }
  // Shape the last part of a straight deceleration while there is still
  // momentum to absorb the change. A 10.2/80 s velocity response with
  // these gains is close to critically damped. Keep the cross-track
  // correction intact, and hand off to the ordinary hold at low speed.
  static V2 capture(const V2& nominal,const V2& delta,const V2& v,
                    const V2& axis,double limit){
    const double speed=v.dot(axis),remaining=delta.dot(axis);
    if(speed<=.10 || speed>=1.65 || remaining<=.004 || remaining>=.215 ||
       (v-speed*axis).norm()>.085 || (delta-remaining*axis).norm()>.018)
      return nominal;
    const double before=nominal.dot(axis);
    const double room=std::sqrt(std::max(0.,limit*limit-(nominal-before*axis).squaredNorm()));
    const double effort=std::clamp(28.*remaining-2.52*speed,-std::min(room,.6*speed),room);
    return nominal+std::clamp(effort-before,-.30,.30)*axis;
  }
  // The wheel controller retains integral effort even after a stop.
  // Aim slightly against that load while the last few centimetres of
  // motion can still absorb it. Bound the correction before the vector speed limit.
  static double lateralStep(double nominal,double error,double rate,double residual){
    if(std::abs(residual)<=.010) return 0.;
    const double effort=std::clamp(2.4*residual,-.20,.20);
    const double target=std::clamp(-6.9*error-.77*rate-effort,-.38,.38);
    return std::clamp(target-nominal,-.14,.14);
  }
  V2 update(double dt,const V2& v,const V2& last,bool open,bool beside_stop=false){
    if(!open || dt<.008 || dt>.038 || v.norm()>1.6){
      *this={};
      return V2::Zero();
    }
    if(age<0.){
      if(v.norm()>.38 && last.norm()>=.035){previous=v;age=0.;}
      return V2::Zero();
    }
    const V2 residual=.5*(v+previous)-last+(10.2/80.)*(v-previous)/dt;
    previous=v;
    load+=dt/(.075+dt)*(bounded(residual,.24)-load);
    age+=dt;
    // Reject large impacts, weak evidence and a prolonged stall.
    if(age<.10 || age>=.87 || load.norm()<.019) return V2::Zero();
    if(load.norm()<.165) return load;
    // A cautious approach beside a parked vehicle can arrive with
    // sustained opposing effort. Distinguish it from an impact before
    // applying the same bounded compensation as on an open landing.
    if(beside_stop && age>=.18 && load.norm()<.221 &&
       (residual-load).norm()<.062 && v.norm()<.30 && load.dot(last)<-.012)
      return bounded(load,.164);
    return V2::Zero();
  }
};

// Keep the measured edge of a parked neighbour in the low lidar sector
// until the final turn. Its larger, unobserved disk may otherwise block
// the goal halfway through the stop. This changes only the viewing angle.
struct ParkingView {
  static std::optional<double> rate(const Motion& m,const Goal& goal,
                                    const std::vector<Track>& tracks,double t,double left){
    const V2 p=m.base.xy(),chord=goal.p-p;
    const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
    if(left>3.40 || left<.55 || low.norm()<.32 ||
       std::abs(chord.norm()-left)>.46 || chord.dot(m.velocity.head<2>())<=.15*left)
      return {};
    const Track* target=nullptr;
    for(const auto& o:tracks){
      if(o.unseen || o.surface() || o.departing || !o.v.isZero()) return {};
      if((goal.p-o.p).norm()>kRadius+o.radius+.11) continue;
      if(target || !o.shapeKnown() || !StopLoad::beside(o,p,goal.p,t)) return {};
      target=&o;
    }
    if(!target) return {};
    const V2 to=target->p-p;
    if(to.dot(chord)<.81*to.norm()*chord.norm()) return {};
    const double error=wrap(goal.yaw-m.base.heading());
    const double angle=std::atan2(normal(low).dot(to),low.dot(to));
    // No detour if the requested final heading already observes the car.
    // Do not chase an object behind the current field of view.
    if(std::abs(wrap(angle-error))<1.85) return {};
    const double omega=m.omega.z();
    if(left<=1.80){
      return std::clamp(ArrivalTurn::rate(error,omega,6.8*error-.42*omega),-3.8,3.8);
    }
    // Start braking the sweep while the measured edge is still in
    // view. A fast scan needs several control ticks to reverse. Do not
    // pursue a body which has already gone behind the low sector.
    if(std::abs(angle)>1.96 || (std::abs(angle)>1.72 && t-target->stamp>.36)) return {};
    // Keep the car within the middle of the exposure and leave less
    // rotation for the final yaw servo. Never stop scanning completely.
    const double bias=std::clamp(wrap(error-angle),-.55,.55);
    const double rate=std::clamp(6.8*wrap(angle+bias)-.50*omega,-2.75,2.75);
    return std::copysign(std::max(.04,std::abs(rate)),rate);
  }
};

class Navigator {
 public:
  Navigator(const World& world,PlannerConfig cfg):w_(world),cfg_(cfg),planner_(world,cfg){}
  bool accept(Goal goal,double now);
  bool advance(Goal goal,double now);
  void cancel();
  void hold();
  void reset();
  bool canReviseMap() const;
  void refreshMap(double now);
  bool wantSweep() const;
  const SpinMonitor& spin() const {return spin_;}
  bool usingAxis() const {return axis_;}
  bool spinRestricted() const {return limited_spin_;}
  double clearance() const {return slack_;}
  double foldBias() const {return fold_bias_;}
  Command update(const Motion& m,const Perception& scene,const Gimbal& gimbal,double now,
                 const std::vector<Track>& peers={});
  Phase phase() const {return phase_;}
  const Plan& plan() const {return plan_;}
  int gate() const {return transit_?transit_->gate:-1;}
  bool committed() const {
    return phase_==Phase::fold || phase_==Phase::cross ||
           phase_==Phase::raise || phase_==Phase::narrow;
  }
  std::optional<double> viewAge() const {return view_age_;}
  double lateral() const {return lateral_;}
  double targetYaw() const {return heading_;}
  double shift() const {return offset_;}
  double remaining() const {return left_;}
  double goalOffset() const {return goal_?(goal_->p-requested_).norm():0.;}
  bool parking() const {return phase_==Phase::park;}
  bool busy() const {return goal_.has_value() && !parking();}
  const std::string& detail() const {return detail_;}
  const std::string& interlock() const {return interlock_;}
  int replans=0,brakes=0;
  double plan_ms=0;
 private:
  void set(Phase p,double now);
  void releaseAtGrade(const Motion& m,const Perception& scene,double t,Command& cmd);
  bool raisedStep(const V2& direction) const;
  std::optional<V2> stepAssist(const Motion& m,const V2& normal,double t,bool clear);
  V2 follow(const Motion& m);
  V2 straightStop(const Motion& m,const V2& nominal) const;
  bool clearRun(const Motion& m,const V2& command) const;
  V2 regulate(const Motion& m,const V2& to,double limit,double gain=4.4) const;
  std::optional<V2> viewpoint(const Motion& m,const Perception& scene,
                              const V2& desired,double t) const;
  bool risk(const Motion& m,const V2& cmd,const std::vector<Track>& tracks,double now) const;
  Command stop(std::string why);
  const World& w_;
  PlannerConfig cfg_;
  Planner planner_;
  SpinMonitor spin_;
  bool axis_=false, correcting_=false, near_walls_=false;
  bool limited_spin_=false;
  double travel_heading_=0.,last_restriction_=-1.;
  bool restaged_=false;
  double centre_until_=-1.,centre_load_=0.;
  SideBrake side_brake_;
  StopLoad stop_load_;
  struct StepAssist {
    V2 direction=V2::Zero(),start=V2::Zero();
    double since=-1.,until=-1.,yaw=0.;
    bool used=false,turning=false,unloaded=false;
    void release(){since=until=-1.;}
  } step_;
  double release_until_=-1.,aligned_rest_until_=-1.;
  struct GradeTurn { V2 start,direction; double since,yaw; };
  std::optional<GradeTurn> grade_turn_;
  std::optional<V2> exit_pivot_;
  double exit_shift_=-1.;
  double fold_bias_=0.;
  std::optional<double> view_age_;
  double spin_rate_=cfg_.spin_rate,spin_command_=0,slack_=0,turn_bias_=0;
  Phase phase_=Phase::idle;
  std::optional<Goal> goal_;
  V2 requested_=V2::Zero();
  std::optional<Passage> transit_;
  Plan plan_;
  RouteHold route_hold_;
  V2 last_=V2::Zero();
  V2 hold_point_=V2::Zero();
  V2 turn_point_=V2::Zero();
  enum class Dock { approach, rotate, finish, leave };
  Dock dock_=Dock::approach;
  std::optional<V2> bend_;
  double last_look_=-10.,sweep_brake_until_=-1.;
  bool at_turn_point_=false;
  bool slope_stop_=false;
  bool level_stop_=false;
  V2 brake_tilt_=V2::Zero();
  double slope_bias_=0.,brake_relief_=0.;
  V2 brake_position_=V2::Zero(),brake_drift_=V2::Zero(),brake_preload_=V2::Zero();
  size_t cursor_=0;
  std::string detail_,interlock_;
  double began_=0,last_t_=-1,entered_=0,still_=-1,planned_=-1,retry_=-1,stalled_=-1;
  double planned_scan_=-1;
  double parked_=-1,offset_=0,lateral_=0,heading_=0,left_=0,view_wait_=-1;
  double last_wall_=-1, blocked_since_=-1, correction_start_=-1;
  void centre(const Motion& m,const Aperture& view,const Gate& gate,double dt);
  int avoid_=-1;
};
}  // namespace sentry
