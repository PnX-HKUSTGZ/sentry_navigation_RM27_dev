#pragma once
#include "sentry/perception.hpp"
#include "sentry/spin.hpp"
#include "sentry/crossing_queue.hpp"
#include "sentry/parking_strip.hpp"

namespace sentry {
// Immediately after a lift, transient traffic can make the return trip
// through the same gate look cheaper at both ends. Give the exit side a
// bounded opportunity to clear, without changing any occupancy checks.
struct GateExitMemory {
  int gate=-1;
  V2 landing=V2::Zero();
  double cleared=-1.;
  void remember(const Passage& link,double now){
    gate=link.gate;
    landing=link.exit;
    cleared=now;
  }
  int exclusion(const V2& p,double now,int failed) const {
    if(failed>=0 || now<cleared || now-cleared>=4. || (p-landing).squaredNorm()>1.)
      return failed;
    return gate;
  }
};

// Before the very first scan the vehicle and its command receiver may
// still be starting. Run the idle stop loop at lidar cadence. An actual
// scan, a task or a clock rewind permanently arms the 50 Hz controller.
// Every untrusted control cycle still publishes an explicit stop.
class InitialStandstill {
 public:
  bool due(double now,bool scan,bool task){
    if(scan || task || !std::isfinite(now) || now<last_) armed_=true;
    if(armed_) return true;
    if(last_>=0. && now-last_<.099999) return false;
    last_=now;
    return true;
  }
 private:
  bool armed_=false;
  double last_=-1.;
};

// The inertial prediction can remain accurate after loss of a lidar packet,
// but it cannot reveal a new obstacle. Limit the age of the actual scene
// separately. A slower speed *after* braking cannot renew an old scene.
class SceneGuard {
 public:
  // A field controller need not spend the entire 60 ms localization
  // allowance still driving at cruise speed. Bound the travel possible
  // since the last inertial observation. This gate can only withdraw
  // permission, never repair a gap or declare the pose trustworthy.
  static bool inertial(double age,double speed){
    if(!std::isfinite(age+speed) || age<-.03 || speed<0.) return false;
    const double limit=std::clamp(.078/std::max(speed,1.),.032,.060);
    return age<limit;
  }
  bool allow(double now,double scan,double speed){
    if(!std::isfinite(now+scan+speed) || scan<=0. || scan>now+.03 || scan<=blocked_) return false;
    const double limit=.30-.105*std::clamp((std::abs(speed)-.75)/.95,0.,1.);
    if(now-scan<limit) return true;
    blocked_=scan;
    ++stops_;
    return false;
  }
  void reset(){blocked_=-1.;}
  size_t stops() const {return stops_;}
 private:
  double blocked_=-1.;
  size_t stops_=0;
};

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
  // A large yaw reversal at a ramp lip can pull the folded head off its
  // home stop even when it is locked at command time. The drive torque
  // follows the difference between requested and measured angular rate.
  // Reserve room for the encoder delay and the next two control ticks.
  double foldedYaw(double request,double chassis_rate,double now,double stuck_s=0.,
                   bool advancing=false) const {
    if(!locked() || !std::isfinite(request+chassis_rate+joints.dyaw+now)) return 0.;
    if(request==0.) return 0.;
    const double sign=std::copysign(1.,request);
    const double horizon=.040+std::clamp(now-joints.t,0.,.060);
    const double angle=wrap(joints.yaw);
    const double load=std::max(-sign*angle,-sign*(angle+horizon*joints.dyaw));
    // Reduce effort only in the direction that would increase deflection.
    // A hard interlock or a brake must still issue zero immediately.
    // A braked tyre on a lip can need extra static effort. Ramp it in
    // only after sustained rest and release on the first measured motion.
    const bool rest=std::abs(chassis_rate)<.030 &&
        std::abs(joints.dyaw)<.035 && now-joints.t<.020 && now>=joints.t;
    // A sustained brake against a tilted wheel can hold the locked joint
    // at 4-6 mrad. Taper the static effort according to the worse of the
    // current and projected excursions, including motion towards zero.
    const double excursion=std::max(std::abs(angle),std::abs(angle+horizon*joints.dyaw));
    const double rest_reserve=std::clamp((.008-excursion)/.004,0.,1.);
    double extra=rest?rest_reserve*std::clamp(1.6*(stuck_s-.15),0.,.65):0.;
    // A tilted axle can also sustain a slow disturbance for several
    // tenths of a second while the yaw joint is almost stationary.
    // Keep damping that disturbance, using both angle and opening rate
    // to reserve travel. Never apply the extra damping to a stopped pivot.
    if(advancing && now>=joints.t && now-joints.t<.023 && std::abs(angle)<.017){
      const double closing=std::clamp((.155+sign*joints.dyaw)/.080,0.,1.);
      const double reserve=std::clamp((.017-load)/.009,0.,1.);
      extra=1.05*reserve*closing;
    }
    const double budget=std::clamp((.022-load)/.016,0.,1.05)+extra;
    const double limit=std::clamp(sign*chassis_rate+budget,0.,.90+extra);
    return sign*std::min(std::abs(request),limit);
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

// An independent, absolute encoder can verify a requested lift even while
// localization is down. A past observation alone cannot release the base.
struct LiftReceipt {
  double since=-1.,last=-1.,confirmed=-1.,resumed=-1.;
  void observe(const Gimbal& g,double entered,double receipt){
    const double stamp=g.joints.t;
    if(!g.ready(true) || !g.ack_up || g.ack_t<entered || stamp<g.ack_t ||
       stamp>receipt+.002 || stamp<=last){
      since=last=confirmed=-1.;
      return;
    }
    if(since<0. || stamp-last>.030){
      since=stamp;
      confirmed=-1.;
    }
    last=stamp;
    if(confirmed<0. && receipt<=entered+6. && stamp<=entered+6. &&
       dwellElapsed(since,stamp,.08)) confirmed=stamp;
  }
  bool current(const Gimbal& g,double entered,double t) const {
    return confirmed>=entered && confirmed<=entered+6. && last==g.joints.t &&
           t>=last && t-last<.06 && g.ack_up && g.ack_t>=entered && g.ready(true);
  }
};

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
  bool atExit() const {return at_exit_;}
  void clear(){until_=-1.;cruise_=at_exit_=false;}
  bool safe(const Motion& m,const std::vector<Track>& tracks,double t,
            bool preview=false) const;
  bool wait(const Plan& route,const Plan& detour,const Motion& m,
            const std::vector<Track>& tracks,double t,bool flat_brake=false);
  bool checkReversal(const Plan& route,const Plan& detour,const Motion& m,
                     const std::vector<Track>& tracks,double t,double view_start);
  bool checkLane(const Plan& route,const Plan& detour,const ReversingLane& lane,
                 const Motion& m,const std::vector<Track>& tracks,double t);
 private:
  double until_=-1.;
  bool cruise_=false,at_exit_=false;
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
  V2 previous_request=V2::Zero();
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
  // For a short stop protect the complete remaining chord, the
  // braking sweep and more than the longest dwell. A far-away car
  // need not disable load estimation and yaw damping. Never use
  // this test to allow travel, release a passage or skip a scan.
  static bool distant(const Track& o,const V2& p,const V2& goal,double t){
    const V2 chord=goal-p;
    const double age=t-o.stamp;
    if(!p.allFinite() || !goal.allFinite() || chord.norm()>1.25 ||
       o.id<=0 || o.unseen || !o.v.allFinite() || !o.inbound.allFinite() ||
       !o.p.allFinite() || !o.brake_hint.allFinite() || !std::isfinite(o.anchor_radius) ||
       !std::isfinite(o.radius) || o.radius<=0. || !std::isfinite(age) ||
       age<0. || age>std::min(1.20,o.lifetime())) return false;
    const double projection=(o.p-p).dot(chord)/std::max(chord.squaredNorm(),1.e-9);
    const V2 closest=p+std::clamp(projection,0.,1.)*chord;
    const double speed=std::max({2.35,o.v.norm()+.70,o.brake_hint.norm()+.70,o.inbound.norm()+.70});
    const double buffer=kRadius+std::max({.50,o.radius,o.anchor_radius})+.24;
    const double guard=buffer+(.90+age)*speed;
    return (o.p-closest).squaredNorm()>guard*guard;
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
  V2 update(double dt,const V2& v,const V2& last,bool open,bool beside_stop=false,
            double delay=0.){
    if(!open || dt<.008 || dt>.038 || v.norm()>1.6 ||
       !std::isfinite(delay) || delay<0. || delay>dt+.002){
      *this={};
      return V2::Zero();
    }
    if(age<0.){
      if(v.norm()>.38 && last.norm()>=.035){previous=v;previous_request=last;age=0.;}
      return V2::Zero();
    }
    // Estimate effort over the interval that produced the observed
    // velocity change. During hard braking the previous request may
    // still be on the wire for most of the observation interval.
    const V2 applied=last+std::min(1.,delay/dt)*(previous_request-last);
    const V2 residual=.5*(v+previous)-applied+(10.2/80.)*(v-previous)/dt;
    previous=v;previous_request=last;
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

// While the scanner crosses the end of a stationary face, the visible
// centre can take two large steps sideways. Brake immediately. Before
// changing the route or turning the chassis, wait on this bearing for
// at most two more exposures. A closing face always goes straight to
// the usual departure and clearance checks.
struct ParkingRecheck {
  double first=-1.,last=-1.;
  int edge_id=0;
  double last_view=-1.;
  Track::Bounds earlier{};
  // On the return arc the far end can be clipped while the near
  // plane and one lateral corner stay put. Check both across three
  // dense scans. Any real advance of the near plane takes priority.
  bool openingSide(const ParkedApproach& face,const Track& o){
    if(o.stamp==last_view) return false;
    const auto a=earlier;
    const auto& b=o.previous_strip;
    const auto& c=o.strip;
    const bool continuous=edge_id==o.id && o.stamp-last_view>=.055 &&
        o.stamp-last_view<=.145;
    earlier=(o.step_dt>=.055 && o.step_dt<=.145)?b:Track::Bounds{};
    edge_id=o.id;last_view=o.stamp;
    if(!continuous || o.split_axis>=0 || std::min({a.observations,b.observations,c.observations})<650)
      return false;
    const int k=face.axis,s=1-k;
    const auto front=[&](const auto& r){return face.sign>0?r.high[k]:r.low[k];};
    const auto back=[&](const auto& r){return face.sign>0?r.low[k]:r.high[k];};
    const bool positive=o.brake_hint[s]>0.;
    const auto fixed=[&](const auto& r){return positive?r.low[s]:r.high[s];};
    const auto edge=[&](const auto& r){return positive?r.high[s]:r.low[s];};
    const double first_step=edge(b)-edge(a),step=edge(c)-edge(b);
    return std::abs(front(c)-front(a))<.012 && std::abs(front(b)-front(a))<.009 &&
           std::abs(front(c)-front(b))<.009 && std::abs(back(c)-back(b))<.035 &&
           std::abs(fixed(c)-fixed(a))<.011 && std::abs(fixed(b)-fixed(a))<.011 &&
           std::abs(fixed(c)-fixed(b))<.011 && std::abs(first_step)>.035 &&
           first_step*step>0. && std::abs(step)>.042 && std::abs(step)<.145 &&
           step*o.brake_hint[s]>0. && std::abs(step-2.*o.last_step[s])<.018;
  }
  // On the return arc a widening view can move the reported midpoint
  // sideways as fast as a real car. Require two broad raw strips, a
  // stationary side, and both ends along the approach axis. This can
  // request a zero command only. It never validates the stopping pose.
  static bool widening(const Track& o,int axis){
    const auto& e=o.edges;
    if(axis<0 || axis>1 || e.end!=o.stamp || e.end-e.begin<.055 || e.end-e.begin>.15 ||
       !e.older.observations || !e.previous.observations || o.strip.observations<80 ||
       !o.last_step.allFinite() || !o.brake_hint.allFinite()) return false;
    const V2 low=e.previous.low-e.older.low,high=e.previous.high-e.older.high;
    const int side=1-axis;
    const bool positive=o.brake_hint[side]>0.;
    const double stable=positive?low[side]:high[side];
    const double expanded=positive?high[side]:-low[side];
    const double step=std::abs(o.last_step[side]);
    return low.allFinite() && high.allFinite() &&
           std::max(std::abs(low[axis]),std::abs(high[axis]))<.014 &&
           std::abs(stable)<.011 && expanded>.042 && expanded<.145 &&
           o.last_step[side]*o.brake_hint[side]>0. && step>.018 &&
           std::abs(2.*step-expanded)<.018;
  }
  bool hold(const ParkedApproach& face,const Track& o,double t){
    if(face.id<=0 || o.id!=face.id || face.axis<0 || face.axis>1 ||
       !o.shapeKnown() || o.unseen || o.hits<8 || o.measured.observations<5 ||
       !std::isfinite(t+o.stamp+o.brake_hint.norm()) ||
       t<o.stamp || t-o.stamp>.16 || std::abs(o.brake_hint[face.axis])>.08 ||
       std::abs(o.last_step[face.axis])>.020 || o.stamp<last ||
       (first>=0. && (t-first>.305 || o.stamp-last>.15))){
      *this={};return false;
    }
    const bool opening=openingSide(face,o);
    if(first<0.){
      if(std::abs(o.brake_hint[1-face.axis])<=.20 || o.anchor_radius<.32 ||
         o.last_extent<.30 || (o.last_extent>o.anchor_radius-.025 &&
                              !widening(o,face.axis) && !opening)) return false;
      first=last=o.stamp;
    }
    if(o.stamp>last){
      if(last>first){*this={};return false;}
      last=o.stamp;
    }
    return true;
  }
};

// The spin has to stop when control is released. A cropped corner
// cannot confirm that a neighbouring car remained still. Require a
// view of both ends on a near-complete lateral span after braking.
// This evidence is local to the final dwell, never a clearance grant.
struct ParkingHandoff {
  HeadOnDwell head_on{};
  int id=0;
  double first=-1.,last=-1.;
  V2 ends=V2::Zero();
  // When the goal faces away, the scanner covers the lateral exit
  // and the vehicle in turn. Reacquire the full face on the return
  // sweep before relinquishing motion control.
  int scanned=0;
  bool wide=false;
  // Returning from the exit can uncover the whole face in one frame.
  // The preceding cropped frame cannot confirm that the newly visible
  // edge is stationary. Compare independent scans, never control ticks.
  double full_stamp=-1.,full_front=0.;
  bool confirmed=false;
  bool confirmReturn(bool visible,double front){
    if(!visible || !std::isfinite(front+first+last) || first<0. || last<first){
      full_stamp=-1.;
      confirmed=false;
      return false;
    }
    if(full_stamp<first || last<full_stamp || last-full_stamp>.15 ||
       front-full_front>.008){
      full_stamp=last;
      full_front=front;
      confirmed=false;
      return false;
    }
    if(last-full_stamp>=.060){
      full_stamp=last;
      full_front=front;
      confirmed=true;
    }
    return confirmed;
  }
  bool reacquired(double angle,double rate,bool broad,bool returned=false){
    if(!std::isfinite(angle+rate) || angle<1.87 || angle>3.06 || std::abs(rate)>1.90){
      scanned=0;return false;
    }
    if(!scanned && (broad || wide)) scanned=1;
    if(scanned==1 && rate<-.38 && angle<2.45) scanned=2;
    if(scanned==2 && rate>.38 && angle<2.50) scanned=3;
    // Once released the joint goes home. A broad scan near the end
    // of the return stroke can already be leaving the side sector.
    // Predict the angle after the stationary handoff using the same
    // encoder response as ParkingScan. Only defer release here. This
    // prediction is never evidence for the next action.
    if((scanned!=3 && !returned) || !broad || rate< -1.5) return false;
    constexpr double interval=.80,home_rate=-1.5,accel=3.2;
    const double braking=std::min(interval,(rate-home_rate)/accel);
    const double projected=angle+rate*braking-.5*accel*braking*braking+
                           home_rate*(interval-braking);
    return projected>=1.72;
  }
  bool stationary(const ParkedApproach& face,const Track& o,double brake,double t){
    const int k=face.axis;
    if(face.id<=0 || o.id!=face.id || k<0 || k>1 || !o.shapeKnown() || o.unseen ||
       o.split_axis>=0 || o.brake_hint.norm()>.08 || o.hits<8 ||
       o.strip.observations<80 || o.measured.observations<5 ||
       !std::isfinite(brake+t+o.stamp) || brake<0. || t<o.stamp ||
       t-o.stamp>.17 || o.stamp<brake || o.stamp<last ||
       !o.strip.low.allFinite() || !o.strip.high.allFinite()){
      *this={};return false;
    }
    const V2 size=o.strip.high-o.strip.low;
    const V2 extent=o.measured.high-o.measured.low;
    // Preserve the edge history while the return sweep is moving
    // across the side of the car. Both normal ends must still be
    // measured throughout. Only a wide final exposure can release it.
    if(!(size[k]>.38 && size[k]>=.76*extent[k] &&
         size[1-k]>.18 && size[1-k]>=.26*extent[1-k])){
      id=0;first=last=-1.;wide=false;return false;
    }
    if((id && id!=o.id) || (last>=0. && (last<brake || o.stamp-last>.15))) scanned=0;
    wide=size[1-k]>.34 && size[1-k]>=.78*extent[1-k];
    const V2 now(o.strip.low[k],o.strip.high[k]);
    const double front=face.sign>0.?now.y()-ends.y():ends.x()-now.x();
    // A simultaneous small advance of both normal ends is enough to
    // postpone handoff. It is deliberately insufficient to classify a
    // car as moving or to authorize any displacement of our own.
    const bool closing=front>.006 && face.sign*(now-ends).sum()>.013 &&
                       face.sign*o.last_step[k]>.004;
    if(id!=o.id || last<brake || o.stamp-last>.15 || closing ||
       std::abs(front)>.020 || std::abs((now-ends).sum())>.038 ||
       (now-ends).cwiseAbs().maxCoeff()>.025 || std::abs(o.last_step[k])>.020){
      id=o.id;first=o.stamp;ends=now;
    }
    last=o.stamp;
    return wide && last-first>=.25;
  }
};

// Seeing an exit and proving a neighbour stationary are different
// observations. A lateral recheck restarts the entire stop proof.
// Keep only the encoder stroke when the chassis, the near plane and
// one corner are continuously measured at the same place.
struct ExitObservation {
  int id=0,stage=0,axis=-1,sign=0;
  double began=-1.,last=-1.,front=0.,yaw=0.;
  V2 at=V2::Zero(),side=V2::Zero();
  bool low=false,high=false;
  void observe(const ParkedApproach& face,const Track& o,const Motion& m,const Joints& j,
               double t,const ParkingHandoff* pause=nullptr){
    const int k=face.axis;
    const double angle=wrap(j.yaw);
    if(k<0 || k>1 || std::abs(face.sign)!=1 || o.id<=0 || o.id!=face.id ||
       !o.shapeKnown() || o.unseen || o.split_axis>=0 || o.hits<8 ||
       o.strip.observations<650 || !o.strip.low.allFinite() || !o.strip.high.allFinite() ||
       !std::isfinite(angle+j.dyaw+t+j.t+o.stamp) || t-o.stamp>.16 || t<o.stamp ||
       t-j.t>.060 || j.t-t>.015 || angle<1.87 || angle>3.06 || std::abs(j.dyaw)>1.90 ||
       !(std::abs(o.last_step[k])<.020 && std::abs(o.brake_hint[k])<=.08 &&
         m.velocity.head<2>().norm()<.028 && std::abs(m.omega.z())<.065 &&
         ParkedApproach::aligned(m.base.heading(),m.omega.z()))){
      *this={};return;
    }
    const double plane=face.sign>0?o.strip.high[k]:o.strip.low[k];
    const V2 span(o.strip.low[1-k],o.strip.high[1-k]);
    if(!stage){
      if(!pause || pause->id!=o.id || pause->scanned<2 || pause->last<0. ||
         o.stamp<pause->last || o.stamp-pause->last>.15 ||
         std::abs(plane-(face.sign>0?pause->ends.y():pause->ends.x()))>.012) return;
      id=o.id;axis=k;sign=face.sign;stage=pause->scanned;
      began=t;at=m.base.xy();yaw=m.base.heading();front=plane;
      side=span;low=high=true;
    } else {
      low&=std::abs(span.x()-side.x())<=.012;
      high&=std::abs(span.y()-side.y())<=.012;
      if(o.id!=id || k!=axis || face.sign!=sign || t<began || t-began>1.10 ||
         o.stamp<last || o.stamp-last>.15 || (!low && !high) ||
         std::abs(plane-front)>.012 || (m.base.xy()-at).norm()>.008 ||
         std::abs(wrap(m.base.heading()-yaw))>.012){
        *this={};return;
      }
    }
    last=o.stamp;
    if(stage==2 && j.dyaw>.38 && angle<2.50) stage=3;
  }
};

// A short scan across both the parked face and the way out. The
// upright controller accepts only rotate / return-to-home requests.
// The measured velocity predicts the next turning point. Use separate
// switching angles to allow for service latency and the drive response.
struct ParkingScan {
  enum class Stroke { exit, first_face, return_face };
  double began=-1.;
  bool forward=false;
  double interrupted=-1.;
  ExitObservation exit{};
  bool active() const {return began>=0.;}
  void update(const Gimbal& g,double now,Stroke stroke=Stroke::exit){
    if(!active()) return;
    const double angle=wrap(g.joints.yaw),rate=g.joints.dyaw;
    if(!std::isfinite(now+g.joints.t+began) || now<began || now-began>4.0 ||
       now-g.joints.t>.060 || g.joints.t-now>.015 ||
       !std::isfinite(angle+rate) || angle<1.87 || angle>3.06 || std::abs(rate)>1.90){
      *this={};return;
    }
    // A single roll-rate impulse at yaw reversal can cancel the entire
    // observation arc. Retain only its original deadline for two ticks.
    // No spin request or motion can use the interrupted reading.
    if(interrupted>=0. && (now<interrupted || now-interrupted>.045)){
      *this={};return;
    }
    if(!g.raisedForView()){
      exit={};
      if(g.connected && g.want_upright && std::abs(g.joints.roll-kPi/2)<.003 &&
         std::abs(g.joints.droll)<.10){
        if(interrupted<0.) interrupted=now;
        forward=false;
      } else *this={};
      return;
    }
    interrupted=-1.;
    // The encoder can still report a fast return when a new sweep is
    // requested. During service response and deceleration the low sector
    // continues towards the lateral exit. Anticipate the reversal to
    // avoid cropping the face. The prediction affects aiming only. The
    // handoff still requires the measured stroke and actual lidar edges.
    const double turning_angle=angle+.11*rate+rate*std::abs(rate)/6.4;
    if(!g.spinning && rate<-.46 &&
       (angle<=2.61 || (angle<2.76 && turning_angle<=2.38))) forward=true;
    // On the last return to the face, leave enough angular travel for
    // the homing joint to keep seeing the neighbour through the stop.
    // Account for the switch latency and the measured stopping arc.
    // Only the observation target changes. Clearance and handoff still
    // require actual measurements, including after the next goal.
    if(g.spinning && rate>.46 && angle>=2.38){
      // When the chassis finishes braking, a short stroke can expose
      // only a corner. Finish looking at the first face before the
      // exit stroke. Only measured edges can advance the scan stage.
      if(stroke==Stroke::first_face && angle<2.50 && turning_angle<2.67) return;
      if(stroke==Stroke::return_face && angle<2.54 && turning_angle<2.90) return;
      forward=false;
    }
  }
};

// A rejected park can leave the chassis inside the lateral projection
// of the neighbour. Keep a fresh view of the stationary side and move
// towards the nearest edge of that projection. No goal adjustment.
struct ParkingRefuge {
  V2 look,step;
  static std::optional<ParkingRefuge> pick(const V2& p,const V2& goal,const Track& car,double t){
    if(car.id<=0 || car.hits<8 || !car.shapeKnown() || car.unseen || car.split_axis>=0 ||
       car.measured.observations<4 || car.brake_hint.norm()>.18 || car.departing ||
       t<car.stamp || t-car.stamp>.18 || car.radius<.32 || car.radius>.60 ||
       !car.returnSweep(t).isZero() || car.separation(p,t)<kRadius+.055) return {};
    const V2 rel=p-car.p,finish=goal-car.p;
    const int k=std::abs(finish.x())>std::abs(finish.y())?0:1;
    const V2 axis=std::copysign(1.,finish[k])*V2::Unit(k);
    const V2 side=std::copysign(1.,rel[1-k])*V2::Unit(1-k);
    const double across=side.dot(rel),front=axis.dot(rel);
    const double room=kRadius+car.radius+.14-across;
    if(across<.17 || room<.035 || front<.54 || front>1.25 || rel.norm()>1.47 ||
       axis.dot(finish)<.56 || axis.dot(finish)>.88 || std::abs(finish[1-k])>.45 ||
       side.dot(finish)<-.16) return {};
    return ParkingRefuge{p-axis+.50*side,std::min(.65,3.7*room)*side};
  }
};

// A departing vehicle can leave only a sliver in the low sector as we
// rotate. Reserve its last closing motion for the short withdrawal only.
// Never feed this prediction back to the lidar tracker or the mapper.
class ParkingDeparture {
 public:
  std::optional<Track> observe(const std::optional<ParkedApproach>& parked,
      const V2& p,const std::vector<Track>& tracks,double t,bool paired_edges=false);
  // An older observation can still forbid a turn back into the lane.
  // It cannot initiate motion or stand in for a new scan.
  V2 withdrawalSide(const V2& p,double t) const;
  bool retainWarning(const Gimbal& g,const V2& p,double t) const;
  struct Exit {
    V2 outward,side;
    bool closing,handoff=false;
    bool diagonal() const {return closing || handoff;}
    bool accepts(const V2& u) const {
      return u.dot(side)>=.52*u.norm() && u.dot(outward)>=(diagonal()?.48:0.)*u.norm();
    }
  };
  // Arm only after an accepted successor action and uninterrupted
  // measurements of the parked vehicle through the idle interval.
  void resume(double t){resumed_=t;}
  bool resumed(double t) const {return resumed_>=0. && t>=resumed_ && t-resumed_<=.48;}
  double faceAdvance(double t) const {return strip_.faceAdvance(t);}
  std::optional<Exit> exit(const V2& p,const V2& goal,
                            const std::vector<Track>& tracks,double t,
                            const V2& previous=V2::Zero()) const;
  std::optional<double> watchRate(const Motion& m,double t,bool clearing=false) const;
  V2 waitingStep(const V2& p,const std::vector<Track>& tracks,double t) const;
 private:
  int id_=0;
  V2 axis_=V2::Zero(),anchor_=V2::Zero();
  double wall_=0.,last_=-1.,rise_=0.,delta_=0.,dt_=0.;
  Track::Edges edges_{};
  ParkingStrip strip_;
  double closingSpeed(const Track& car) const;
  std::optional<Track> motion_;
  // A clipped contour can corroborate a side to avoid without giving
  // a reliable speed to extrapolate.
  double caution_stamp_=-1.,caution_radius_=0.,approach_stamp_=-1.,resumed_=-1.;
};

// Retain only sensor evidence across a successful close stop. This
// object cannot issue a command. A new action still needs a fresh
// measurement, a valid swept retreat and the normal brake checks.
struct ParkingObservation {
  ParkedApproach face;
  ParkingDeparture history;
  V2 base;
  double began,stamp;
  bool observe(const V2& p,const std::vector<Track>& tracks,double t);
};

// A short side-to-side crossing close to a level destination. Use a
// temporary stand-off point, with the car and onward path in view.
// Neither this point nor its viewing direction changes the goal.
struct CrossingWatch {
  V2 stop,look;
  bool parallel=false,prepare=false;
  static double budget(const World& w,const Plan& route,const V2& start,const V2& goal);
  static std::optional<CrossingWatch> pick(const V2& from,const V2& goal,
                                          const std::vector<Track>& tracks,double t);
  std::optional<double> rate(const Motion& m) const;
};

struct TrafficView {
  static std::optional<double> outwardBrake(const Motion& m,const V2& step,
                                            const std::vector<Track>& tracks,double t);
  static std::optional<double> brakingAtGoal(const Motion& m,const V2& goal,
                                             const Track& car,double now,double spin);
  static bool holdYieldView(const Motion& m,const V2& step,const std::vector<Track>& tracks,
                            double t);
  static bool dampingClear(const Motion& m,const V2& command,
                           const std::vector<Track>& tracks,double now);
  static bool reversal(const Motion& m,const Track& o,const V2& command,double now,double delay);
  static bool closingBlind(const Motion& m,const Track& o,const V2& command,double now,double delay);
  static std::optional<double> rate(const Motion& m,const V2& travel,
                                    const std::vector<Track>& tracks,double now);
  static std::optional<double> retreat(const Motion& m,const V2& step,
                                       const std::vector<Track>& tracks,double now,
                                       bool turn_clear,double sweep);
};

// Keep the measured edge of a parked neighbour in the low lidar sector
// until the final turn. Its larger, unobserved disk may otherwise block
// the goal halfway through the stop. This changes only the viewing angle.
struct ParkingView {
  // A rejected docking chord leaves an aligned body beside the same
  // neighbour. Do not turn a square corner into that face or rotate the
  // low sector off it in the short interval before the next replan.
  // This can only inhibit yaw, never grant translation or arrival.
  static bool holdAlignment(const ParkedApproach& face,const Track& car,
                            const Motion& m,double began,double now){
    if(face.id<=0 || car.id!=face.id || car.unseen || car.split_axis>=0 ||
       car.hits<8 || car.strip.observations<80 || face.axis<0 || face.axis>1 ||
       (face.sign!=1 && face.sign!=-1) || !(now>=began && now-began<.26) ||
       !(now>=car.stamp && now-car.stamp<.18) ||
       !ParkedApproach::aligned(m.base.heading(),m.omega.z()) ||
       !(m.velocity.head<2>().squaredNorm()<.45*.45)) return false;
    const V2 r=m.base.xy()-car.p;
    const double outward=face.sign*r[face.axis];
    return outward>.46 && outward<1.02 && std::abs(r[1-face.axis])<.52;
  }

  // A brief loss of free start cells should not launch a fresh sweep
  // in the middle of a stop. Brake toward the requested yaw only if
  // that yaw still observes the same stationary body. As soon as the
  // chassis slows, the normal waiting and search rules take over.
  static std::optional<double> interruptedStop(const Motion& m,const Goal& goal,
                                              const std::vector<Track>& tracks,double t){
    const V2 p=m.base.xy(),step=goal.p-p,v=m.velocity.head<2>();
    if(tracks.size()!=1 || step.norm()>.58 || v.norm()<.18 || v.norm()>1.72 ||
       v.dot(step)<.5*v.norm()*step.norm()) return {};
    const auto& o=tracks.front();
    if(o.id<=0 || o.unseen || o.hits<8 || !o.parked() || o.departing ||
       !o.v.isZero() || t<o.stamp || t-o.stamp>.18 || o.radius<.28 ||
       !o.brake_hint.isZero() || !o.returnSweep(t).isZero()) return {};
    const V2 low=(m.sensor.q*V3::UnitZ()).head<2>(),to=o.p-p;
    const double error=wrap(goal.yaw-m.base.heading());
    if(low.norm()<.32 || std::abs(error)>.67 || to.norm()<.62 || to.norm()>1.42 ||
       low.dot(to)<.65*low.norm()*to.norm()) return {};
    const V2 end=o.p-goal.p;
    const V2 forward=Eigen::Rotation2Dd(error)*low;
    if(end.norm()<.62 || forward.dot(end)<.84*forward.norm()*end.norm()) return {};
    const double omega=m.omega.z();
    return std::clamp(ArrivalTurn::rate(error,omega,6.8*error-.42*omega),-2.60,2.60);
  }

  // If the free side is visible on the rising part of the sweep,
  // returning home before the half-turn lets us look across it again
  // while translating. The measured joint and fresh face still gate
  // every command. A mirrored approach needs the other half of the arc.
  static bool returnAcrossSide(const ParkedApproach& face,const Track& car,const Motion& m,
                               double goal_yaw,double joint,double rate,double now);
  // Retaining a parked footprint protects its last position, but cannot
  // establish that its owner has not driven off since that observation.
  struct Watch {
    double rate=0.,speed=0.;
    bool aligning=false,parallel=false;
  };
  static std::optional<Watch> approach(const Motion& m,const ParkedApproach& face,
                                       const std::vector<Track>& tracks,double t,
                                       std::optional<double> arrival={},
                                       const Joints* returning=nullptr);
  // When the final heading hides the other car, turn through its bearing
  // first. Otherwise the shorter arc may lose the last exposure before
  // even beginning the turn. No change to the requested arrival yaw.
  static std::optional<double> pivotLook(double current,double goal,double bearing) {
    const double turn=wrap(goal-bearing);
    const double progress=wrap(current-bearing);
    if(std::abs(turn)<1.85 || std::abs(turn)>3.06 ||
       progress*std::copysign(1.,turn)>.18) return {};
    return wrap(bearing+std::copysign(.48,turn));
  }
  // The independent yaw drive sweeps in the positive direction. Wait
  // for the encoder, not a timer. Aim slightly ahead of the moving
  // joint while counter-rotating, then let it scan across the face
  // during the last fixed-heading translation.
  static bool releaseTurn(double goal,double facing,double joint_rate) {
    const double ahead=wrap(facing-goal);
    return joint_rate>.80 && joint_rate<2.10 && ahead>.60 && ahead<1.45;
  }
  static double counterTurn(double facing,double joint_rate) {
    return wrap(facing-.58-.18*std::clamp(joint_rate,0.,1.8));
  }
  static bool coastToStop(const V2& remaining,const V2& velocity) {
    // Stop before a small correction would invade the reserved braking
    // margin. The current pose and the entire coast must already fit the
    // existing 32 mm arrival band. This can only arm a zero command.
    if(remaining.norm()>=.030 || velocity.norm()>=.080) return false;
    const double predicted=(remaining-.105*velocity).norm();
    return predicted<.024 || (velocity.norm()<.020 && predicted<.028);
  }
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

// A single edge at first sight can be a post in front of the jamb.
// Repeated control ticks are not independent evidence. Aperture::compare
// counts consecutive scans of the same face consistent with the inertial
// displacement, before the absolute map correction.
inline bool initialWall(const Aperture& view){
  if(!std::isfinite(view.offset+view.relative+view.rate) || !view.sides) return false;
  if(view.sides==2 || std::abs(view.offset)<=.040) return true;
  return view.t==view.relative_t && view.intervals>=2;
}

// During lateral braking a cached face may have been seen nearly a
// metre ago. An endpoint-velocity extrapolation through an impact or
// rapid deceleration cannot initialise the alignment reference. Check
// the *displacement* against propagation, independently of the absolute
// map-to-jamb offset. A fresh observation can try again on the next tick.
inline bool approachWall(const Aperture& view,double now,double projected,double speed){
  const double age=now-view.relative_t;
  if(!initialWall(view) || !std::isfinite(age+speed+projected) || age<-.002 || age>.175)
    return false;
  const double distance=age*.5*(view.rate+speed);
  const double shift=projected-(view.relative+view.offset);
  return std::abs(shift-distance)<.031 && std::abs(distance)<.39;
}

// A long stop can unload the lateral drive and move the chassis farther
// than the normal inter-scan innovation limit. A cached face must never
// replace the previous centreline. A lone face needs the independently
// measured span and two new intervals checked against inertial motion.
inline bool recoveryWall(const Aperture& view,double now,double speed,double rate){
  if(!std::isfinite(now+speed+rate+view.spacing) || !initialWall(view) ||
     view.t!=view.relative_t || !view.recent(now) || now-view.t>.18 ||
     std::abs(view.relative)>.13 || std::abs(view.rate)>.12 ||
     speed<0. || speed>.15 || std::abs(rate)>.25) return false;
  if(view.sides==2) return view.jambs();
  return view.sides==1 && view.spacing>.63 && view.spacing<1.05 &&
      std::max(view.left,view.right)>=26 && view.intervals>=2;
}

// On a climb, one axle can be on flat ground and the other on the ramp.
// A nearly constant yaw error can then load the steering servo. As the
// measured pitch approaches the steep grade the rear axle is about to
// unload that effort. Bleed off only the proportional part that would
// keep winding it up. Never attenuate braking against a yaw impulse.
inline double gradeYaw(double request,double error,double rate,double tilt,double rising,
                       double climb_sine=0.){
  // The same absolute pitch can be mid-climb on a steep ramp and
  // the very end of axle transfer on a shallow ramp. Only a measured
  // rise allows an earlier release. An opposing rate is never added.
  const double onset=climb_sine>.13 && climb_sine<.232?
      std::clamp(climb_sine-.032,.153,.210):.210;
  if(!std::isfinite(request+error+rate+tilt+rising) || request*error<=0. ||
     std::abs(rate)>=.24 || tilt<=onset || rising<=.16) return request;
  const double fraction=std::clamp((tilt-onset)/.020,0.,1.)*
      std::clamp((rising-.16)/.14,0.,1.)*
      std::clamp((.052-std::abs(error-.060*rate))/.015,0.,1.);
  const double residual=std::max(0.,std::abs(request)-.75*24.*std::abs(error)*fraction);
  return std::copysign(residual,request);
}

class Navigator {
 public:
  Navigator(const World& world,PlannerConfig cfg,bool check_wall=false):
      w_(world),cfg_(cfg),planner_(world,cfg),check_wall_(check_wall){}
  bool fixedFold() const {return cfg_.fixed_fold;}
  bool checksWall() const {return check_wall_;}
  bool fieldGrade() const {return cfg_.field_grade;}
  void fixedMap(bool fixed){fixed_map_=fixed;island_={};}
  unsigned pendingWalls() const {return pending_walls_;}
  double driveDelay() const {return cfg_.drive_delay;}
  bool accept(Goal goal,double now);
  bool advance(Goal goal,double now);
  void cancel();
  void hold();
  void holdForScan(double now,double stamp);
  unsigned restoredTrails() const {return restored_trails_;}
  void observeIdle(const Motion& m,const Perception& scene,const Gimbal& g,double t);
  // A manual restart can rotate the upright head only when the last
  // sensor fix permits the full swept disk, outside every narrow lane.
  bool openForScan(const Motion& m,const Perception& scene,double t) const {
    const V2 p=m.base.xy();
    if(busy() || committed() || t<m.t-.02 || t-m.t>.06 || t-scene.stamp>.25 ||
       t<scene.stamp-.02 || m.velocity.norm()>=.09 || std::abs(m.omega.z())>=.09 ||
       (m.base.q*V3::UnitZ()).z()<std::cos(.05) || !planner_.spinClear(p)) return false;
    for(const auto& gate:w_.gates) if(gate.confined(p,kRadius+.09)) return false;
    for(const auto& o:scene.obstacles(t))
      for(double dt:{0.,.16,.32,.65,1.})
        if(o.separation(p,t+dt)<kRadius+.12) return false;
    return true;
  }
  void observeLift(const Gimbal& g,double receipt){
    if(phase_==Phase::raise) lift_.observe(g,entered_,receipt);
  }
  double liftConfirmation() const {return lift_.confirmed;}
  void reset();
  bool canReviseMap() const;
  void refreshMap(double now);
  bool wantSweep() const;
  bool resumeParkingScan() const {
    return cfg_.field_grade && scan_arc_.active() && scan_arc_.forward &&
        !transit_ && goal_ && plan_.parked && (phase_==Phase::dock || phase_==Phase::settle);
  }
  const SpinMonitor& spin() const {return spin_;}
  bool usingAxis() const {return axis_;}
  bool spinRestricted() const {return limited_spin_;}
  double clearance() const {return slack_;}
  double foldBias() const {return fold_bias_;}
  Command update(const Motion& m,const Perception& scene,const Gimbal& gimbal,double now,
                 const std::vector<Track>& peers={});
  Phase phase() const {return phase_;}
  const Planner& plannerView() const {return planner_;}
  const Plan& plan() const {return plan_;}
  int gate() const {return transit_?transit_->gate:-1;}
  bool committed() const {
    return phase_==Phase::fold || phase_==Phase::cross ||
           phase_==Phase::raise || phase_==Phase::narrow;
  }
  std::optional<double> viewAge() const {return view_age_;}
  const ParkingHandoff* parkingScan() const {
    return cfg_.field_grade && scan_arc_.active()?&handoff_:nullptr;
  }
  int exitStage() const {return scan_arc_.exit.stage;}
  double faceAdvance() const {return departure_.faceAdvance(last_t_);}
  const char* withdrawalVeto() const {return withdrawal_veto_;}
  const char* parkingEvidence() const {
    if(stopped_observation_) return "observing";
    if(departure_.resumed(last_t_)) return "resumed";
    return nullptr;
  }
  const char* crossingBlock() const {
    return last_t_>=crossing_block_at_ && last_t_-crossing_block_at_<.14?
        last_crossing_block_:nullptr;
  }
  double lateral() const {return lateral_;}
  double targetYaw() const {return heading_;}
  int besideTrack() const {return plan_.parked && goal_?plan_.parked->id:0;}
  double shift() const {return offset_;}
  double remaining() const {return left_;}
  double goalOffset() const {return goal_?(goal_->p-requested_).norm():0.;}
  bool parking() const {return phase_==Phase::park;}
  bool busy() const {return goal_.has_value() && !parking();}
  const std::string& detail() const {return detail_;}
  const std::string& interlock() const {return interlock_;}
  const RouteDecision& decision() const {return decision_;}
  const RouteMemory& routeMemory() const {return route_memory_;}
  int replans=0,brakes=0;
  double plan_ms=0;
 private:
  void set(Phase p,double now);
  void releaseAtGrade(const Motion& m,const Perception& scene,double t,Command& cmd);
  bool raisedStep(const V2& direction) const;
  std::optional<V2> stepAssist(const Motion& m,const V2& normal,double t,bool clear);
  Command fixedDrive(const Motion&,const Perception&,const Gimbal&,double,double,
                     const std::vector<Track>&);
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
  const char* withdrawal_veto_=nullptr;
  double spin_rate_=cfg_.spin_rate,spin_command_=0,slack_=0,turn_bias_=0;
  Phase phase_=Phase::idle;
  std::optional<Goal> goal_;
  V2 requested_=V2::Zero();
  std::optional<Passage> transit_;
  LiftReceipt lift_;
  bool lost_during_raise_=false;
  Plan plan_;
  RouteHold route_hold_;
  std::optional<CrossingWatch> watch_;
  CrossingQueue crossing_queue_;
  ReversalHistory reversal_;
  bool keep_bearing_=false;
  StoppedEdge stopped_edge_;
  RecentLane recent_lane_;
  std::optional<RecentLane::BrakeTrail> delayed_trail_;
  unsigned restored_trails_=0;
  const char* last_crossing_block_=nullptr;
  double crossing_block_at_=-1.;
  double watch_start_=-1.,watch_budget_=0.;
  ParkingDeparture departure_;
  std::optional<ParkingObservation> stopped_observation_;
  V2 last_=V2::Zero();
  V2 hold_point_=V2::Zero();
  V2 turn_point_=V2::Zero();
  enum class Dock { approach, observe, rotate, finish, leave };
  Dock dock_=Dock::approach;
  bool dock_sweep_=false;
  ParkingScan scan_arc_;
  double clearing_since_=-1.;
  int clearing_id_=0;
  ParkingRecheck recheck_;
  ParkingHandoff handoff_;
  ApproachFace approach_face_;
  std::optional<V2> bend_;
  double last_look_=-10.,look_recheck_=-1.,sweep_brake_until_=-1.;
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
  bool fixed_map_=false;
  struct DisconnectedGoal {
    V2 start=V2::Zero();
    double first=-1.,last=-1.;
    int scans=0;
  } island_;
  double parked_=-1,offset_=0,lateral_=0,heading_=0,left_=0,view_wait_=-1;
  double last_wall_=-1, blocked_since_=-1, correction_start_=-1, static_effort_s_=0.;
  bool check_wall_=false;
  double wall_resume_=-1.;
  bool resuming_cross_=false;
  double pending_wall_=-1.;
  unsigned pending_walls_=0;
  void centre(const Motion& m,const Aperture& view,const Gate& gate,double dt);
  RouteMemory route_memory_;
  RouteDecision decision_;
  GateExitMemory recent_exit_;
  int avoid_=-1;
};
}  // namespace sentry
