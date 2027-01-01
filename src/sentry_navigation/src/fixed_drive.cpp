#include "sentry/navigator.hpp"

namespace sentry {
// Position-only holonomic tracking. No command from this controller can
// request a joint transition or a yaw correction, even during recovery.
Command Navigator::fixedDrive(const Motion& m,const Perception& scene,const Gimbal& g,
                              double t,double dt,const std::vector<Track>& tracks){
  Command cmd;
  const V2 p=m.base.xy(),v=m.velocity.head<2>();
  const double yaw=m.base.heading();
  auto brake=[&](const std::string& why){
    detail_=why;
    last_.setZero();
    still_=-1.;
    return Command{};
  };
  if(!g.locked() || t-g.joints.t>=.06 || t-g.joints.t<-.03)
    return brake("WAIT_FOLDED_LOCK");
  // Zero angular command is not a physical yaw lock. After a push,
  // do not keep following a path approved for the previous orientation.
  if(std::abs(wrap(yaw-goal_->yaw))>.25) return stop("FIXED_YAW_DRIFT");
  detail_.clear();
  if(phase_==Phase::wait && t-planned_<.25) return brake(plan_.error);
  if(phase_==Phase::plan || phase_==Phase::wait ||
     (phase_==Phase::drive && t-planned_>.28 && (plan_.yielding || !tracks.empty()))){
    const auto start=Clock::now();
    const int excluded=recent_exit_.exclusion(p,t,avoid_);
    auto next=planner_.plan(p,goal_->p,tracks,t,excluded,yaw,yaw,t-began_);
    const Plan* prior=phase_==Phase::drive && plan_.valid()?&plan_:nullptr;
    decision_={};
    planner_.stabilize(next,prior,cursor_,route_memory_,decision_,p,goal_->p,
                       tracks,t,avoid_,excluded,yaw,yaw,t-began_);
    plan_=std::move(next);
    cursor_=0;
    planned_=t;
    ++replans;
    plan_ms=elapsed(start)*1000.;
    transit_=plan_.crossing;
    if(!plan_.valid()){
      set(Phase::wait,t);
      return brake(plan_.error);
    }
    if(plan_.departure || plan_.approach || (transit_ && transit_->upright()))
      return stop("NEEDS_ORIENTATION");
    if(phase_!=Phase::drive) set(Phase::drive,t);
  }

  V2 desired=V2::Zero();
  if(phase_==Phase::drive){
    desired=follow(m);
    if(plan_.yielding) left_+=(goal_->p-plan_.points.back().p).norm();
    if(!transit_ && !plan_.yielding && (goal_->p-p).norm()<.035 && v.norm()<.055){
      if(still_<0.) still_=t;
      last_.setZero();
      if(t-still_>.16){cancel();cmd.success=true;cmd.rest=true;}
      return cmd;
    }
    still_=-1.;
    if(transit_ && !plan_.yielding && (transit_->entry-p).norm()<.03 && v.norm()<.10){
      const auto& gate=w_.gates[transit_->gate];
      if(axialSupport(yaw-transit_->heading())+.015>=gate.width*.5)
        return stop("FIXED_HEADING_TOO_WIDE");
      set(Phase::cross,t);
      step_={};
    }
  }
  if(phase_==Phase::cross){
    const auto& link=*transit_;
    const auto& gate=w_.gates[link.gate];
    const V2 dir=link.dir(),side=normal(dir);
    left_=(link.exit-p).dot(dir);
    lateral_=(p-link.entry).dot(side);
    const double room=.5*gate.width-axialSupport(yaw-link.heading());
    if(room<.012 || std::abs(lateral_+.12*v.dot(side))>room-.004)
      return brake("FOLDED_MARGIN");
    if((p-link.exit).norm()<.04 && v.norm()<.13 && !gate.confined(p,kRadius)){
      recent_exit_.remember(link,t);
      route_memory_.crossed(link,t);
      transit_.reset();
      set(Phase::plan,t);
      return brake("FOLDED_EXIT");
    }
    double speed=std::min(cfg_.gate_speed,link.command(left_,v.dot(dir),cfg_.gate_profile));
    // A wheel can stop on the ramp seam after the rear clears the roof.
    // Back up on the traversed centreline only, then retry at the profile
    // speed. Never cross back under the beam or reverse towards traffic.
    const double rear=(p-gate.center).dot(dir)-.5*gate.length-kRadius;
    if(rear>-.15 && !step_.used) speed=std::min(speed,.67);
    if(step_.used && left_>.65 && tracks.empty()) speed=std::min(1.28,cfg_.gate_speed);
    if(v.norm()<.055 && last_.dot(dir)>.4 && left_>.35 && rear>.34 && tracks.empty()){
      if(stalled_<0.) stalled_=t;
      if(t-stalled_>.45){
        if(step_.used) return stop("EXIT_STEP_BLOCKED");
        step_.used=true;
        step_.start=p;
        step_.until=t+1.35;
      }
    } else stalled_=-1.;
    if(step_.until>t && rear>.115 && (step_.start-p).dot(dir)<.19){
      if(!tracks.empty()) return brake("EXIT_STEP_TRAFFIC");
      speed=-.36;
      detail_="EXIT_STEP_BACK";
    } else step_.until=-1.;
    desired=dir*speed-side*std::clamp(7.*lateral_+.62*v.dot(side),-.23,.23);
  } else {
    const bool blind=scene.departureAge(desired,t)>.35;
    if(blind) detail_="LIMIT_VIEW";
    double cap=blind?.65:1.85;
    // Slow before the axle reaches a grade. With no yaw actuator a
    // one-sided impact can leave a heading error for the entire next leg.
    for(double d:{0.,.23,.46,.69}){
      const int i=w_.cell(p+d*desired.normalized());
      if(i>=0 && w_.terrain[i].slope>.08) cap=std::min(cap,.94);
    }
    desired=bounded(desired,cap);
    desired=last_+bounded(desired-last_,5.5*dt);
    if(!planner_.fixedHeading(p,p+.13*v+.08*desired,yaw)){
      set(Phase::plan,t);
      return brake("FIXED_FOOTPRINT");
    }
  }
  for(double scale:{1.,.6,.3}){
    const V2 trial=desired*scale;
    if(!risk(m,trial,tracks,t)){
      last_=cmd.world=trial;
      return cmd;
    }
  }
  ++brakes;
  return brake("FOLDED_TRAFFIC");
}
}
