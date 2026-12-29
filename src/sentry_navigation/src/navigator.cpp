#include "sentry/navigator.hpp"

namespace sentry {
const char* name(Phase p){
  constexpr const char* names[]={"IDLE","PLAN","DRIVE","ALIGN","FOLD","CROSS","RAISE","SETTLE","WAIT","TURN","LOOK","PARK",
                                 "ORIENT","NARROW","DOCK"};
  return names[static_cast<int>(p)];
}

void Navigator::set(Phase p,double t) {
  sweep_brake_until_=-1.;
  route_hold_.clear();
  grade_turn_.reset();
  if(p!=Phase::cross && p!=Phase::raise){exit_pivot_.reset();exit_shift_=-1.;}
  if(p!=Phase::park){slope_stop_=level_stop_=false;slope_bias_=brake_relief_=0.;}
  if(p!=Phase::drive || phase_!=Phase::drive) limited_spin_=false;
  phase_=p; parked_=view_wait_=-1; entered_=t; still_=-1; stalled_=-1; retry_=-1;
  centre_until_=-1.;centre_load_=0.;
  side_brake_={};
  stop_load_={};
  step_.release();
  release_until_=aligned_rest_until_=-1.;
  brake_tilt_.setZero();
  correcting_=false;correction_start_=-1;turn_bias_=0;
  detail_.clear();interlock_.clear();
}
bool Navigator::accept(Goal goal,double now){
  const auto terminal=planner_.terminal(goal.p,goal.yaw);
  if(!terminal) return false;
  step_={};
  requested_=goal.p;
  goal.p=*terminal;
  goal_=goal; began_=now; avoid_=-1; left_=0.; last_.setZero();
  // A new destination cannot release the current heading or low roof.
  if(transit_ && committed()) set(phase_,now);
  else {transit_.reset(); set(Phase::plan,now);}
  return true;
}
// Switch a through-point on open ground. Replan on the very next control
// tick, preserving the previous velocity for the normal slew and brake checks.
bool Navigator::advance(Goal goal,double now){
  if(!goal_ || phase_!=Phase::drive || transit_ || plan_.approach ||
     plan_.yielding || route_hold_.active() || left_>2.6) return false;
  const V2 previous=last_;
  if(!accept(goal,now)) return false;
  last_=previous;
  return true;
}
void Navigator::cancel(){
  sweep_brake_until_=-1.;
  route_hold_.clear();
  grade_turn_.reset();
  step_={};
  goal_.reset();
  slope_stop_=level_stop_=false;slope_bias_=0.;
  limited_spin_=false;last_restriction_=-1.;
  spin_command_=0;spin_.resetWindow();
  if(!committed()){
    phase_=Phase::idle; transit_.reset();
  }
  last_.setZero();
}
void Navigator::hold(){
  sweep_brake_until_=-1.;
  view_age_.reset();
  route_hold_.clear();
  grade_turn_.reset();
  stop_load_={};
  step_.release();
  if(parking()) cancel();
  aligned_rest_until_=-1.;
  parked_=-1.;
  slope_stop_=level_stop_=false;slope_bias_=0.;
  spin_command_=0;spin_.resetWindow();
  last_.setZero(); still_=-1;turn_bias_=0;
  if(phase_==Phase::drive || phase_==Phase::align || phase_==Phase::turn ||
     phase_==Phase::look || phase_==Phase::orient || phase_==Phase::dock)
    phase_=Phase::plan;
}
void Navigator::reset(){
  cancel();
  phase_=Phase::idle;transit_.reset();spin_=SpinMonitor{};
  detail_.clear();axis_=near_walls_=false;last_t_=-1;last_look_=-10.;
}
bool Navigator::canReviseMap() const{
  if(phase_==Phase::idle || phase_==Phase::wait || phase_==Phase::plan) return true;
  return phase_==Phase::drive && left_>1.2 && !near_walls_;
}
void Navigator::refreshMap(double now){
  planner_.refresh();
  if(goal_) set(Phase::plan,now);
}
bool Navigator::wantSweep() const{
  if(!cfg_.sweep || near_walls_ || route_hold_.active()) return false;
  // The encoder can retain a yaw offset for several seconds after a
  // complete independent sweep. Only request one to resolve a real blind
  // sector. A brief loss of yaw response while stopping is not such a need.
  if(phase_!=Phase::drive && phase_!=Phase::wait) return false;
  // Allow two fresh lidar exposures to find a visible landing. A service
  // request issued one tick before LOOK can arrive after that manoeuvre
  // has been selected and force a full independent revolution.
  if(phase_==Phase::drive && view_wait_>=0 && last_t_-view_wait_<.20) return false;
  if(limited_spin_ && (phase_==Phase::wait || (phase_==Phase::drive && view_wait_>=0)))
    return true;
  // The spin monitor remembers successful rotations earlier in the run.
  // It cannot see an occluded short exit for us. If the chassis lacks room
  // to spin, allow a stationary sensor sweep after the raise handshake.
  if(phase_==Phase::drive && !transit_ && view_wait_>=0 && spin_command_==0)
    return true;
  if(phase_==Phase::wait) return spin_.failedSince(entered_);
  return view_wait_>=0 && spin_.failedSince(view_wait_);
}
Command Navigator::stop(std::string why){
  cancel(); detail_=std::move(why);
  Command cmd;cmd.abort=true;return cmd;
}
V2 Navigator::regulate(const Motion& m,const V2& to,double limit,double gain) const {
  const V2 e=to-m.base.xy();
  V2 command=gain*e-.47*m.velocity.head<2>();
  return bounded(command,limit);
}
std::optional<V2> Navigator::viewpoint(const Motion& m,const Perception& scene,
                                       const V2& desired,double t) const {
  // A chassis leaving a side rail cannot always rotate in place. A small
  // holonomic shift into the *currently observed* side of the landing
  // may provide a full swept disk. It must stay outside all confined lanes.
  const V2 start=m.base.xy();
  const V2 goal=desired.normalized();
  const V3 low=m.sensor.q*V3::UnitZ();
  std::optional<V2> result;
  double best=std::numeric_limits<double>::infinity();
  for(int i=-6;i<=6;++i){
    const double a=std::atan2(low.y(),low.x())+i*kPi/18.;
    const V2 u(std::cos(a),std::sin(a));
    // A side step can clear the swept disk even when the direction of
    // travel is still occluded. Limit reverse progress to a few centimetres.
    if(u.dot(goal)<-.20 || scene.departureAge(u,t)>.36) continue;
    for(double d=.04;d<.47;d+=.04){
      const V2 p=start+d*u;
      if(!planner_.standable(p) || !planner_.poseClear(p,m.base.heading())) break;
      if(d*u.dot(goal)<-.03) break;
      // At some exits the visible landing is barely wider than the
      // chassis. Test short shifts before the head rotates past that
      // patch. The swept disk and the entire translation must still fit.
      if(d<.08 || w_.clear(p)<kRadius+.06 || !planner_.pivotClear(p)) continue;
      if(!planner_.viewShift(start,p,m.base.heading())) break;
      // A valid disk a few millimetres past the rail can disappear at
      // the next scan. Prefer at most two more short steps into the
      // observed shoulder before falling back to an independent sweep.
      const bool reserve=planner_.tightPivot(p,.032);
      const double cost=d+.13*(1.-u.dot(goal))-.18*std::min(w_.clear(p),.6)+
          (reserve?0.:.072);
      if(cost<best){best=cost;result=p;}
      if(reserve) break;
    }
  }
  const int cell=w_.cell(start);
  if(result || cell<0 || w_.terrain[cell].slope>.085) return result;
  // Some level shoulders have no cell centre that admits a turn. Once
  // a short, observed approach to the centreline becomes available,
  // stop the independent head sweep and centre the chassis there.
  const int span=int(std::ceil(.26/w_.res));
  for(int x=-span;x<=span;++x) for(int y=-span;y<=span;++y){
    const V2 p=w_.center(cell)+.5*w_.res*V2(x,y);
    const V2 step=p-start;
    const double d=step.norm();
    if(d<.015 || d>.13 || step.dot(goal)<-.03 || scene.departureAge(step,t)>.36) continue;
    const double cost=d+.4*std::max(0.,-step.dot(goal));
    if(cost>=best || w_.clear(p)>=kRadius+.06 ||
       !planner_.tightPivot(p) || !planner_.viewShift(start,p,m.base.heading())) continue;
    best=cost;result=p;
  }
  return result;
}
void Navigator::centre(const Motion& m,const Aperture& view,const Gate& gate,double dt){
  const auto n=normal(gate.axis);
  const double correction=phase_==Phase::cross && w_.mode=="coarse"?view.drift(m.t):0.;
  const double speed=m.velocity.head<2>().dot(n)+correction;
  const double projected=gate.lateral(m.base.xy());
  // In the close approach use distance to the observed wall(s). Rotating
  // the tilted scanner changes which surfaces constrain global ICP. A map
  // correction at rest must not create a fictitious lateral manoeuvre.
  if(last_wall_<0) lateral_=projected-offset_;
  else {
    const bool still=phase_==Phase::fold && std::abs(speed)<.048 && last_.norm()<.01;
    if(!still) lateral_+=dt*speed;
    if(!view.recent(m.t) && phase_!=Phase::fold){
      const double drift=projected-offset_-lateral_;
      lateral_+=std::clamp(drift,-.018*dt,.018*dt);
    }
  }
  if(view.recent(m.t) && view.relative_t>last_wall_){
    // With consecutive wall returns from the current scan, the IMU
    // propagation since exposure is in the same map frame. Account for
    // the full acceleration history during the scan-to-control delay.
    const double lag=m.t-view.relative_t;
    const double measured=view.relative+(correction!=0.?
        projected-view.projected+std::clamp(lag*correction,-.014,.014):
        .5*lag*(view.rate+speed));
    const double error=measured-lateral_;
    if(last_wall_<0 || std::abs(error)<.07){
      lateral_+=error*(last_wall_<0?1.:(view.sides==2?.83:.62));
      last_wall_=view.relative_t;
    }
  }
  // Never feed a clamped absolute-map correction back into the relative
  // wall error. The two coordinates can disagree under a flat crossbeam.
  // Only the staging goal moves in the map frame.
  offset_=std::clamp(projected-lateral_,-.21,.21);
}
V2 Navigator::follow(const Motion& m){
  const auto& a=plan_.points;
  const auto p=m.base.xy();
  const V2 v=m.velocity.head<2>();
  double best=1.e8;
  size_t next=cursor_;
  for(size_t k=cursor_;k<a.size() && k<=cursor_+16;++k){
    double d=(a[k].p-p).squaredNorm();
    if(d<best){next=k;best=d;}
  }
  cursor_=next;
  const auto& end=a.back();
  left_=end.s-a[cursor_].s;
  if(left_<.66 || (end.p-p).norm()<.49)
    return regulate(m,end.p,std::max(.32,std::min(1.85,a[cursor_].speed)),5.6);
  double preview=std::clamp(.12*v.norm()+.075,.15,.40);
  size_t k=cursor_;
  double speed=a[k].speed;
  while(k+1<a.size() && a[k].s<a[cursor_].s+preview){
    ++k;
    speed=std::min(speed,a[k].speed);
  }
  const V2 dir=(a[k].p-a[cursor_].p).normalized();
  V2 perp=normal(dir);
  const double cross=(a[k].p-p).dot(perp);
  const double lateral=std::clamp(6.6*cross-.60*perp.dot(v),-1.15,1.15);
  return bounded(dir*speed+perp*lateral,cfg_.speed);
}

bool Navigator::clearRun(const Motion& m,const V2& command) const {
  // The drive already limits force. A second, slower ramp of velocity
  // requests is useful around obstacles and on slopes, but delays an
  // unobstructed launch. Require room for both response and braking.
  const V2 p=m.base.xy(),v=m.velocity.head<2>();
  const bool launch=v.norm()<1.23 && last_.norm()<1.88 && left_>2.65;
  if(command.norm()<(launch?1.34:1.8) || left_<2.05 || limited_spin_ || near_walls_ ||
     plan_.yielding || plan_.approach || grade_turn_ || view_wait_>=0.) return false;
  const V2 u=command.normalized(),n=normal(u);
  if(u.dot(v)<-.035 || std::abs(n.dot(v))>.17 ||
     (last_.norm()>.15 && last_.dot(u)<.98*last_.norm())) return false;
  // At low speed include the tangent through the entire stopping
  // distance, even if the path then bends. At 1.23 m/s, 240 ms of
  // response and braking at 4.8 m/s² need less than half a metre.
  // Restrict the whole approach to level ground and require the same
  // clearance farther ahead as for an established straight.
  const double tangent=launch?.66:1.45;
  if(launch && w_.clear(p)<kRadius+.043) return false;
  for(size_t i=cursor_;i<plan_.points.size();++i){
    const auto& point=plan_.points[i];
    const V2 step=point.p-p;
    const int cell=w_.cell(point.p);
    const double along=point.s-plan_.points[cursor_].s;
    const double pad=launch?std::clamp(.044+.15*along,.044,.125):.125;
    if(cell<0 || w_.clearance[cell]<kRadius+pad || w_.terrain[cell].slope>.045 ||
       (along<tangent && std::abs(n.dot(step))>.065)) return false;
    if(along>=1.45) return u.dot(step)>(launch?1.02:1.39) &&
        planner_.spinSegment(p,p+tangent*u);
  }
  return false;
}

V2 Navigator::straightStop(const Motion& m,const V2& nominal) const {
  // Previewing a speed limit is important before a bend or slope. On
  // a clear, level straight the preview also anticipates the braking
  // curve itself. Track a continuous stop instead of braking twice.
  const auto& points=plan_.points;
  const V2 p=m.base.xy(),v=m.velocity.head<2>();
  const V2 delta=points.back().p-p;
  const double distance=delta.norm();
  if(distance<.23 || distance>1.42 || std::abs(left_-distance)>.045) return nominal;
  const V2 dir=delta/distance,n=normal(dir);
  const double rate=dir.dot(v);
  if(rate<1.20 || std::abs(n.dot(v))>.19 || dir.dot(nominal)<.40 ||
     std::abs(n.dot(nominal))>.17) return nominal;
  // Preserve the nominal lateral controller. Check the complete remaining
  // line and the space beyond the stop, not just the cell at the target.
  for(size_t i=cursor_;i<points.size();++i){
    const auto& q=points[i].p;
    const auto j=w_.cell(q);
    if(j<0 || w_.clearance[j]<kRadius+.075 || w_.terrain[j].slope>.045 ||
       std::abs(n.dot(q-p))>.024) return nominal;
  }
  if(!planner_.spinSegment(p,points.back().p+.07*dir)) return nominal;
  // Invert d(v) = v^2/(2a) + v/k. The second term provides a soft
  // hand-off to the stopping servo. Lead the changing speed by the
  // measured response time (approximately mass / velocity gain).
  constexpr double decel=8.,k=20.,lead=.13,b=decel/k;
  const double target=std::sqrt(b*b+2.*decel*distance)-b;
  const double request=target+.8*(target-rate)-lead*decel*target/(target+b);
  const double limit=std::min(cfg_.speed,points[cursor_].speed);
  const double along=dir.dot(nominal);
  if(request<=along || limit<=along) return nominal;
  return bounded(nominal+(std::min(request,limit)-along)*dir,limit);
}

// Estimate the uphill normal of a short ramp from the measured floor.
// The centreline can cross the toe obliquely. Average the transverse
// height change as well as the rise along the route, including the floor
// behind the centre until the rear wheels have climbed.
static std::optional<double> climbBearing(const World& world,const V2& p,const V2& u){
  const V2 n=normal(u);
  V2 gradient=V2::Zero();
  int samples=0;
  for(int k=-6;k<=20;++k){
    const V2 x=p+(.10*k)*u;
    const int j=world.cell(x);
    if(world.excluded(j) || world.terrain[j].slope<.18) continue;
    const int a=world.cell(x+.15*u),b=world.cell(x-.15*u);
    const int c=world.cell(x+.15*n),d=world.cell(x-.15*n);
    if(world.excluded(a) || world.excluded(b) || world.excluded(c) || world.excluded(d))
      return {};
    const double rise=world.terrain[a].z-world.terrain[b].z;
    const double side=world.terrain[c].z-world.terrain[d].z;
    if(!std::isfinite(rise) || !std::isfinite(side) || rise<-.030) return {};
    if(rise<.050) continue;
    if(rise>.19 || std::abs(side)>.14) return {};
    gradient+=u*rise+n*side;
    ++samples;
  }
  if(samples<3 || u.dot(gradient)<.82*gradient.norm()) return {};
  return std::atan2(gradient.y(),gradient.x())-kPi/2;
}

// A diagonal wheel can hang up on the first edge of a ramp. A replan
// from the same pose keeps driving the same wheel against that edge.
// Unload it and square the wheel pair to the uphill approach. Only use
// this at a measured standstill on open ground leading into a known rise.
void Navigator::releaseAtGrade(const Motion& m,const Perception& scene,double t,Command& cmd){
  const V2 p=m.base.xy(),v=m.velocity.head<2>();
  if(!grade_turn_){
    if(stalled_<0. || t-stalled_<.30 || cmd.world.norm()<.35 || v.norm()>.065 ||
       std::abs(m.omega.z())>.32 || last_.norm()<.32) return;
    const V2 u=cmd.world.normalized();
    const double look=std::min(.64,(goal_->p-p).norm());
    if(look<.42 || !planner_.spinSegment(p,p+look*u)) return;
    const int start=w_.cell(p),end=w_.cell(p+look*u);
    if(!planner_.standable(start) || !planner_.standable(end) ||
       w_.terrain[end].z-w_.terrain[start].z<.065) return;
    bool ramp=false;
    for(double d=.20;d<look;d+=.05){
      const int i=w_.cell(p+d*u);
      if(!planner_.standable(i)) return;
      if(w_.terrain[i].slope>.20) ramp=true;
    }
    const double angle=std::atan2(u.y(),u.x())-kPi/2;
    const double error=wrap(angle-m.base.heading());
    if(!ramp || std::abs(error)<.20 || std::abs(error)>1.30) return;
    grade_turn_=GradeTurn{p,u,t,angle};
  }
  const auto& turn=*grade_turn_;
  const double age=t-turn.since;
  if(age>1.25 || (p-turn.start).norm()>.24 || cmd.world.dot(turn.direction)<.23 ||
     !planner_.spinSegment(p,p+.20*v+.24*turn.direction)){
    grade_turn_.reset();
    return;
  }
  const double error=wrap(turn.yaw-m.base.heading());
  // Keep the original path, departure visibility check and collision
  // rollout. Do not translate while unloading the contact or turning.
  if(age<.12 || std::abs(error)>.26 || scene.departureAge(cmd.world,t)>.40)
    cmd.world.setZero();
  else cmd.world=bounded(cmd.world,.89);
  cmd.yaw_rate=std::clamp(8.*error-.68*m.omega.z(),-2.65,2.65);
  detail_="GRADE_TURN";
}

// A short raised strip may stop the last wheel before the chassis
// reaches the goal. Reject smooth grades and unmapped edges.
bool Navigator::raisedStep(const V2& direction) const {
  const int end=w_.cell(goal_->p);
  if(w_.excluded(end)) return false;
  double previous=w_.terrain[end].z,largest=0.;
  for(int i=1;i<=4;++i){
    const int cell=w_.cell(goal_->p-(i*.04)*direction);
    if(w_.excluded(cell)) return false;
    const double z=w_.terrain[cell].z;
    largest=std::max(largest,previous-z);
    previous=z;
  }
  const double rise=w_.terrain[end].z-previous;
  return largest>=.028 && rise>=.034 && rise<=.095;
}

// Keep the usual acceleration limiter, obstacle rollout, heading servo
// and arrival test. Allow one effort along the final chord and one
// unload if a lip later prevents the wheels from pivoting in place.
std::optional<V2> Navigator::stepAssist(const Motion& m,const V2& normal,double t,bool clear){
  auto release=[&]() -> std::optional<V2>{step_.release();return {};};
  if(!clear || (step_.used && step_.unloaded && step_.until<0.)) return release();
  const V2 p=m.base.xy(),v=m.velocity.head<2>(),to=goal_->p-p;
  const double distance=to.norm(),tilt=normal.norm();
  const double yaw=wrap(goal_->yaw-m.base.heading()),rate=std::abs(m.omega.z());
  if(tilt<.090 || tilt>.26 || brake_tilt_.dot(normal)<.060*tilt || v.norm()>.43 ||
     distance>.105 || rate>.60) return release();
  const bool active=step_.until>=0.;
  if(active && t>=step_.until) return release();
  const bool pivot=active?step_.turning:std::abs(yaw)>.21;
  if(!active && step_.turning!=pivot) step_.since=-1.;
  step_.turning=pivot;
  if(pivot){
    // The normal points downhill. A small displacement uphill unloads
    // the wheel against the edge. Require a stationary yaw error over a
    // complete braking interval and a clear swept disk beyond the coast.
    if(std::abs(yaw)<.13 || std::abs(yaw)>.40) return release();
    if(!active){
      if(step_.unloaded || distance>.032 || rate>.043 || v.norm()>.036 ||
         t-entered_<.55) return release();
      if(step_.since<0.){
        // The steepest uphill direction can point at the side of a
        // narrow step. Test a small fan on the same mapped lip without
        // shortening the braking distance. Prefer a spare cell for
        // coast, then freeze the direction throughout verification.
        const V2 uphill=-normal/tilt;
        V2 chosen=V2::Zero();
        for(double length:{.265+w_.res,.265}){
          for(double a:{0.,.08,-.08,.16,-.16,.24,-.24,.30,-.30}){
            const V2 u=Eigen::Rotation2Dd(a)*uphill;
            if(!raisedStep(u) || !planner_.spinSegment(p,p+.20*v+length*u)) continue;
            chosen=u;break;
          }
          if(!chosen.isZero()) break;
        }
        if(chosen.isZero()) return release();
        step_.since=t;
        step_.direction=chosen;
        step_.yaw=yaw;
        step_.start=p;
      }
    }
    const V2 u=step_.direction;
    if(std::abs(yaw-step_.yaw)>(active?.078:.026) || (p-step_.start).norm()>(active?.050:.016) ||
       -u.dot(normal)<.94*tilt || !planner_.spinSegment(p,p+.20*v+.265*u)) return release();
    if(!active){
      if(!dwellElapsed(step_.since,t,.44)) return {};
      if(!raisedStep(u)) return release();
      step_.unloaded=true;
      step_.until=t+.23;
    }
    if(u.dot(p-step_.start+.09*v)>.052) return release();
    return 1.22*u;
  }
  if((step_.used && !active) || distance<.024 || std::abs(yaw)>.105) return release();
  const V2 direction=active?step_.direction:to/distance;
  if(-direction.dot(normal)<.63*tilt || to.dot(direction)<.93*distance ||
     !planner_.spinSegment(p,p+.20*v+.19*direction)) return release();
  if(!active){
    if(t-entered_<.20 || v.norm()>.058 || rate>.19 ||
       last_.dot(direction)<.255 || !raisedStep(direction)) return release();
    if(step_.since<0.) step_.since=t;
    if(!dwellElapsed(step_.since,t,.10)) return {};
    step_.direction=direction;
    step_.used=true;
    step_.until=t+.20;
  }
  if(to.dot(direction)-.09*v.dot(direction)<.018) return release();
  return .92*direction;
}

bool Navigator::risk(const Motion& m,const V2& cmd,const std::vector<Track>& tracks,double t) const {
  // Roll out the chassis response and braking segment in the same time
  // coordinates as each moving object, including measurement age.
  V2 v=m.velocity.head<2>(),p=m.base.xy();
  const V2 start=p;
  for(int i=1;i<=15;++i){
    const double dt=i*.04;
    V2 desired=dt<=.24?cmd:V2::Zero();
    v+=.29*(desired-v);
    p+=v*.04;
    for(const auto& o:tracks){
      const double distance=o.separation(p,t+dt);
      if(distance<kRadius+.045 && distance<o.separation(start,t+dt)-.003) return true;
    }
    if((phase_==Phase::drive || phase_==Phase::turn || phase_==Phase::look || phase_==Phase::dock) &&
       !planner_.standable(p) && w_.clear(p)<.34 &&
       w_.clear(p)<w_.clear(start)-.005) return true;
  }
  if((phase_==Phase::drive || phase_==Phase::wait) && !cmd.isZero())
    for(const auto& o:tracks)
      if(o.crossesStop(start,m.velocity.head<2>(),cmd,t)) return true;
  return false;
}

bool RouteHold::safe(const Motion& m,const std::vector<Track>& tracks,double t) const {
  if((active() && t>=until_) || tracks.empty() || m.velocity.head<2>().norm()>1.75 ||
     std::abs(m.omega.z())>3.2) return false;
  // Test the complete braking segment against all tracks, including
  // unseen footprints. Cover motion between prediction samples too.
  const V2 drift=.14*m.velocity.head<2>();
  for(const auto& o:tracks){
    const double pad=.09+.05*o.v.norm();
    for(int i=0;i<=15;++i){
      const double h=.1*i;
      const V2 d=o.position(t+h)-m.base.xy();
      const double u=std::clamp(d.dot(drift)/std::max(1.e-8,drift.squaredNorm()),0.,1.);
      if((d-u*drift).norm()<kRadius+o.radius+pad) return false;
    }
  }
  return true;
}

bool RouteHold::wait(const Plan& route,const Plan& detour,const Motion& m,
                     const std::vector<Track>& tracks,double t){
  if(!route.crossing || route.crossing->upright() || route.yielding ||
     !detour.valid() || !detour.crossing || detour.crossing->gate==route.crossing->gate ||
     detour.estimate-route.estimate<1.6 || !safe(m,tracks,t)) return false;
  if(active()) return true;
  const V2 ahead=route.crossing->entry-m.base.xy();
  const V2 view=(m.sensor.q*V3::UnitZ()).head<2>();
  if(ahead.norm()<.80 || ahead.norm()>2.65) return false;
  const auto visible=[&](const V2& relative){
    return view.dot(relative)>.60*view.norm()*relative.norm();
  };
  for(const auto& o:tracks){
    const V2 delta=route.crossing->entry-o.position(t);
    if(o.surface() || o.unseen || o.hits<3 || t-o.stamp>.30 || o.v.norm()<.22 ||
       delta.norm()>1.95 || o.v.dot(delta)<.12) continue;
    // The conflicting track can be in the low sector even when the
    // entrance itself is not. Stay stopped looking at the vehicle in
    // that case. The normal departure check still gates any restart.
    if(!visible(ahead) && !visible(o.position(t)-m.base.xy())) continue;
    // Do not reset the deadline when a new scan reaffirms the block.
    until_=t+1.45;
    return true;
  }
  return false;
}

Command Navigator::update(const Motion& m,const Perception& scene,const Gimbal& g,double t,
                          const std::vector<Track>& peers){
  Command cmd;
  view_age_.reset();
  const double dt=std::clamp(t-last_t_,.003,.055); last_t_=t;
  if(!goal_) return cmd;
  spin_.observe(m.t,spin_command_,m.base.heading(),m.omega.z());
  spin_command_=0;
  if(!parking() && t-began_>75.) return stop("TASK_TIMEOUT");
  const auto p=m.base.xy();
  const auto v=m.velocity.head<2>();
  near_walls_=std::any_of(w_.gates.begin(),w_.gates.end(),[&](const Gate& gate){
    return gate.confined(p,kRadius+.09);
  });
  auto tracks=scene.obstacles(t);
  // Optional patrol cooperation. Keep the original lidar evidence independent
  // for diagnostics and protect its full footprint during a disagreement.
  for(const auto& peer:peers){
    if(peer.hits && t>=peer.stamp-.02 && t-peer.stamp<.20 &&
       (peer.position(t)-p).squaredNorm()<16.) tracks.push_back(peer);
  }
  auto roomToSpin=[&]{
    if(near_walls_ || !planner_.spinClear(p)) return false;
    for(const auto& o:tracks){
      for(double horizon:{0.,.16,.32})
        if(o.separation(p,t+horizon)<kRadius+.06) return false;
    }
    return true;
  };
  auto request=[&](bool up) {
    if(t>=retry_) {cmd.request_up=up;retry_=t+.6;}
  };
  auto stable=[&](bool ok,double interval){
    if(!ok) {still_=-1;return false;}
    if(still_<0) still_=t;
    return dwellElapsed(still_,t,interval);
  };
  if(!g.connected || t-scene.stamp>.36) {
    hold(); detail_="STALE_INPUT";return cmd;
  }
  // A stop during SETTLE need not change phase. Report the interlock
  // only while it is applied, not on the subsequent successful action.
  // The brake counter and the previously published samples retain it.
  if(detail_=="STALE_INPUT" || detail_=="BRAKING" ||
     (detail_=="PREDICTED_COLLISION" && phase_!=Phase::wait)) detail_.clear();
  const auto final_error=(goal_->p-p).norm();
  const V3 up=m.base.q*V3::UnitZ();
  const double xy=up.head<2>().norm();
  const bool tilted=xy>.010;
  const int destination=w_.cell(goal_->p);
  const bool steep=destination>=0 && w_.terrain[destination].slope>.31;
  const double yaw_error=wrap(goal_->yaw-m.base.heading());
  // With a wheel on a break in grade a passive stop can release the
  // drive's planar integral and induce yaw. Switch after an unsettled
  // approach. Beside a wall on a moderate grade the PI can hold zero
  // speed if we keep sending it. Independently bound the coast, support
  // effort and yaw correction when a full turn is not available.
  const bool checking_brake=phase_==Phase::settle || parking();
  // A hard diagonal stop rocks the chassis from side to side. A single
  // peak can look like a wheel on a small ledge even on level ground.
  // Average the horizontal normal as a vector so opposite excursions
  // cancel. Keep immediate support on unmistakable ramps.
  if(phase_==Phase::settle)
    brake_tilt_+=dt/(.16+dt)*(up.head<2>()-brake_tilt_);
  const bool on_grade=xy>.040 ||
      (tilted && brake_tilt_.dot(up.head<2>())>.009*xy);
  const auto quietLanding=[&]{
    return std::all_of(tracks.begin(),tracks.end(),[&](const auto& o){
      return StopLoad::beside(o,p,goal_->p,t);
    });
  };
  const bool unrestricted=checking_brake && roomToSpin();
  const bool wall_brake=checking_brake && !unrestricted && !near_walls_ &&
      !transit_ && tracks.empty() && destination>=0 && w_.terrain[destination].slope>.085 &&
      xy>.04 && xy<.29 && v.norm()<.028 &&
      (requested_-p).norm()<((parking() || parked_>=0)?.031:.023) &&
      planner_.brakeClear(p,.16*v,m.base.heading(),yaw_error,m.omega.z());
  // A sustained, mapped grade needs support as the wheels come to rest.
  // Start the hand-off when the same normal persists through the approach.
  // A bump on flat ground must still pass the longer confirmation window.
  const bool incline=phase_==Phase::settle && !near_walls_ && !transit_ &&
      tracks.empty() && !plan_.approach && goalOffset()<.010 && destination>=0 &&
      w_.terrain[destination].slope>.105 && !steep && xy>.095 && xy<.27 &&
      brake_tilt_.dot(up.head<2>())>.065*xy && g.ready(true) &&
      std::abs(yaw_error)<.024 && std::abs(m.omega.z())<.055;
  // A correction can briefly move the raised turret at more than the
  // stationary rate. Require rest to arm, and bound the tracking motion
  // and the predicted deflection independently during the push. Arrival
  // and passage locks still require the full stationary encoder test.
  const bool tracking_head=step_.until>=t && g.raisedForView() && !g.spinning &&
      std::abs(g.joints.dyaw)<.35 &&
      std::abs(wrap(g.joints.yaw))+.035*std::abs(g.joints.dyaw)<.025;
  const auto step=phase_==Phase::settle?stepAssist(m,up.head<2>(),t,
      unrestricted && !slope_stop_ && !level_stop_ && parked_<0 && tracks.empty() &&
      !transit_ && !plan_.approach && goalOffset()<.001 && destination>=0 &&
      w_.terrain[destination].slope>.085 && !steep && (g.ready(true) || tracking_head)):std::nullopt;
  if(detail_=="STEP_ASSIST" || detail_=="STEP_UNLOAD") detail_.clear();
  if(!step && phase_==Phase::settle && !slope_stop_ && parked_<0 && on_grade &&
     t-entered_>(steep?.26:incline?.32:.78) && final_error<.065 && v.norm()<.15 &&
     std::abs(yaw_error)<.18 && g.ready(true) && (unrestricted || wall_brake)){
    slope_stop_=true;slope_bias_=brake_relief_=0.;still_=-1;
  }
  if(slope_stop_ || level_stop_){
    const bool maintaining=parking();
    // The rate of the turret relative to the chassis responds to the yaw
    // servo. Requiring it to be motionless throughout a correction resets
    // the integrator precisely when it starts to counteract the load. Keep
    // the upright geometry and command interlocks throughout, and require
    // settled joints again for the entire final stop verification.
    const bool upright=g.connected && g.want_upright && !g.spinning &&
        std::abs(g.joints.roll-kPi/2)<.022 && std::abs(wrap(g.joints.yaw))<.025;
    if(!upright || (!unrestricted && !wall_brake) || final_error>(maintaining?.065:.10) ||
       (level_stop_ && (xy>.048 || !unrestricted || !quietLanding() ||
                        v.norm()>.080 || (!maintaining && final_error>.030))) ||
       std::abs(yaw_error)>(maintaining?.12:.28) || v.norm()>.28){
      if(maintaining){cancel();return {};}
      set(Phase::settle,t);
    } else {
      // The frozen planar PI can hold 35 N without a speed request. On
      // steeper grades it saturates even at rest. Replace only that missing
      // effort via Kp=80 N/(m/s), using the estimated support normal and
      // the 10.2 kg chassis. Stay below the 0.08 m/s stall-assist threshold.
      // Keep this term through capture, never chase a new position in PARK.
      const double load=(10.2*9.81)*xy/std::max(.80,up.z());
      const double nominal=std::clamp((load-35.)/80.,0.,.079);
      if(load>35.){
        const V2 downhill=up.head<2>()/xy;
        const double slip=downhill.dot(v);
        const double effort=(load-35.)/80.+1.15*slip;
        cmd.world=-std::clamp(effort,0.,.079)*downhill;
      }
      const double distance=(requested_-p).norm();
      // At a crest the registered centre can be on level ground while
      // the downhill wheels still resist a turn. Check the full uphill
      // sweep and the change of height under the two axles. A swaying
      // chassis on a flat pad is not enough to arm this correction.
      bool crest=false;
      if(!maintaining && parked_<0 && slope_stop_ && unrestricted && !near_walls_ &&
         tracks.empty() && !plan_.approach && !transit_ && goalOffset()<.001 &&
         destination>=0 && w_.terrain[destination].slope<.065 &&
         xy>.018 && xy<.095 && distance<.040 && v.norm()<.16){
        const V2 down=up.head<2>()/xy;
        const int lower=w_.cell(goal_->p+.27*down),upper=w_.cell(goal_->p-.20*down);
        const double z=w_.terrain[destination].z;
        crest=!w_.excluded(lower) && !w_.excluded(upper) &&
              z-w_.terrain[lower].z>.026 && z-w_.terrain[lower].z<.108 &&
              std::abs(z-w_.terrain[upper].z)<.015 && planner_.spinSegment(p,p+.20*v-.14*down);
      }
      if(!maintaining){
        // Start the final dwell under the same effort
        // that will be sent after success. Watch any residual slide before
        // completing the action and only recapture outside the dead band.
        if(parked_<0 && distance<.023 && v.norm()<.028 &&
           std::abs(yaw_error)<.032 && std::abs(m.omega.z())<.08){
          parked_=t;
          brake_position_=p;
          brake_drift_.setZero();
          // On a crest one axle may already be on the level. The IMU
          // tilt then overestimates the force needed to hold the wheels.
          // At measured rest retain the previous uphill effort instead
          // of applying the entire grade estimate in one control tick.
          brake_relief_=0.;
          brake_preload_.setZero();
          // A crest can leave a small tilt after one axle has reached
          // level ground. A long yaw correction at the lip may have loaded
          // the velocity PI in either direction. Avoid a step down to zero
          // effort at capture. Preserve only the recent proportional term,
          // then let the same bounded transfer as a moderate grade decay.
          if(load>=1. && load<=8. && unrestricted && !near_walls_ &&
             tracks.empty() && distance>.010 && last_.norm()>.050 &&
             last_.dot(goal_->p-p)>0. && (last_-v).dot(last_)>0.)
            brake_preload_=bounded(last_-v,.074);
          if(load>8. && load<30.){
            const V2 down=up.head<2>()/xy;
            brake_preload_=std::clamp((last_-v).dot(down),-.074,0.)*down;
          }
          if(load>35. && v.norm()<.015){
            const V2 down=up.head<2>()/xy;
            const double supported=(v-last_).dot(down);
            brake_relief_=std::clamp(nominal-supported,0.,nominal);
          }
        }
        if(distance>.031 || v.norm()>.075 || std::abs(yaw_error)>.063) parked_=-1;
        if(parked_<0){
          // As the grade changes under one axle, hitting the drive's
          // breakaway threshold repeatedly converts small errors into
          // a cycle of stick and slip. Reserve that effort for recovery
          // farther out. Approach the holding effort with rate damping.
          if(load>32.){
            const double limit=std::clamp(.076+3.8*(distance-.012),.076,.19);
            const V2 trim=3.6*(goal_->p-p)-.56*v;
            cmd.world=bounded(cmd.world+trim,limit);
          } else {
            cmd.world=regulate(m,goal_->p,.19,4.);
            // Only supplement an already requested uphill correction
            // when yaw effort has persisted with almost no motion. Fade
            // at the goal and immediately release when the turn starts.
            if(crest && xy>.044 && std::abs(yaw_error)>.055 &&
               std::abs(m.omega.z())<.095 && slope_bias_*yaw_error>.038 &&
               g.ready(true) && v.norm()<.052 && brake_tilt_.dot(up.head<2>())>.035*xy){
              const V2 down=up.head<2>()/xy;
              const double remaining=(p-goal_->p+.14*v).dot(down);
              if(remaining>.004 && cmd.world.dot(down)<0.)
                cmd.world=bounded(cmd.world-std::min(.096,6.0*(remaining-.004))*down,.19);
            }
          }
        }
      }
      if(load>35. && (maintaining || parked_>=0)){
        // Near saturation the planar PI can retain a transverse load
        // after the approach. The chassis then creeps diagonally, even
        // with the correct nominal force along the fall line. Damp both
        // axes about the actual brake point using the same control before
        // and after success. Low-pass the 10 Hz registration residuals.
        const V2 down=up.head<2>()/xy;
        const V2 across=v-down*down.dot(v);
        brake_drift_+=dt/(.095+dt)*(p-brake_position_-brake_drift_);
        // Recover an underestimated holding force on a sustained
        // downhill slide. No new motion reference is created in PARK.
        const double slip=down.dot(brake_drift_);
        brake_relief_=std::max(0.,brake_relief_-dt*4.*std::max(0.,slip-.002));
        const double relief=std::min(brake_relief_,std::max(0.,-cmd.world.dot(down)));
        cmd.world=bounded(cmd.world+relief*down-3.5*brake_drift_-.63*across,.079);
      } else if((maintaining || parked_>=0) && !brake_preload_.isZero()){
        // On moderate grades a sudden zero reference removes the
        // proportional support before the planar integrator takes over.
        // Transfer that support at Ki/Kp, keeping its net force steady
        // at rest. Do not carry the approach position servo into PARK.
        // On level ground rapid position corrections are mostly scan
        // noise. Use a slower drift loop and let the velocity feedback
        // handle transients instead of following every registration.
        const double smoothing=level_stop_?.18:.095;
        brake_drift_+=dt/(smoothing+dt)*(p-brake_position_-brake_drift_);
        brake_preload_*=std::exp(-dt*(45./80.));
        if(brake_preload_.norm()<.0005) brake_preload_.setZero();
        // On a level stop the residual drive effort can change direction
        // as the wheel PI unwinds. Dampen the measured rebound on the
        // faster velocity loop. Keep the slower position filter and
        // leave the slope support, command cap and stop dwell unchanged.
        const double kp=level_stop_?2.25:3.5,kd=level_stop_?1.85:.62;
        cmd.world=bounded(brake_preload_-kp*brake_drift_-kd*v,.079);
        if(wall_brake && !planner_.brakeClear(p,.16*v,m.base.heading(),yaw_error,m.omega.z(),cmd.world))
          cmd.world.setZero();
      }
      if(risk(m,cmd.world,tracks,t)){
        if(maintaining) cancel();
        else {set(Phase::wait,t);++brakes;}
        return {};
      }
      // A wheel on the lip may need the available 8 Nm to rotate.
      // The frozen yaw drive delivers 4 Nm per rad/s of rate error.
      const double authority=wall_brake?.08:(load>32.?2.:1.15);
      const double limit=wall_brake?.14:(load>32.?2.1:1.55);
      // Unload the accumulated yaw torque as a wheel reaches the
      // plateau. Retain ordinary yaw damping throughout the release.
      if(crest && std::abs(m.omega.z())>.115 && slope_bias_*m.omega.z()>0. &&
         std::abs(yaw_error)<.15*std::abs(m.omega.z())+.048)
        slope_bias_*=std::exp(-dt/.085);
      else slope_bias_=std::clamp(slope_bias_+dt*14.*yaw_error,-authority,authority);
      cmd.yaw_rate=std::clamp(8.5*yaw_error-.85*m.omega.z()+slope_bias_,-limit,limit);
      last_=cmd.world;
      detail_=level_stop_?"LEVEL_BRAKE":wall_brake?"GRADE_BRAKE":"SLOPE_HOLD";
      if(!maintaining && stable(parked_>=0 && g.ready(true) && distance<.031 && v.norm()<.022 &&
                                 std::abs(yaw_error)<.036 && std::abs(m.omega.z())<.055,
                                 load>35.?.60:level_stop_?.26:.36)){
        cmd.success=true;
        set(Phase::park,t);
      }
      return cmd;
    }
  }
  if(phase_==Phase::look){
    const V2 delta=turn_point_-p;
    limited_spin_=true;
    // A wide target can share a cell edge with a much tighter shoulder.
    // Do not end the shift early on the wrong side of that boundary.
    const bool tight=w_.clear(turn_point_)<kRadius+.06 ||
        (delta.norm()<.035 && w_.clear(p)<=kRadius+.035 && !planner_.tightPivot(p));
    cmd.world=regulate(m,turn_point_,tight?.20:.40,5.);
    const bool wide=planner_.tightPivot(turn_point_,.032);
    const bool reached=tight?delta.norm()<.008 && roomToSpin():
        wide?delta.norm()<.024 && roomToSpin() && planner_.tightPivot(p,.015) &&
             planner_.spinSegment(p,p+.22*v):
        delta.norm()<.018 || (delta.norm()<.035 && roomToSpin());
    if(!g.raisedForView() || near_walls_ || t-entered_>1.35 ||
       (reached && v.norm()<(tight?.045:.08)) ||
       (delta.norm()>(tight?.018:.05) && scene.departureAge(delta,t)>.46) ||
       !planner_.viewShift(p,turn_point_,m.base.heading()) || risk(m,cmd.world,tracks,t)){
      set(Phase::plan,t);cmd.world.setZero();
    }
    last_=cmd.world;
    return cmd;
  }
  if(phase_==Phase::wait && t-entered_>.20) set(Phase::plan,t);
  // Reconsider a closing track as soon as another exposure is available.
  // Waiting three frames can commit the chassis to the wrong side of a post.
  const bool closing=std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
    const V2 relative=o.position(t)-p;
    return o.stamp>planned_scan_ && relative.squaredNorm()<3.6*3.6 &&
           o.v.squaredNorm()>.06 && relative.dot(o.v)<-.15;
  });
  const bool yielding=plan_.yielding && (tracks.empty() || scene.stamp>planned_scan_);
  const auto beginDock=[&](const V2& pivot){
    turn_point_=pivot;
    heading_=m.base.heading();
    dock_=Dock::approach;
    bend_.reset();
    set(Phase::dock,t);
  };
  if(route_hold_.active() && scene.stamp<=planned_scan_ && g.raisedForView() && !g.spinning &&
     route_hold_.safe(m,tracks,t) && !risk(m,V2::Zero(),tracks,t)) return cmd;
  if(phase_==Phase::plan || (phase_==Phase::drive && (yielding || route_hold_.active() ||
      (!tracks.empty() && (t-planned_>.28 || (closing && t-planned_>=.09)))))){
    auto begin=Clock::now();
    auto next=planner_.plan(p,goal_->p,tracks,t,avoid_,m.base.heading(),goal_->yaw,t-began_);
    plan_ms=elapsed(begin)*1000;
    ++replans;planned_=t;planned_scan_=scene.stamp;
    if(phase_==Phase::drive && transit_ && !near_walls_ && !cfg_.shortest &&
       g.raisedForView() && !g.spinning && !risk(m,V2::Zero(),tracks,t) &&
       route_hold_.wait(plan_,next,m,tracks,t)){
      detail_="WAIT_ROUTE";
      view_wait_=-1.;last_.setZero();
      return cmd;
    }
    plan_=std::move(next);
    cursor_=0;
    if(!plan_.valid()){
      set(Phase::wait,t);detail_=plan_.error;last_.setZero();
    } else {
      transit_=plan_.crossing;
      offset_=0.;
      last_wall_=blocked_since_=-1;
      restaged_=false;fold_bias_=0.;
      heading_=goal_->yaw;
      axis_=false;
      if(transit_) heading_=transit_->heading();
      // Preserve the start of a sight-line hold across replans. A changing
      // track must not indefinitely restart the visibility timeout.
      const bool waiting=phase_==Phase::drive && view_wait_>=0.;
      const double since=view_wait_;
      set(Phase::drive,t);
      if(waiting) view_wait_=since;
      if(plan_.departure){
        // Return to a safe axial footprint before selecting the next
        // passage or rotating. Replan there from the measured position.
        transit_.reset();
        beginDock(*plan_.departure);
        dock_=Dock::leave;
      } else if(!plan_.yielding && (!transit_ || transit_->upright())){
        const auto landing=planner_.bayLanding(transit_?transit_->entry:goal_->p);
        if(landing && planner_.bayLanding(p)==landing &&
           (!transit_ || (*landing-transit_->entry).norm()<.001)){
          beginDock(*landing);
        }
      }
    }
  }
  if(phase_==Phase::wait){
    limited_spin_=!roomToSpin();
    if(g.want_upright && w_.clear(p)>kRadius+.035 && !(transit_ && left_<1.15)){
      // A single scanner needs a changing bearing even when the translation
      // planner has stopped. Never enable the sweep in a reserved passage.
      if(cfg_.sweep && !limited_spin_) cmd.yaw_rate=spin_command_=spin_rate_;
      const auto allowed=[&](const V2& candidate){
        const double freshness=v.dot(candidate)>.23?.73:.45;
        return (!cfg_.sweep || scene.blindTime(candidate,t)<freshness) &&
               !risk(m,candidate,tracks,t);
      };
      const V2 yield=near_walls_?V2::Zero():planner_.yieldVelocity(p,v,tracks,t,allowed);
      if(!yield.isZero()){
        detail_="YIELD";cmd.world=yield;
      } else if(plan_.error=="START_OCCUPIED" && v.norm()<.50){
        V2 retreat=planner_.escape(p,goal_->p,tracks,t);
        if(!retreat.isZero() && (!cfg_.sweep || scene.blindTime(retreat,t)<.52)
            && !risk(m,retreat,tracks,t)){
          detail_="BACK_OFF";cmd.world=retreat;
        }
      }
    }
    last_=cmd.world;
    return cmd;
  }
  if(phase_==Phase::dock){
    // The short, level pocket behind a diagonal gap may have just one
    // place to rotate. Approach it at the arrival yaw, rotate there,
    // then slide into the requested pose. On departure stop at the same
    // pivot and let the independent ORIENT interlock handle the gap.
    if(t-entered_>8.) return stop("DOCK_BLOCKED");
    if(!g.want_upright) request(true);
    if(!g.raisedForView() || g.spinning){last_.setZero();return cmd;}
    const V2 destination=dock_==Dock::finish?goal_->p:turn_point_;
    const double distance=(destination-p).norm();
    left_=distance+(!transit_ && dock_!=Dock::finish?(turn_point_-goal_->p).norm():0.);
    limited_spin_=dock_!=Dock::rotate;
    if(dock_==Dock::rotate){
      if(!roomToSpin() || distance>.028){
        set(Phase::plan,t);last_.setZero();return {};
      }
      cmd.world=regulate(m,turn_point_,.09);
      if(stable(std::abs(yaw_error)<.024 && std::abs(m.omega.z())<.08 && v.norm()<.04 &&
                planner_.dockingPose(goal_->p,m.base.heading()),.06)){
        dock_=Dock::finish;
        bend_.reset();
      }
    } else if((dock_==Dock::approach || dock_==Dock::leave) &&
              distance<.015 && v.norm()<.048 && roomToSpin()){
      bend_.reset();
      if(dock_==Dock::leave){
        set(Phase::plan,t);
      } else if(transit_){
        heading_=transit_->heading();
        set(Phase::orient,t);
      } else {
        heading_=goal_->yaw;
        dock_=Dock::rotate;
      }
    } else {
      // Recheck both chords after every pose update. Do not cut across
      // the inner corner as the estimator and the brake settle.
      const auto clear=[&](const V2& a,const V2& b){
        return planner_.dockClear(a,b,heading_) && planner_.dockClear(a,b,m.base.heading());
      };
      const auto guide=dock_==Dock::finish && plan_.approach?
          planner_.dockGuide(turn_point_,p,destination,heading_,m.base.heading()):std::nullopt;
      if(guide) bend_=guide;
      else if(clear(p,destination)) bend_=destination;
      else if(!bend_ || !clear(p,*bend_) || !clear(*bend_,destination)){
        bend_=planner_.bayStep(p,destination,heading_);
      }
      if(!bend_ || !clear(p,*bend_) || !clear(*bend_,destination)){
        // While still at the certified pivot, correct a residual yaw
        // under load rather than releasing the heading servo. Never
        // attempt such a turn after entering the narrow translation.
        if(dock_==Dock::finish && (p-turn_point_).norm()<.026 && roomToSpin()){
          dock_=Dock::rotate;still_=-1.;bend_.reset();
        }
        last_.setZero();detail_="DOCK_CLEARANCE";return {};
      }
      detail_.clear();
      if(dock_==Dock::finish && distance<(guide?.033:.055) && *bend_==destination){
        set(Phase::settle,t);
      } else if(guide){
        cmd.world=regulate(m,*guide,.235,7.5);
      } else {
        cmd.world=regulate(m,*bend_,.34,5.);
      }
    }
  }
  bool hold_travel_heading=false,capture_view=false;
  if(phase_==Phase::drive){
    if(!g.want_upright) {request(true);last_.setZero();return cmd;}
    if(transit_ && !transit_->upright()) {
      const auto& obs=scene.opening(transit_->gate);
      if(obs.recent(t) && std::abs(obs.offset)<.072)
        offset_=.65*offset_+.35*obs.offset;
    }
    cmd.world=follow(m);
    if(!near_walls_ && !plan_.yielding && !plan_.approach && tracks.empty() &&
       !limited_spin_ && view_wait_<0. && left_<=1.48 && xy<.040 &&
       g.raisedForView() && !g.spinning && (!transit_ || !transit_->upright()))
      cmd.world=straightStop(m,cmd.world);
    // On the last metre of a steep landing both axles must settle on
    // their new support before the stop controller can estimate load.
    // Finish the last turn early and bound downhill approach energy.
    const bool landing=steep && !transit_ && !plan_.yielding && left_<1.65;
    if(landing) cmd.world=bounded(cmd.world,.36+1.18*left_);
    if(plan_.yielding){
      const V2 destination=transit_?transit_->entry:goal_->p;
      left_+=(destination-plan_.points.back().p).norm();
      if(detail_.empty()) detail_="YIELD_CROSSING";
    }
    const bool cruise=!near_walls_ && left_>(transit_?1.15:.68);
    const bool current_room=roomToSpin();
    // A completed, sensor-confirmed view releases this hold. Centimetric
    // scan-registration changes on the edge of a landing can toggle the
    // swept-disk test each frame. Do not cancel a running turret sweep
    // and start spinning the chassis as soon as one such test passes.
    const bool independent=g.spinning && view_wait_>=0.;
    bool spin_room=current_room && !independent;
    // Check the path before the response delay carries a spinning corner
    // into a narrow area. Keep the nearest axial heading across short gaps.
    const double preview=.22+.33*v.norm();
    const bool looking=cfg_.sweep && (v.norm()<.19 || view_wait_>=0.) &&
                       cmd.world.norm()>.2 && scene.departureAge(cmd.world,t)>.45;
    for(size_t i=cursor_;!looking && spin_room && i<plan_.points.size() &&
        plan_.points[i].s-plan_.points[cursor_].s<=preview;++i)
      spin_room=planner_.spinClear(plan_.points[i].p);
    if(!spin_room) last_restriction_=t;
    if(!spin_room || t-last_restriction_<.16){
      if(!limited_spin_){
        const double quarter=kPi/2;
        travel_heading_=wrap(quarter*std::round((m.base.heading()+.10*m.omega.z())/quarter));
      }
      limited_spin_=true;
    } else limited_spin_=false;
    // A wall at the end of a grade can leave room for just the requested
    // heading. Finish the turn over open ground before loading the front
    // wheels. Keep checking the chord and the existing departure interlock.
    const bool grade_approach=!transit_ && !plan_.yielding && !plan_.approach &&
        !looking && !independent && tracks.empty() && left_<2.60 &&
        destination>=0 && w_.terrain[destination].slope>.085 &&
        !planner_.spinClear(goal_->p) && planner_.fixedHeading(p,goal_->p,goal_->yaw);
    if(grade_approach && limited_spin_ && std::abs(yaw_error)<.095 &&
       planner_.fixedHeading(p,goal_->p,m.base.heading())){
      travel_heading_=goal_->yaw;
      hold_travel_heading=true;
    }
    // The slanted lidar only sees low obstacles for a portion of each
    // revolution. Spend more of each turn looking along the path, and
    // bring the low sector back sooner while it points away. Keep the
    // measured visibility and braking interlocks independent of this
    // commanded rate. The turret can be moving relative to the chassis.
    auto scanRate=[&](double limit,bool returning=false){
      const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
      const V2 look=Eigen::Rotation2Dd(.11*m.omega.z())*low;
      const double dot=look.dot(cmd.world)/std::max(.001,look.norm()*cmd.world.norm());
      // At cruise a turn costs nearly two metres of travel behind
      // the blind arc. Start recovering the low sector at the edge
      // of the forward cone. Keep normal exposure through its centre
      // and the same peak rate and age limit as on a full reversal.
      const double back=std::clamp(returning?1.70*(.75-dot):1.35*(.60-dot),0.,1.);
      const double factor=returning?2.35:1.80;
      const double fast=std::max(std::abs(spin_rate_),std::min(limit,factor*std::abs(spin_rate_)));
      return std::copysign(std::lerp(std::abs(spin_rate_),fast,back),spin_rate_);
    };
    // On the short link between two passages a fresh low scan may
    // already cover the departure. Choose the turn from the present
    // heading, not the sense of the last survey before folding.
    if(cruise && !limited_spin_ && !looking && transit_ && !transit_->upright() &&
       !plan_.yielding && left_<3.55 && t-entered_<=.04 && v.norm()<.12 &&
       std::abs(m.omega.z())<.15 && !g.spinning && tracks.empty()){
      const double angle=wrap(heading_-m.base.heading());
      if(std::abs(angle)>.60) spin_rate_=std::copysign(std::abs(spin_rate_),angle);
    }
    // On a short approach start the final turn as soon as the departure
    // sector is visible. Continuing the sweep can add almost a half-turn
    // after translation has already settled.
    if(cruise && !limited_spin_ && !grade_approach &&
       (transit_ || (!landing && left_>1.22) || looking)) {
      // On an open straight, bring the low sector back sooner when
      // running near cruise speed. Keep the normal dwell while looking
      // ahead and keep the blind-time speed cap below. Allow room to
      // shed the extra rate before any change in the swept envelope.
      // On the opening straight the scanner can already see the lane
      // while the last part of the lift is still in progress. Continue
      // an established sweep through its blind sector only with room to
      // stop and with a recent view into the lane. This grants neither
      // a departure nor a raised-head acknowledgement.
      const bool lifting=g.connected && g.want_upright && g.joints.roll>1.40 &&
          g.joints.roll<kPi/2 && g.joints.droll>=-.05 && std::abs(g.joints.yaw)<.047 &&
          left_>5.2 && w_.clear(p)>kRadius+.18 && scene.blindTime(cmd.world,t)<.64;
      const bool returning=left_>3.65 && v.norm()>1.35 && cmd.world.norm()>1.3 &&
          v.dot(cmd.world)>.92*v.norm()*cmd.world.norm() && xy<.04 &&
          (g.raisedForView() || lifting) && !g.spinning && tracks.empty() &&
          w_.clear(p)>kRadius+.12 && std::abs(m.omega.z())>1.6;
      cmd.yaw_rate=scanRate(returning?5.55:4.25,returning);
      // Dwell over an imminent crossing while the path and vehicle are
      // both in view. A parked vehicle can start moving during this
      // exposure. Keep turning so the opposite side is still surveyed,
      // and revert immediately on a stale track or an obscured path.
      if(left_>3.30 && !looking && !tracks.empty() && xy<.045 && g.raisedForView() &&
         !g.spinning && cmd.world.norm()>.50 && scene.blindTime(cmd.world,t)<.28){
        const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
        const V2 look=Eigen::Rotation2Dd(.11*m.omega.z())*low.normalized();
        if(look.dot(cmd.world)>.25*cmd.world.norm()){
          for(const auto& o:tracks){
            if(o.hits<3 || o.unseen || o.surface() || t-o.stamp>.26) continue;
            const V2 r=o.position(t)-p;
            if(r.squaredNorm()>5.5 || look.dot(r)<.60*r.norm()) continue;
            // A new detour command has not changed our momentum yet.
            // Check both the measured and the turning approaches.
            const auto closing=[&](const V2& relative){
              const double horizon=std::clamp(-r.dot(relative)/
                                             std::max(.01,relative.squaredNorm()),0.,1.15);
              return (r+horizon*relative).norm()<kRadius+o.radius+.38;
            };
            if(!closing(o.v-v) && !closing(o.v-.5*(v+cmd.world))) continue;
            const double rate=o.v.squaredNorm()>.055?.95:1.25;
            cmd.yaw_rate=std::copysign(std::min(rate,std::abs(cmd.yaw_rate)),cmd.yaw_rate);
          }
        }
      }
      // Finish the final revolution during deceleration instead of
      // arriving at a standstill with up to half a turn still to go.
      // Only shorten the rotation when its swept envelope is available.
      if(left_<2.85 && v.norm()>.70){
        const double sense=std::copysign(1.,spin_rate_);
        const double horizon=std::clamp(left_/std::max(1.55,v.norm())+.085,.34,1.22);
        const double rem=sense*wrap(heading_-m.base.heading());
        const double forward=rem<-.21?rem+2*kPi:rem;
        if(forward<.32 || forward>3.25*horizon+.22){
          cmd.yaw_rate=0;
        } else {
          cmd.yaw_rate=sense*std::clamp(forward/horizon,1.35,3.25);
        }
      }
    }
    // With almost four metres left at cruise speed a reversal can already
    // require most of the remaining travel time. Capture the final yaw
    // on an observed straight while translation is still at speed. Check
    // the swept disk through the entire stop, not just the current cell.
    if(!transit_ && !plan_.approach && !plan_.yielding && !near_walls_ && !limited_spin_ &&
       !looking && !landing && !grade_approach && xy<.040 && tracks.empty() &&
       g.raisedForView() && !g.spinning && v.norm()>1.30 && cmd.world.norm()>1.10 &&
       left_>1.22 && left_<std::min(3.85,1.32*v.norm()) &&
       (left_<2.2 || scene.blindTime(cmd.world,t)<.32)){
      const V2 chord=goal_->p-p;
      const double distance=chord.norm();
      if(std::abs(distance-left_)<.06 && chord.dot(v)>.994*distance*v.norm() &&
         chord.dot(cmd.world)>.994*distance*cmd.world.norm() &&
         std::all_of(plan_.points.begin()+cursor_,plan_.points.end(),[&](const auto& point){
           const int j=w_.cell(point.p);
           return j>=0 && w_.terrain[j].slope<.045 && w_.clearance[j]>kRadius+.075;
         }) && planner_.spinSegment(p,goal_->p+.07*chord.normalized())){
        const double hold=6.8*yaw_error-.42*m.omega.z();
        cmd.yaw_rate=ArrivalTurn::rate(yaw_error,m.omega.z(),hold);
      }
    }
    // At a rear-facing stop, turning to the requested heading several
    // metres early leaves the braking approach in the lidar's blind sector.
    // Capture an observed lane first. Keep enough time to finish the
    // turn before braking to rest, checking the swept disk along the
    // remaining curve. A fast half turn needs about 0.9 s at 4.2 rad/s
    // after allowing for the finite yaw response.
    if(cfg_.sweep && cruise && !limited_spin_ && !looking && !landing &&
       !plan_.yielding && !plan_.approach && !plan_.lane && !transit_ &&
       left_>1.25 && left_<5.10 && v.norm()>1.25 && cmd.world.norm()>1.15 &&
       xy<.035 && tracks.empty() && g.raisedForView() && !g.spinning &&
       std::abs(wrap(g.joints.yaw))<.06 && v.dot(cmd.world)>.90*v.norm()*cmd.world.norm()){
      const auto& points=plan_.points;
      const auto last=std::lower_bound(points.begin()+cursor_,points.end(),points.back().s-.75,
                                       [](const Waypoint& wp,double s){return wp.s<s;});
      const V2 final=goal_->p-last->p;
      const V2 parked_view(-std::sin(heading_),std::cos(heading_));
      const double reserve=std::clamp(.94*v.norm()+.13,2.08,2.75);
      const bool braking=left_<=reserve;
      const double error=wrap(std::atan2(-cmd.world.x(),cmd.world.y())-m.base.heading());
      const bool observed=scene.blindTime(cmd.world,t)<.32 &&
                          std::abs(wrap(error-.10*m.omega.z()))<1.05;
      if((braking || observed) && final.norm()>.38 && parked_view.dot(final)<-.57*final.norm() &&
         planner_.pivotClear(goal_->p) && planner_.spinSegment(p,p+.26*v) &&
         std::all_of(points.begin()+cursor_,points.end(),[&](const Waypoint& wp){
           const int j=w_.cell(wp.p);
           return j>=0 && w_.terrain[j].slope<.045 && w_.clearance[j]>kRadius+.024 &&
                  planner_.spinClear(wp.p);
         })){
        const double aim=braking?yaw_error:error;
        cmd.yaw_rate=ArrivalTurn::rate(aim,m.omega.z(),7.*aim-.65*m.omega.z());
        capture_view=true;
      }
    }
    // On a short lateral transfer the next passage heading can already
    // point the scanner's low sector along the full approach. Brake the
    // turn as that sector comes into view, instead of sweeping past the
    // path and having to reverse while the chassis is accelerating.
    const double lateral_yaw=wrap(heading_-m.base.heading());
    const bool lateral_link=transit_ && !transit_->upright() && cruise && !limited_spin_ &&
        left_<3.50 && !plan_.yielding && g.raisedForView() && !g.spinning &&
        tracks.empty() && xy<.045 && cmd.world.norm()>.2 &&
        V2(-std::sin(heading_),std::cos(heading_)).dot(cmd.world)>.93*cmd.world.norm();
    if(lateral_link && !looking && scene.departureAge(cmd.world,t)<.36 &&
       std::abs(wrap(lateral_yaw-.115*m.omega.z()))<.52)
      cmd.yaw_rate=ArrivalTurn::rate(lateral_yaw,m.omega.z(),6.8*lateral_yaw-.42*m.omega.z());
    // An oblique, straight approach can keep the path in the low
    // sector all the way to the staging point. End the last sweep
    // there instead of adding a turn and reversing under braking.
    // Recheck the measured view on every tick, even after capture.
    if(transit_ && !transit_->upright() && cruise && !limited_spin_ && !looking &&
       !plan_.yielding && !lateral_link && left_<4.35 && v.norm()>1.25 &&
       g.raisedForView() && !g.spinning && tracks.empty() && xy<.040 &&
       cmd.world.norm()>1.10 && std::abs(wrap(lateral_yaw-.115*m.omega.z()))<1.52 &&
       V2(-std::sin(heading_),std::cos(heading_)).dot(cmd.world)>.61*cmd.world.norm() &&
       scene.blindTime(cmd.world,t)<.28){
      const V2 toward=transit_->entry-p;
      if(toward.dot(cmd.world)>.99*toward.norm()*cmd.world.norm() &&
         std::abs(toward.norm()-left_)<.06 && planner_.spinSegment(p,transit_->entry)){
        const double hold=6.8*lateral_yaw-.42*m.omega.z();
        cmd.yaw_rate=std::clamp(ArrivalTurn::rate(lateral_yaw,m.omega.z(),hold),-3.1,3.1);
      }
    }
    if(cfg_.sweep && cruise && !limited_spin_ && !looking && !landing && !grade_approach &&
       !plan_.yielding && !plan_.approach && !transit_ && !tracks.empty() &&
       // Steering the sensor sector does not require a motionless yaw
       // joint. Requiring it while the chassis turns alternates between
       // the survey and arrival commands on successive control ticks.
       xy<.04 && g.raisedForView() && !g.spinning && std::abs(wrap(g.joints.yaw))<.06 &&
       destination>=0 && w_.terrain[destination].slope<.045 &&
       planner_.spinClear(goal_->p)){
      if(auto rate=ParkingView::rate(m,*goal_,tracks,t,left_))
        cmd.yaw_rate=*rate;
    }
    // Face the low scanner sector into a long, tight exit. It cannot
    // complete a revolution safely once it reaches the edge of the lane.
    const auto& lane=plan_.lane;
    // On entry, face the door while the whole turning disk still fits
    // on the open floor. A higher aisle speed needs a fresh low scan
    // and the measured axial pose to remain inside the checked strip.
    if(lane && lane->incoming && transit_ && left_<lane->length+2.20 && !looking){
      const double angle=wrap(heading_-m.base.heading());
      const double residual=wrap(angle-.12*m.omega.z());
      const V2 n=normal(lane->axis);
      const bool upright=g.raisedForView() && !g.spinning && xy<.038;
      // A fast approach can reach the narrow strip before the low
      // sector has made its last turn. Continue an established sweep
      // towards the entrance while still on the open approach. Retain
      // the independent speed, visibility and footprint checks below.
      // A sweep away from the required heading can add another half
      // turn in the narrow strip. Brake that sweep when the low sector
      // already covers the approach. Keep this condition through zero
      // rate, until the established turn takes over. A fast sweep whose
      // stopping arc would pass the opposite heading must continue.
      const bool approaching=angle*m.omega.z()>0. && std::abs(m.omega.z())>1.55;
      const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
      const bool reversing=angle*m.omega.z()<0. && std::abs(m.omega.z())>1.55;
      const bool facing=(reversing || t<sweep_brake_until_) && std::abs(angle)>.95 &&
          std::abs(angle-.24*m.omega.z())<2.70 &&
          low.dot(cmd.world)>.72*low.norm()*cmd.world.norm() &&
          scene.departureAge(cmd.world,t)<.28;
      const bool early=upright && tracks.empty() && current_room && !plan_.yielding &&
          left_>lane->length+.88 && std::abs(residual)<2.30 &&
          (approaching || facing) && v.norm()>1.80 &&
          v.dot(cmd.world)>.94*v.norm()*cmd.world.norm() &&
          scene.blindTime(cmd.world,t)<.26 && w_.clear(p)>kRadius+.10 &&
          std::abs(g.joints.yaw)<.055 && planner_.spinSegment(p,p+.34*v);
      if(!early || !facing) sweep_brake_until_=-1.;
      else if(reversing) sweep_brake_until_=t+.28;
      if(upright && tracks.empty() && (current_room || std::abs(angle)<.16) &&
         (early || std::abs(residual)<1.22 || left_<lane->length+1.25)){
        limited_spin_=true;hold_travel_heading=true;
        travel_heading_=heading_;cmd.yaw_rate=0.;
        if(current_room && std::abs(angle)>.14 && left_>lane->length+.30){
          const double limit=early?4.2:3.6;
          const double turn=ArrivalTurn::rate(angle,m.omega.z(),8.*angle-.72*m.omega.z());
          cmd.yaw_rate=std::clamp(turn,-limit,limit);
        }
      }
      if(left_<lane->length+.54){
        const double ahead=std::min(left_,.24*v.norm()+v.squaredNorm()/(2.*cfg_.braking)+.10);
        const V2 end=p+ahead*cmd.world.normalized();
        if(!upright || !tracks.empty() || std::abs(angle)>.092 || std::abs(m.omega.z())>.62 ||
           std::abs(n.dot(v))>.40 || cmd.world.dot(lane->axis)<.965*cmd.world.norm() ||
           scene.blindTime(cmd.world,t)>.28 || !planner_.fixedHeading(p,end,m.base.heading()) ||
           !planner_.fixedHeading(p+.028*n,end+.028*n,heading_) ||
           !planner_.fixedHeading(p-.028*n,end-.028*n,heading_))
          cmd.world=bounded(cmd.world,std::max(.35,planner_.speed(w_.cell(p))));
      }
    }
    if(lane && !lane->incoming && plan_.points[cursor_].s<lane->length+.48 && !transit_){
      const double angle=wrap(lane->bearing()-m.base.heading());
      const V2 n=normal(lane->axis);
      const double error=(p-plan_.points.front().p).dot(n);
      const bool aligned=std::abs(angle)<.095 && std::abs(m.omega.z())<.62;
      const bool clear=tracks.empty() && g.raisedForView() && !g.spinning && xy<.038 &&
                       !near_walls_ && !grade_turn_;
      // At a stationary exit the wall can occlude one flank of the
      // departure cone. Try short, visible translations at a shallow
      // angle into the available space. Both sides of the actual
      // command must pass the usual recent-return test below.
      if(clear && v.norm()<.19 && (current_room || aligned) && std::abs(angle)<.64 &&
         plan_.points[cursor_].s<.025 && scene.departureAge(cmd.world,t)>.45){
        for(double sign:{-1.,1.}){
          const V2 probe=Eigen::Rotation2Dd(sign*.055)*lane->axis;
          if(scene.departureAge(probe,t)<.31 &&
             planner_.laneCapture(p,p+.19*v+.12*probe,angle,m.omega.z()) &&
             planner_.fixedHeading(p,p+.22*probe,lane->bearing())){
            cmd.world=.64*probe;
            break;
          }
        }
      }
      if(clear && ((view_wait_<0. && v.norm()>=.19) || scene.departureAge(cmd.world,t)<=.45) &&
         (aligned || (current_room && std::abs(angle)<.68)) &&
         scene.blindTime(cmd.world,t)<.31){
        limited_spin_=true;hold_travel_heading=true;
        travel_heading_=lane->bearing();cmd.yaw_rate=0.;
      }
      // The raised speed applies only while the fixed axial envelope
      // remains inside the measured lane during response and braking.
      const double stop=.24*v.norm()+v.squaredNorm()/(2.*cfg_.braking)+.11;
      const V2 end=p+stop*cmd.world.normalized();
      if(!clear || !aligned || std::abs(error)>.028 || std::abs(n.dot(v))>.19 ||
         scene.blindTime(cmd.world,t)>.28 || cmd.world.dot(lane->axis)<.982*cmd.world.norm() ||
         !planner_.fixedHeading(p,end,m.base.heading()) ||
         !planner_.fixedHeading(p+.028*n,end+.028*n,lane->bearing()) ||
         !planner_.fixedHeading(p-.028*n,end-.028*n,lane->bearing())){
        const double ordinary=std::max(.35,planner_.speed(w_.cell(p)));
        cmd.world=bounded(cmd.world,aligned?ordinary:.58);
      }
    }
    // A different nearest path sample can reduce the reported distance
    // while the chassis is stationary. Keep a pending check in force
    // across that boundary, and retire it on a genuine short replan.
    const bool need_view=(left_>.55 && (cruise || !transit_)) ||
                         ((view_wait_>=0. || t-last_look_<1.60) && left_>.30);
    if(!need_view || cmd.world.norm()<=.2) view_wait_=-1.;
    if(cfg_.sweep && need_view && cmd.world.norm()>.2) {
      const double blind=scene.blindTime(cmd.world,t);
      // Record the actual sector tested before limiting the command,
      // even if braking or an exposure hold subsequently changes it.
      if(blind>=0. && blind<=t) view_age_=blind;
      if((v.norm()<.19 || view_wait_>=0) && scene.departureAge(cmd.world,t)>.45) {
        // During a turret sweep the newly visible shoulder may provide a
        // safe place for chassis rotation well before a full revolution.
        // LOOK ends the sweep. Require a fresh view for the short move even
        // while the yaw servo is returning home.
        if(!current_room && !planner_.spinClear(p) && !near_walls_ && g.raisedForView() &&
           v.norm()<.08 && std::abs(m.omega.z())<.09 && t-last_look_>3.){
          if(auto candidate=viewpoint(m,scene,cmd.world,t)){
            turn_point_=*candidate;last_look_=t;
            set(Phase::look,t);limited_spin_=true;
            last_.setZero();return Command{};
          }
        }
        if(view_wait_<0){
          view_wait_=t;hold_point_=p;
          // The horizontal projection of the tilted scanner's +Z points
          // toward its low-elevation sector. At rest turn the shorter way
          // into the requested bearing, then keep that sign while moving.
          // Only fresh observations may release the departure interlock.
          if(!limited_spin_ && std::abs(m.omega.z())>.45){
            spin_rate_=std::copysign(cfg_.spin_rate,m.omega.z());
          } else if(!limited_spin_ && !g.spinning && std::abs(m.omega.z())<.28){
            const V3 up=m.sensor.q*V3::UnitZ();
            const double cross=up.x()*cmd.world.y()-up.y()*cmd.world.x();
            if(std::abs(cross)>.005*cmd.world.norm())
              spin_rate_=std::copysign(std::abs(cfg_.spin_rate),cross);
          }
        }
        if(t-view_wait_>5.) return stop("VIEW_TIMEOUT");
        // No forward travel was requested. A stall needs a continuous
        // interval with translation commanded and no measured progress.
        stalled_=-1;
        detail_="WAIT_VIEW";
        // LOOK can coast a few centimetres along a rail. Recheck the
        // actual turning disk, its neighbours and the braking chord before
        // resorting to an independent sweep with a long homing transient.
        const double landing_error=(p-turn_point_).norm();
        const bool centred_view=!transit_ && current_room && t-last_look_<2.6 &&
            w_.clear(p)<=kRadius+.035 && v.norm()<.08 &&
            (landing_error<.012 || (landing_error<.035 && xy<.045 &&
              tracks.empty() && g.raisedForView() && !g.spinning && planner_.tightPivot(p) &&
              planner_.spinSegment(p,p+.22*v)));
        if(!limited_spin_ && (cruise || (!transit_ && w_.clear(p)>kRadius+.035) || centred_view)){
          cmd.yaw_rate=centred_view?spin_rate_:scanRate(3.65);
          if(lane && !lane->incoming && centred_view && t-view_wait_<.68 && tracks.empty() && xy<.032 &&
             planner_.spinSegment(p,p+.22*v) &&
             g.raisedForView() && !g.spinning)
            cmd.yaw_rate=std::copysign(std::min(4.20,1.72*std::abs(spin_rate_)),spin_rate_);
          // At rest there is no reason to dwell in a sector that has
          // not yet covered both approaches. Keep the exposure interlock.
          if(!centred_view && g.raisedForView() && !g.spinning && tracks.empty() && xy<.045 &&
             v.norm()<.19 && t-view_wait_<.70)
            cmd.yaw_rate=std::copysign(std::min(4.2,1.72*std::abs(spin_rate_)),spin_rate_);
          // A stationary reversal can spend most of a second bringing the
          // low sector back. Accelerate only an established chassis turn
          // with ample sweep room, then recover the normal observation rate
          // before the sector arrives. Do not alter either departure check.
          if(!centred_view && (!lane || lane->incoming) && g.raisedForView() && !g.spinning &&
             std::abs(g.joints.yaw)<.055 && tracks.empty() && xy<.034 &&
             v.norm()<.07 && left_>3.50 && t-view_wait_<.62 &&
             std::copysign(1.,spin_rate_)*m.omega.z()>1.0 &&
             w_.clear(p)>kRadius+.12 && planner_.tightPivot(p) &&
             planner_.tightPivot(p+.22*v)){
            const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
            const V2 aim=Eigen::Rotation2Dd(.10*m.omega.z())*low;
            const double side=aim.x()*cmd.world.y()-aim.y()*cmd.world.x();
            if(side*spin_rate_>0. && aim.dot(cmd.world)<.42*aim.norm()*cmd.world.norm())
              cmd.yaw_rate=std::copysign(std::min(5.55,2.32*std::abs(spin_rate_)),spin_rate_);
          }
          // The opening manoeuvre can begin while the head completes
          // its initial lift. Turn on a clear, level pad without driving.
          // Only an actual low scan can release the translation interlock.
          if(!centred_view && t-view_wait_<.60 && g.want_upright && !g.spinning &&
             g.joints.roll>.96 && g.joints.roll<kPi/2 && g.joints.droll>-.05 &&
             tracks.empty() && xy<.035 && v.norm()<.07 && left_>3.5 &&
             w_.clear(p)>kRadius+.065 && std::abs(wrap(g.joints.yaw))<.06 &&
             planner_.tightPivot(p) && planner_.tightPivot(p+.20*v))
            cmd.yaw_rate=std::copysign(std::min(4.2,1.72*std::abs(spin_rate_)),spin_rate_);
          // During a fast stationary sweep the chassis can turn another
          // 30 degrees before the next low scan. Start braking on the
          // gyro, but still require the actual exposure before departure.
          if(lateral_link && t-view_wait_<.70 && std::abs(m.omega.z())>1.6 &&
             lateral_yaw*m.omega.z()>0. && std::abs(lateral_yaw)<.82)
            cmd.yaw_rate=ArrivalTurn::rate(lateral_yaw,m.omega.z(),cmd.yaw_rate);
        }
        // Brake the sweep just before the low sector reaches the aisle.
        // If no fresh observation arrives, continue the stationary sweep.
        if(lane && !lane->incoming && !limited_spin_ && t-view_wait_<.68 && current_room &&
           tracks.empty() && g.raisedForView() && !g.spinning && xy<.032){
          const double aim=wrap(lane->bearing()-m.base.heading());
          if(std::abs(aim)<.78 && aim*m.omega.z()>0.)
            cmd.yaw_rate=std::clamp(8.4*aim-.80*m.omega.z(),-3.4,3.4);
        }
        cmd.world=regulate(m,centred_view?turn_point_:hold_point_,.18);
        if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
        last_=cmd.world;spin_command_=cmd.yaw_rate;return cmd;
      }
      view_wait_=-1;
      if(blind>.72) cmd.world=bounded(cmd.world,std::max(.48,1.65-1.1*(blind-.72)));
      if(detail_=="WAIT_VIEW") detail_.clear();
    }
    if(!plan_.yielding && transit_ && (transit_->entry-p).norm()<.205){
      if(!transit_->upright() && cfg_.axis_fallback && spin_.state()==SpinMonitor::State::no_response){
        const double delta=wrap(m.base.heading()-heading_);
        const double turn=std::round(delta/(kPi/2))*(kPi/2);
        heading_=wrap(heading_+turn);
        axis_=std::abs(turn)>1.;
      }
      set(transit_->upright()?Phase::orient:Phase::align,t);
    }
    if(!plan_.yielding && !transit_ && plan_.approach && (p-*plan_.approach).norm()<.15){
      beginDock(*plan_.approach);
      cmd={};
    }
    // Wheel contact at the change of grade can briefly kick the gyro.
    // While a complete swept disk still fits along the response chord,
    // correct a small impulse in motion. Require the same heading checks
    // at the destination and restore the normal turn guard near the wall.
    const bool graded_shock=grade_approach && current_room && left_<.72 && final_error>.40 &&
        std::abs(yaw_error)<.085 && std::abs(yaw_error-.10*m.omega.z())<.15 &&
        std::abs(m.omega.z())<1.25 && planner_.spinSegment(p,p+.26*v);
    if(!plan_.yielding && !transit_ && !plan_.approach && left_<.72 &&
       (w_.clear(goal_->p)<kRadius+.055 || !planner_.pivotClear(goal_->p)) &&
       (std::abs(yaw_error)>.16 || (std::abs(m.omega.z())>.45 && !graded_shock) ||
        !planner_.poseClear(goal_->p,m.base.heading()) ||
        (final_error<.15 && !planner_.fixedHeading(p,goal_->p,goal_->yaw)))){
      if(auto pivot=planner_.turningPoint(p,goal_->p,m.base.heading(),goal_->yaw)){
        turn_point_=*pivot;at_turn_point_=false;
        heading_=m.base.heading();set(Phase::turn,t);
      } else if(auto elbow=planner_.cornerPivot(p,goal_->p,m.base.heading(),goal_->yaw)){
        beginDock(*elbow);
        cmd={};
      } else if(!current_room || final_error<.15){
        // Keep the travel heading through the narrow approach. If the
        // last straight chord still offers no safe place to turn, stop
        // and reconsider the approach before committing to the pose.
        if(final_error<.15){
          set(Phase::wait,t);detail_="TURN_CLEARANCE";last_.setZero();return {};
        }
        hold_travel_heading=true;
        cmd.yaw_rate=0.;
      }
    }
    if(phase_==Phase::drive && !transit_ && !plan_.yielding && !plan_.approach &&
       final_error<.15) set(Phase::settle,t);
  }
  if(phase_==Phase::turn){
    cmd.yaw_rate=0;
    cmd.world=regulate(m,turn_point_,1.0,5.);
    const double error=(p-turn_point_).norm();
    left_=error+(turn_point_-goal_->p).norm();
    const bool roomy=w_.clear(p)>kRadius+.025;
    const bool centred=roomy ? error<.05 : error<.008 && v.norm()<.045;
    if(centred && roomToSpin()){
      at_turn_point_=true;heading_=goal_->yaw;
    } else if(at_turn_point_ && (!roomToSpin() || error>(roomy?.065:.012))){
      at_turn_point_=false;
      heading_=m.base.heading();
    }
    if(at_turn_point_ && error<.065 && std::abs(wrap(goal_->yaw-m.base.heading()))<.048 &&
       std::abs(m.omega.z())<.16 && planner_.fixedHeading(p,goal_->p,goal_->yaw) &&
       planner_.fixedHeading(p,goal_->p,m.base.heading())){
      set(Phase::settle,t);
    } else if(t-entered_>5.0) return stop("TURN_BLOCKED");
  }
  if(transit_ && (phase_==Phase::orient || phase_==Phase::narrow)){
    const V2 dir=transit_->dir(),side=normal(dir);
    const double error=wrap(heading_-m.base.heading());
    lateral_=(p-transit_->entry).dot(side);
    left_=(transit_->exit-p).dot(dir);
    const bool visible=scene.blindTime(dir,t)<.32;
    const bool upright=g.raisedForView() && !g.spinning;
    cmd=Command{};
    if(!g.want_upright) {request(true);last_.setZero();return cmd;}
    detail_.clear();interlock_.clear();
    if(phase_==Phase::orient){
      const bool pivot=roomToSpin();
      const bool clear=scene.departureAge(dir,t)<.36;
      cmd.world=regulate(m,transit_->entry,.55,5.2);
      if(pivot) cmd.yaw_rate=std::clamp(9.*error-.78*m.omega.z(),-2.6,2.6);
      if(!clear) detail_="WAIT_VIEW";
      if(stable(pivot && upright && g.ready(true) && clear && visible &&
                (p-transit_->entry).norm()<.012 && std::abs(error)<.020 &&
                v.norm()<.042 && std::abs(m.omega.z())<.08,.08)){
        set(Phase::narrow,t);cmd.world.setZero();cmd.yaw_rate=0.;
      } else if(t-entered_>4. && !pivot){
        set(Phase::plan,t);cmd.world.setZero();
      }
    } else {
      // A small yaw error can move a corner by R*angle even when the
      // centre follows the line perfectly. Reserve the stopping drift
      // too. Once committed, never spin, fold or replan in the throat.
      const double lateral_rate=v.dot(side);
      const double angle=std::max(std::abs(error),std::abs(error-.09*m.omega.z()));
      slack_=transit_->margin-kRadius*angle-
             std::max(std::abs(lateral_),std::abs(lateral_+.14*lateral_rate));
      cmd.yaw_rate=std::clamp(14.*error-1.05*m.omega.z(),-.54,.54);
      if(!visible || !upright || slack_<.005){
        interlock_=!upright?"UPRIGHT":(!visible?"VIEW":"ENVELOPE");
        cmd.yaw_rate=0.;
      } else {
        const double speed=std::clamp(5.7*left_-.48*v.dot(dir),-.12,.72);
        cmd.world=speed*dir+std::clamp(-7.4*lateral_-.62*lateral_rate,-.14,.14)*side;
      }
      if(stable(upright && roomToSpin() && (p-transit_->exit).norm()<.015 &&
                v.norm()<.044 && std::abs(m.omega.z())<.10,.08)){
        transit_.reset();set(Phase::plan,t);cmd.world.setZero();cmd.yaw_rate=0.;
      }
    }
    if(risk(m,cmd.world,tracks,t)){
      ++brakes;
      cmd.world.setZero();cmd.yaw_rate=0.;detail_="PREDICTED_COLLISION";
      if(phase_==Phase::orient) set(Phase::wait,t);
    }
    last_=cmd.world;
    return cmd;
  }
  if(transit_ && (phase_==Phase::align || phase_==Phase::fold || phase_==Phase::cross)){
    const auto& gate=w_.gates[transit_->gate];
    const auto& obs=scene.opening(transit_->gate);
    const auto n=normal(gate.axis);
    centre(m,obs,gate,dt);
    const double angle=wrap(heading_-m.base.heading());
    const V2 staging=transit_->entry+n*offset_;
    const double direction=transit_->dir().dot(gate.axis);
    const double progress=(p-gate.center).dot(transit_->dir());
    const bool outside=-progress>gate.extent(-direction)+kRadius+.055;
    slack_=gate.width*.5-std::abs(lateral_)-axialSupport(angle);
    // In the optional square-body diagnostic the residual angle can be a
    // little larger, but it must still satisfy the full projected-width test.
    const double yaw_limit=axis_?.045:.026;
    // A low return under the beam needs to persist across scans. Preserve
    // latching during folding, when the scanner may see only the rear wall.
    const bool low=obs.roof>=30 && obs.clearance<kFolded-.009 && t-obs.t<.34;
    if(low && blocked_since_<0) blocked_since_=t;
    if(!low) blocked_since_=-1;
    if(blocked_since_>=0 && t-blocked_since_>.35) return stop("LOW_CLEARANCE");
    const bool walls=last_wall_>0. && m.t-last_wall_<.38 && obs.recent(m.t);
    const bool aligned=outside && walls && !low && std::abs(lateral_)<.010 && std::abs(angle)<yaw_limit && slack_>.012 &&
                       (staging-p).norm()<.05 && std::abs(m.omega.z())<.055;
    cmd.world=V2::Zero();
    if(phase_==Phase::align){
      cmd.world=regulate(m,staging,.45,5.0);
      // A sideways approach can lose almost all lateral speed with
      // 10-15 mm still to go. Keep authority in the measured wall
      // normal, independently of small fore/aft velocity on a ramp.
      // At breakaway, a noisy 9-11 mm estimate used to alternate
      // between driving and stopping. Let a correction already under
      // way reach the inner band, but only for one more exposure.
      const double rate=v.dot(n);
      const double error=std::abs(lateral_);
      const double prior_bias=side_brake_.bias;
      const double resistance=side_brake_.update(dt,lateral_,rate,last_.dot(n),
          walls && outside && !low && xy<.060 && std::abs(angle)<.14 &&
          t-entered_<.85 && tracks.empty());
      const bool fine=walls && outside && !low && std::abs(angle)<.045 &&
                      error<.026 && std::abs(rate)<.045 && v.norm()<.11;
      if(!fine || error<.006 || last_.dot(n)*lateral_>=0.) centre_until_=-1.;
      // After braking across the lane the velocity servo can still
      // pull the chassis back towards the arrival side. Build a small
      // breakaway bias only while the wall error has not closed and a
      // sustained correction has produced almost no measured motion.
      // Discard it before coasting, on a sign change or on loss of view.
      if(fine && error>=.010 && std::abs(rate)<.032 &&
         last_.dot(n)*std::copysign(1.,lateral_)<=-.078)
        centre_load_=std::min(.075,centre_load_+.50*dt);
      else centre_load_=0.;
      if(fine && error>=.010) centre_until_=t+.12;
      const bool centring=t<centre_until_;
      if(walls && outside && !low && std::abs(angle)<.075 &&
         (error>=.010 || centring) && error<.12){
        double side=-6.9*lateral_-.55*rate;
        if(side*lateral_<0. && error<.085) side-=resistance;
        if(fine){
          side=std::copysign(std::max(.108+centre_load_,std::abs(side)),-lateral_);
        }
        cmd.world=bounded(cmd.world+n*(side-cmd.world.dot(n)),.45);
      }
      // Estimate residual effort from the deceleration on the approach.
      // Begin correcting before the measured wall error crosses zero.
      // Do not repower an unpowered stop or override a fine adjustment.
      const bool braking=walls && outside && !low && xy<.045 && tracks.empty() &&
                         std::abs(angle)<.08 && t-entered_<.78 &&
                         g.raisedForView() && !g.spinning;
      const V2 load=stop_load_.update(dt,v,last_,braking);
      const bool axial=braking && !centring && aligned_rest_until_<0. && release_until_<0. &&
          std::abs(angle)<.025 && xy<.026 && v.dot(transit_->dir())>.045 &&
          (staging-p).norm()<.19 && transit_->grade_cost<.05 &&
          gate.extent(-direction)>1.15 && gate.face_spacing>=.77;
      // Do not trade lateral centring authority for a faster stop.
      // Check that even a passive coast remains outside the entire rail.
      const V2 coast=p+.18*v;
      if(axial && t-entered_<.55 && last_wall_>m.t-.24 && error<.012 &&
         std::abs(m.omega.z())<.10 && std::abs(rate)<.055 &&
         -direction*gate.along(coast)>gate.extent(-direction)+kRadius+.09 &&
         planner_.fixedHeading(p,coast,m.base.heading()))
        cmd.world=StopLoad::capture(cmd.world,staging-p,v,transit_->dir(),.45);
      const double transverse=stop_load_.railLoad(dt,up.head<2>().dot(n),lateral_,rate,load.dot(n),axial);
      if(braking && t-entered_<.70 && std::abs(angle)<.045 && error<.060 &&
         std::abs(rate)<.64 && xy<.034 && (staging-p).norm()<.092 &&
         last_.norm()<=.51 && v.norm()>.048 && release_until_<0. &&
         aligned_rest_until_<0. && !centring){
        const double change=StopLoad::lateralStep(cmd.world.dot(n),lateral_,rate,transverse);
        if(change!=0.) cmd.world=bounded(cmd.world+n*change,.45);
      }
      if(braking && t-entered_>.055 && t-entered_<.46 && xy<.034 &&
         std::abs(m.omega.z())<.125 && std::abs(v.dot(gate.axis))<.54 &&
         last_wall_>m.t-.24 && release_until_<0. && aligned_rest_until_<0. && !centring){
        const double trim=side_brake_.trim(lateral_,rate);
        if(trim!=0.) cmd.world=bounded(cmd.world+trim*n,.45);
      }
      // A downhill approach can leave sustained effort opposite the
      // incoming motion. Over a clear, level stopping area let the
      // drive release its integral once instead of repeatedly commanding
      // tiny changes in both directions. Keep watching the rails, the
      // swept stopping path and the actual speed during this pause.
      const bool release_room=walls && outside && !low && g.want_upright && !g.spinning &&
          tracks.empty() && xy<.045 && (staging-p).norm()<.060 && roomToSpin() &&
          std::abs(angle)<.041 && std::abs(m.omega.z())<.17 && v.norm()<.50 &&
          -progress>gate.extent(-direction)+kRadius+.14 &&
          planner_.spinSegment(p,p+.16*v+.060*n) &&
          planner_.spinSegment(p,p+.16*v-.060*n);
      // At a lateral speed of 0.35 m/s a control tick spans 7 mm. Do
      // not miss the release solely because the observed offset changed
      // sign on this tick. Never use a prior bias to command motion.
      if(release_until_<0. && release_room && error<.008 && std::abs(angle)<.028 &&
         std::abs(v.dot(gate.axis))<.075 && std::abs(rate)>.22 &&
         rate*prior_bias<-.019 && rate*last_.dot(n)>.085 && lateral_*rate>=0.)
        release_until_=t+.56;
      if(release_until_<0. && release_room && std::abs(resistance)>.064 &&
         lateral_*rate<=0. && std::abs(v.dot(gate.axis))<.125){
        const double stop=SideBrake::coast(lateral_,rate,resistance);
        // A strong brake can otherwise pull the chassis several cm back
        // from the centre after power is released. Approach the release
        // point under a bounded lateral command and let the brake finish
        // the correction while fully outside the protected passage.
        if(error<.018 && std::abs(angle)<.028 && std::abs(v.dot(gate.axis))<.075 &&
           (v.norm()<.19 || std::abs(stop)<.005))
          release_until_=t+.56;
        else if(std::abs(resistance)>.085 && std::abs(rate)>.17 &&
                stop*lateral_>0. && std::abs(stop)>.005){
          const double side=-std::copysign(.45,lateral_);
          cmd.world=bounded(cmd.world+n*(side-cmd.world.dot(n)),.45);
        }
      }
      if(!release_room && release_until_>t) release_until_=0.;
      // When the watchdog has just unloaded the drive, do not kick it
      // back into motion while the remaining speed is still decaying.
      const bool coasting=release_until_>0. && t-release_until_<.24 && release_room &&
                          aligned && v.norm()<.09;
      const bool releasing=release_until_>t || coasting;
      if(releasing){
        detail_="ALIGN_BRAKE";
        cmd.world.setZero();cmd.rest=true;centre_until_=-1.;
      } else if(detail_=="ALIGN_BRAKE") detail_.clear();
      if(!restaged_ && g.want_upright && outside && t-entered_>1.65 &&
         std::abs(angle)>=yaw_limit && std::abs(angle)<.16 &&
         std::abs(m.omega.z())<.12 && v.norm()<.09){
        // A wheel can stop against the lip at the end of a grade. Seek a
        // second parking position farther outside, preserving lane heading.
        const V2 delta=-.12*transit_->dir();
        if(planner_.segment(p,staging+delta)){
          transit_->entry+=delta;restaged_=true;still_=-1;
          turn_bias_=0.;
          detail_="RESTAGE";
          cmd.world=regulate(m,staging+delta,.28,5.);
        }
      }
      // Observe a real, unpowered stop instead of certifying a stationary
      // instant with a residual lateral command at the start of folding.
      const bool stopped=aligned && (!centring || releasing) && v.norm()<.041;
      // A single noisy tick can be enough to repower the drive, reset
      // its release timer and recreate the drift. Keep an existing stop
      // on a small speed rebound, but restart the entire fold dwell.
      // Discard the latch immediately if the observed alignment is lost.
      const bool holding=aligned && !centring && g.want_upright && !g.spinning &&
          tracks.empty() && xy<.045 && v.norm()<.068 &&
          (staging-p-.16*v).norm()<.050 &&
          planner_.fixedHeading(p,p+.16*v,m.base.heading());
      if(!holding) aligned_rest_until_=-1.;
      else if(stopped && aligned_rest_until_<0.) aligned_rest_until_=t+.56;
      if(stopped || t<aligned_rest_until_){cmd.world.setZero();cmd.rest=true;}
      if(stable(stopped,.16)) {
        cmd.world.setZero(); cmd.rest=true; set(Phase::fold,t); request(false);
      } else if(t-entered_>1.5 && std::abs(angle)>=yaw_limit &&
                spin_.state()==SpinMonitor::State::no_response){
        return stop("HEADING_UNREACHABLE");
      } else if(t-entered_>(restaged_?4.25:3.5)){
        avoid_=transit_->gate;transit_.reset();set(Phase::plan,t);detail_="ALIGN_TIMEOUT";
      }
    } else if(phase_==Phase::fold){
      cmd.rest=true;
      if(g.ack_t<entered_ || g.ack_up || g.want_upright) request(false);
      const bool homing=g.ack_t>=entered_ && !g.ack_up && g.ready(false) && g.locked() &&
                        std::abs(wrap(g.joints.yaw))<.012;
      if(t-entered_>(homing?12.5:9.)) return stop("FOLD_TIMEOUT");
      // Even with a zero reference the drive servo can slide by a few
      // millimetres during folding. Stay in the protected phase. Only
      // the current handshake and physical lock permit any correction,
      // and loss of either withdraws it on the next control tick.
      if(detail_=="FOLD_TRIM") detail_.clear();
      if(!aligned && homing && walls && !low && std::abs(angle)<.15){
        const V2 dir=transit_->dir();
        const double longitudinal=(staging-p).dot(dir);
        if(std::abs(lateral_)>=.010 && outside){
          double change=-6.*lateral_-.60*v.dot(n);
          if(std::abs(v.dot(n))<.022 && std::abs(lateral_)<.025)
            change=-std::copysign(std::max(.085,std::abs(change)),lateral_);
          cmd.world=std::clamp(change,-.17,.17)*n;
        }
        // Recover the outside staging position before anything else.
        // A forward correction is permitted only with braking room.
        if(!outside || std::abs(longitudinal)>.032){
          const double room=-progress-gate.extent(-direction)-kRadius-.055;
          const double forward=std::clamp((room-.015)*3.,0.,.12);
          cmd.world+=std::clamp(4.5*longitudinal-.55*v.dot(dir),-.15,forward)*dir;
        }
        if(outside && std::abs(angle)>.015 && std::abs(m.omega.z())<.22)
          cmd.yaw_rate=std::clamp(9.*angle-.78*m.omega.z(),-.60,.60);
        if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
        if(!roomToSpin()) cmd.yaw_rate=0;
        cmd.rest=cmd.world.isZero() && cmd.yaw_rate==0;
        if(!cmd.rest) detail_="FOLD_TRIM";
      }
      if(stable(homing && std::abs(wrap(g.joints.yaw))<.006 &&
                aligned && v.norm()<.041,.12)){
        // The folded yaw servo can retain a small integral offset after
        // homing. Budget this against the measured 25 mrad joint limit,
        // independently of the lateral and chassis heading constraints.
        fold_bias_=std::abs(wrap(g.joints.yaw));
        set(Phase::cross,t);
      }
    } else {
      // A front wheel hitting the toe of a grade produces a short yaw-rate
      // impulse. Bound the predicted heading and silhouette, rather than
      // latching the brake on one gyro sample while still well centred.
      const double forecast=angle-.035*m.omega.z();
      double predicted_slack=gate.width*.5-axialSupport(forecast)-
          std::abs(lateral_+.035*v.dot(n));
      // Once the whole swept disk has left the rail its end is also
      // a separating axis. Only use this axis during a checked shift
      // to a mapped, free shoulder. Keep the lateral interlock up to
      // and through the wall, including the short velocity forecast.
      const double rear=progress-gate.extent(direction)-kRadius;
      const double forward=v.dot(transit_->dir());
      if(exit_pivot_ && rear>.105 && rear+.16*std::min(0.,forward)>.105 &&
         std::abs(lateral_)<.090 && tracks.empty() &&
         planner_.fixedHeading(p,*exit_pivot_,m.base.heading())){
        slack_=std::max(slack_,rear);
        predicted_slack=std::max(predicted_slack,rear+.035*forward);
      }
      if(!g.locked() || low || std::abs(angle)>.078 || std::abs(forecast)>.105 ||
         slack_<.009 || predicted_slack<.006){
        if(!correcting_) {
          correction_start_=t;
          interlock_=!g.locked()?"JOINT":low?"ROOF":std::abs(angle)>.078?"YAW":
                     std::abs(forecast)>.105?"YAW_RATE":slack_<.009?"WIDTH":"MOTION";
        }
        correcting_=true;still_=-1;
      }
      if(correcting_){
        if(t-correction_start_>3.5) return stop("PASSAGE_INTERLOCK");
        if(!g.locked() || low || std::abs(angle)>.32) {
          // Never move without a confirmed fold or into an unknown envelope.
          if(g.want_upright || g.spinning) request(false);
          last_.setZero();still_=-1;detail_="PASSAGE_INTERLOCK";
          return cmd;
        }
        if(!stable(std::abs(angle)<.025 && std::abs(m.omega.z())<.11 && slack_>.014,.08)){
          // The projected half-width decreases monotonically towards zero
          // error on this interval. No forward progress and no sweep allowed.
          const bool stalled=v.norm()<.10 && std::abs(m.omega.z())<.045 &&
                             std::abs(angle)>.022 && t-correction_start_>.28;
          const double toward=std::clamp((stalled?43.:24.)*angle-1.25*m.omega.z(),-1.95,1.95);
          if(toward*angle>0 && std::abs(angle)>.004) cmd.yaw_rate=toward;
          if(std::abs(lateral_)>.008){
            double centre=std::clamp(-5.0*lateral_-.50*v.dot(n),-.15,.15);
            if(centre*lateral_<0) cmd.world=centre*n;
          }
          if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
          last_=cmd.world;detail_="CORRECT_ALIGNMENT";
          return cmd;
        }
        correcting_=false;still_=-1;
      }
      detail_.clear();
      const V2 dir=transit_->dir();
      const double remaining=(transit_->exit-p).dot(dir);
      left_=remaining;
      double speed=transit_->command(remaining,v.dot(dir),cfg_.gate_profile);
      // Use the faster level interior only while current side returns,
      // lock telemetry and the projected hull agree. Any excursion
      // still goes through the independent hard interlock above.
      if(speed>cfg_.gate_speed && !(walls && tracks.empty() &&
          std::abs(lateral_)<.009 && std::abs(forecast)<.023 &&
          std::min(slack_,predicted_slack)>.035 && std::abs(v.dot(n))<.065 &&
          std::abs(wrap(g.joints.yaw))<.012 && std::abs(g.joints.roll)<.006 &&
          std::abs(g.joints.droll)<.22))
        speed=cfg_.gate_speed;
      if(cfg_.gate_profile && fold_bias_>.004 && speed>0.){
        const double reserve=std::clamp((.025-fold_bias_)/.021,.28,1.);
        const double cap=std::min(transit_->speed(remaining),.26+.76*reserve);
        speed=std::min(speed,std::max(.20,cap-1.35*std::max(0.,v.dot(dir)-cap)));
      }
      const double correction=w_.mode=="coarse"?obs.drift(m.t):0.;
      // Only bias the steering setpoint. This is not a new wall or
      // clearance observation. Keep both hard and speed checks above on
      // the unmodified estimate and require room for the whole shift.
      const double trim=walls && m.t-obs.relative_t<.24 && tracks.empty() &&
          std::min(slack_,predicted_slack)>.018+std::abs(obs.trim)?obs.trim:0.;
      const double center=std::clamp(-7.4*(lateral_+trim)-.82*(v.dot(n)+correction),-.28,.28);
      cmd.world=speed*dir+center*n;
      // Only after the entire swept disk clears the far rail, finish
      // braking on a level shoulder where the upright chassis can turn.
      // The head stays locked. Never change the centreline under a beam
      // or command an extra sweep during the lift.
      const bool outside_rail=rear>.105;
      const V2 nominal=transit_->exit+n*offset_;
      if(outside_rail && exit_shift_<0. && cfg_.sweep && !axis_ && tracks.empty() &&
         std::abs(remaining)<.112 && std::abs(angle)<.024 && std::abs(lateral_)<.012 &&
         (goal_->p-p).norm()>.50 && xy<.035 && !planner_.pivotClear(nominal)){
        exit_pivot_=planner_.exitPivot(p,nominal,n,heading_,m.base.heading());
        if(exit_pivot_){exit_shift_=t;still_=-1;}
      }
      if(exit_pivot_ && (!outside_rail || !tracks.empty() || xy>.05 ||
          t-exit_shift_>1.05 || !planner_.fixedHeading(p,*exit_pivot_,m.base.heading()))){
        exit_pivot_.reset();still_=-1;
      }
      bool positioned=std::abs(remaining)<.065 && v.norm()<.055;
      if(exit_pivot_){
        // Use the measured coast along the rail when allocating the
        // available correction to both axes. The complete translation,
        // including the remaining approach, must stay below 0.22 m/s.
        const double lateral=(*exit_pivot_-p).dot(n);
        cmd.world=bounded((5.8*remaining-.62*forward)*dir+
                          (8.*lateral-.50*v.dot(n))*n,.22);
        detail_="EXIT_CENTRE";
        positioned=std::abs(remaining)<.031 && std::abs(lateral)<.006 &&
                   roomToSpin() && v.norm()<.042;
      }
      if(stable(progress>gate.extent(direction)+kRadius+.085 && positioned,.10)){
        cmd.world.setZero();set(Phase::raise,t);cmd.rest=true;request(true);
      }
    }
  }
  if(phase_==Phase::raise){
    const V2 exit=exit_pivot_.value_or(transit_->exit+offset_*normal(w_.gates[transit_->gate].axis));
    cmd.rest=(exit-p).norm()<(exit_pivot_?.008:.029) && v.norm()<.055;
    if(!cmd.rest){
      cmd.world=regulate(m,exit,.23);
      if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
    }
    const bool acknowledged=g.ack_t>=entered_ && g.ack_up && g.want_upright;
    if(!acknowledged) request(true);
    // Rotation can pull the yaw servo out of its home window and halt
    // the lift. Keep the chassis heading until the encoder is stable.
    cmd.yaw_rate=0.;
    if(t-entered_>6.) return stop("RAISE_TIMEOUT");
    if(stable(acknowledged && g.ready(true) && (exit-p).norm()<.06,.08)) {
      if(exit_pivot_ && roomToSpin()){
        turn_point_=*exit_pivot_;last_look_=t;
      }
      transit_.reset(); set(Phase::plan,t);
      cmd.world.setZero();cmd.yaw_rate=0.;
    }
  }
  if(phase_==Phase::settle){
    cmd.world=regulate(m,goal_->p,.58,5.);
    // Send one explicit stop, then let the frozen velocity servo release its
    // residual integral. Check measured speed over a continuous interval.
    const double heading_error=std::abs(wrap(goal_->yaw-m.base.heading()));
    const bool heading_ok=heading_error<.055;
    if(!heading_ok && t-entered_>3.5 && spin_.state()==SpinMonitor::State::no_response)
      return stop("HEADING_UNREACHABLE");
    const double requested_error=(requested_-p).norm();
    const bool mapped=goalOffset()>.0001;
    const bool safe_cell=!mapped || (plan_.approach?planner_.dockingPose(p,m.base.heading()):
        (planner_.standable(p) && (!near_walls_ || planner_.poseClear(p,m.base.heading()))));
    // On an uphill approach gravity can stop the chassis a few cm short.
    // Reduce the braking effort along the last checked chord only, until
    // the existing swept-envelope test admits a stationary grade hold.
    const bool uphill=incline && safe_cell && parked_<0 && t-entered_<.75 &&
        final_error>.012 && final_error<.11 && v.norm()<.60 &&
        (p-goal_->p).dot(up.head<2>())>.90*xy*final_error &&
        planner_.fixedHeading(p,goal_->p,m.base.heading());
    if(uphill)
      cmd.world=bounded(cmd.world+std::min(.060,3.*(final_error-.012))*
                                  (goal_->p-p)/final_error,.58);
    // A downhill run followed by level braking can leave transverse
    // integral effort even with a level IMU. Correct only the measured
    // load during the final deceleration, with room for the entire stop.
    const bool flat=parked_<0. && !mapped && !plan_.approach && quietLanding() &&
        destination>=0 && w_.terrain[destination].slope<.045 && xy<.040 &&
        heading_error<.24 && w_.clear(p)>kRadius+.12 && w_.clear(goal_->p)>kRadius+.12 &&
        g.raisedForView() && !g.spinning && planner_.spinSegment(p,p+.20*v) &&
        planner_.spinSegment(p,goal_->p);
    const V2 load=stop_load_.update(dt,v,last_,flat,!tracks.empty());
    const bool braking=!load.isZero();
    if(braking){
      // Compensation above the static hold limit must taper during
      // hand-off. Reserve at most 18 mm for the resulting coast and
      // check the predicted stop as well as the instantaneous position.
      const V2 offset=bounded(.35*(load-bounded(load,.079)),.018);
      cmd.world=bounded(10.*(goal_->p-p-offset)-.90*v-load,.58);
      if(final_error<.022 && v.norm()<.065 && (p+offset+.095*v-goal_->p).norm()<.014 &&
         heading_error<.026 &&
         std::abs(m.omega.z())<.08 && g.ready(true) && roomToSpin()){
        // As for the grade brake, hand the opposing effort over to the
        // integral gradually. Keep the same support through the dwell
        // and after success. Only the position at capture is retained.
        brake_preload_=bounded(-load,.079);
        brake_position_=p;brake_drift_.setZero();
        parked_=t;still_=-1.;level_stop_=true;
        cmd.world=brake_preload_;
      }
    }
    if(step){
      cmd.world=*step;
      detail_=step_.turning?"STEP_UNLOAD":"STEP_ASSIST";
    }
    if(flat && parked_<0. && !uphill && tracks.empty() && t-entered_<.56 &&
       std::abs(m.omega.z())<.17 && heading_error<.045 && v.norm()>.10)
      cmd.world=StopLoad::capture(cmd.world,goal_->p-p,v,v.normalized(),.58);
    // Use distinct capture and release thresholds. On a grade a single
    // shared yaw threshold can toggle the drive every other tick, keeping
    // its planar integral loaded indefinitely. At a tilted stop observe
    // the release of the 500 ms drive watchdog before declaring success.
    const bool stable_heading=tilted || ArrivalTurn::coastsToRest(yaw_error,m.omega.z());
    if(!braking && !uphill && parked_<0 && stable_heading && final_error<(mapped?.014:.024) && requested_error<.032 &&
       v.norm()<.13 && heading_error<.030 && std::abs(m.omega.z())<.23 && safe_cell) parked_=t;
    if(parked_>=0 && (heading_error>.15 || !safe_cell || requested_error>.075 ||
                    ((!heading_ok || requested_error>.031) && t-parked_>.63))) parked_=-1;
    if(parked_>=0 && !level_stop_) {cmd.world.setZero();cmd.rest=true;}
    if(stable(parked_>=0 && heading_ok && requested_error<.032 && v.norm()<.028 &&
              std::abs(m.omega.z())<.065,.14) && t-parked_>=(tilted?.66:.26)){
      cmd.world.setZero(); cmd.success=true;cmd.rest=true; cancel();return cmd;
    }
  }
  if(phase_==Phase::drive || phase_==Phase::settle || phase_==Phase::align ||
     phase_==Phase::cross || phase_==Phase::turn || phase_==Phase::dock){
    if(phase_!=Phase::drive || (!capture_view && cmd.yaw_rate==0)){
      const bool axial=phase_==Phase::drive && limited_spin_ &&
                       (hold_travel_heading || left_>(transit_?1.15:.68));
      const double error=wrap((axial?travel_heading_:heading_)-m.base.heading());
      const bool precise=phase_!=Phase::drive;
      const bool crossing=phase_==Phase::cross;
      const double gain=crossing?24.:(precise || axial?9.0:6.8);
      const double damping=crossing?1.45:(precise || axial?.78:.42);
      // Near a ramp the heading can stick several degrees short of the
      // target. Increase effort only at a stationary pivot, and release it
      // as soon as rotation starts. Never integrate within a passage.
      const bool pivot=phase_==Phase::align || (phase_==Phase::turn && at_turn_point_) ||
                       (phase_==Phase::dock && dock_==Dock::rotate) ||
                       phase_==Phase::settle;
      if(pivot && !cmd.rest && v.norm()<.085 && std::abs(m.omega.z())<.09 &&
         std::abs(error)>.017 && std::abs(error)<.18){
        if(turn_bias_*error<0) turn_bias_=0.;
        turn_bias_=std::clamp(turn_bias_+std::copysign(1.9*dt,error),-1.2,1.2);
      } else turn_bias_=0.;
      const bool open_turn=!transit_ && !limited_spin_ &&
          (phase_==Phase::settle || (phase_==Phase::drive && left_<1.35)) && roomToSpin();
      const double limit=crossing?1.95:(open_turn && std::abs(error)>.52?3.8:2.6);
      const double hold=gain*error-damping*m.omega.z()+turn_bias_;
      cmd.yaw_rate=std::clamp(hold,-limit,limit);
      if(open_turn && xy<.045 && g.raisedForView() && !g.spinning && tracks.empty())
        cmd.yaw_rate=ArrivalTurn::rate(error,m.omega.z(),cmd.yaw_rate);
      // Brake the last sweep on the way to the staging point. Only
      // allow a faster turn if the entire remaining approach can fit
      // the swept disk. Alignment and the fold dwell keep their own
      // slower servo and require measured rest outside the passage.
      if(phase_==Phase::drive && transit_ && !transit_->upright() && !plan_.yielding &&
         !limited_spin_ && left_<=1.15 && xy<.045 && std::abs(error)<2.5 &&
         v.norm()>.38 && g.raisedForView() && !g.spinning && tracks.empty() &&
         roomToSpin() && planner_.spinSegment(p,transit_->entry))
        cmd.yaw_rate=std::clamp(ArrivalTurn::rate(error,m.omega.z(),cmd.yaw_rate),-3.1,3.1);
    }
    // A rise immediately below the destination can start just beyond
    // the forward lookahead. Use the last straight of the route to find
    // the toe while there is still room to finish the final sweep. Do
    // not approach a hidden slope, or sweep a corner into the side wall.
    if(phase_==Phase::drive && cfg_.sweep && !limited_spin_ && !near_walls_ &&
       !transit_ && !plan_.yielding && !plan_.approach && !grade_turn_ &&
       tracks.empty() && g.raisedForView() && !g.spinning && left_>1.20 && left_<5.25 && final_error>1. &&
       xy<.047 && v.norm()>1.00 && cmd.world.norm()>.75 && destination>=0 &&
       !w_.excluded(w_.cell(p)) && w_.terrain[destination].slope<.085 &&
       w_.terrain[destination].z>w_.terrain[w_.cell(p)].z+.095 &&
       scene.blindTime(cmd.world,t)<.32){
      const V2 u=(goal_->p-p).normalized();
      const auto& points=plan_.points;
      const auto start=std::lower_bound(points.begin()+cursor_,points.end(),points.back().s-1.50,
                                        [](const Waypoint& item,double s){return item.s<s;});
      const V2 final=(goal_->p-start->p).normalized();
      if(std::abs(left_-final_error)<.22 && u.dot(v)>.87*v.norm() &&
         u.dot(cmd.world)>.86*cmd.world.norm() && final.dot(u)>.93){
        const auto bearing=climbBearing(w_,goal_->p-1.55*final,final);
        if(bearing && std::abs(wrap(*bearing-goal_->yaw))<.70 &&
           std::abs(wrap(*bearing-m.base.heading()-.11*m.omega.z()))<1.32 &&
           std::all_of(points.begin()+cursor_,points.end(),[&](const Waypoint& step){
             return w_.clear(step.p)>kRadius+.095;
           }) && planner_.spinSegment(p,p+.27*v)){
          const double error=wrap(*bearing-m.base.heading());
          cmd.yaw_rate=std::clamp(ArrivalTurn::rate(error,m.omega.z(),8.*error-.75*m.omega.z()),-3.8,3.8);
        }
      }
    }
    // When the low sector already observes a straight climb, brake
    // the sweep so the two leading wheels approach the toe together.
    // Use only the yaw envelope already checked by the cruise controller.
    // A blind sector, a nearby track or a change of route cancels capture.
    if(phase_==Phase::drive && cfg_.sweep && !limited_spin_ && !near_walls_ &&
       !transit_ && !plan_.yielding && !plan_.approach && !grade_turn_ &&
       tracks.empty() && g.raisedForView() && !g.spinning && left_>3.10 &&
       v.norm()>.28 && cmd.world.norm()>.60 && std::abs(final_error-left_)<.10 &&
       scene.blindTime(cmd.world,t)<.45){
      const V2 u=(goal_->p-p)/final_error;
      if(u.dot(cmd.world)>.76*cmd.world.norm() && u.dot(v)>.68*v.norm()){
        if(auto bearing=climbBearing(w_,p,u)){
          const double error=wrap(*bearing-m.base.heading());
          if(std::abs(error)<1.32 && std::abs(error-.11*m.omega.z())<.96){
            cmd.yaw_rate=std::clamp(9.*error-.72*m.omega.z(),-3.4,3.4);
            // Decide while both axles still have steady support. Choose
            // the next sweep toward the travel bearing if this is also
            // the shorter turn to the destination. This avoids crossing
            // the rear blind sector while accelerating off the ramp.
            const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
            const double side=low.x()*u.y()-low.y()*u.x();
            if(left_<7.25 && xy<.075 && std::abs(m.omega.z())<.85 && std::abs(error)<.30 &&
               std::abs(yaw_error)<2.95 && std::abs(yaw_error)>.60 &&
               side*yaw_error>.06 && low.dot(u)>.45*low.norm())
              spin_rate_=std::copysign(std::abs(spin_rate_),yaw_error);
          }
        }
      }
    }
    if(detail_=="GRADE_TURN") detail_.clear();
    if(phase_==Phase::drive && !transit_ && !plan_.approach && !plan_.yielding &&
       !limited_spin_ && !near_walls_ && g.raisedForView() && !g.spinning &&
       xy<.10 && tracks.empty() && w_.clear(p)>kRadius+.12 &&
       (grade_turn_ || stalled_>=0.))
      releaseAtGrade(m,scene,t,cmd);
    else grade_turn_.reset();
    if(std::abs(cmd.yaw_rate)<.018 || cmd.rest) cmd.yaw_rate=0;
    const V2 delta=cmd.world-last_;
    if(cmd.world.norm()>last_.norm()){
      double acceleration=8.;
      if(phase_==Phase::cross && cfg_.gate_profile)
        acceleration=std::clamp(6.0-205.*fold_bias_,2.0,5.5);
      else if(phase_==Phase::drive && tracks.empty() && xy<.035 && !g.spinning &&
              delta.norm()>acceleration*dt && scene.departureAge(cmd.world,t)<.34){
        // During the initial upright lift, stay at launch speed unless
        // a real opening scan also covered both sides of the lane.
        const bool opening=g.connected && g.want_upright && g.joints.roll>1.10 &&
            g.joints.roll<kPi/2 && g.joints.droll>-.05 && std::abs(g.joints.yaw)<.045 &&
            left_>3.5 && v.norm()<.82 && xy<.021 && scene.departureAge(cmd.world,t)<.24;
        if((g.raisedForView() || opening) && clearRun(m,cmd.world))
          acceleration=v.norm()<1.23?16.:13.;
      }
      cmd.world=last_+bounded(delta,acceleration*dt);
    }
    bool collision=risk(m,cmd.world,tracks,t);
    // A stop beside a measured, stationary body can also project
    // beyond the target. Test shorter corrections against the full
    // rollout while the entire final chord is still observed and clear.
    const bool beside_stop=collision && phase_==Phase::settle && !level_stop_ &&
        !plan_.approach && !tracks.empty() && !cmd.rest && quietLanding() &&
        final_error<.16 && v.norm()<.65 && (goal_->p-p).dot(cmd.world)>0.;
    if(collision && ((phase_==Phase::drive && cmd.world.norm()>.24) ||
                      (beside_stop && cmd.world.norm()>.09))){
      // A long command rollout can overshoot a staging point into the
      // reserved lane. Try progressively shorter, fully checked rollouts
      // before falling back to the stop and replan interlock. Do not
      // assume that a lower speed is safer around a moving object.
      for(double fraction:{.75,.55,.37,.22}){
        const V2 candidate=fraction*cmd.world;
        if(risk(m,candidate,tracks,t)) continue;
        cmd.world=candidate;collision=false;detail_="BRAKING";
        break;
      }
    }
    if(collision){
      cmd.world.setZero();cmd.yaw_rate=0;++brakes;
      if(phase_==Phase::drive || phase_==Phase::turn || phase_==Phase::dock) set(Phase::wait,t);
      detail_="PREDICTED_COLLISION";
    } else if(v.norm()<.065 && cmd.world.norm()>.14 && phase_==Phase::drive) {
      if(stalled_<0) stalled_=t;
      if(t-stalled_>.72) {set(Phase::plan,t);cmd.world.setZero();detail_="STALLED";}
    } else stalled_=-1;
  }
  if(phase_==Phase::drive && std::abs(cmd.yaw_rate)>=.65) spin_command_=cmd.yaw_rate;
  last_=cmd.world;
  return cmd;
}
}  // namespace sentry
