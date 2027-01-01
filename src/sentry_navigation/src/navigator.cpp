#include "sentry/navigator.hpp"
#include "sentry/crossing_exit.hpp"
#include "sentry/arrival_drift.hpp"

namespace sentry {
const char* name(Phase p){
  constexpr const char* names[]={"IDLE","PLAN","DRIVE","ALIGN","FOLD","CROSS","RAISE","SETTLE","WAIT","TURN","LOOK","PARK",
                                 "ORIENT","NARROW","DOCK"};
  return names[static_cast<int>(p)];
}

void Navigator::set(Phase p,double t) {
  if(p!=Phase::cross || phase_!=Phase::cross){
    wall_resume_=-1.;
    resuming_cross_=false;
  }
  lift_={};lost_during_raise_=false;
  clearing_since_=-1.;clearing_id_=0;
  recheck_={};handoff_={};
  if(phase_!=Phase::dock || p!=Phase::settle) approach_face_={};
  if(p!=Phase::dock && p!=Phase::settle){dock_sweep_=false;scan_arc_={};}
  sweep_brake_until_=look_recheck_=-1.;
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
  correcting_=false;correction_start_=-1;turn_bias_=0;static_effort_s_=0.;
  detail_.clear();interlock_.clear();
}
bool Navigator::accept(Goal goal,double now){
  const auto terminal=planner_.terminal(goal.p,goal.yaw);
  if(!terminal) return false;
  delayed_trail_.reset();
  watch_.reset();watch_start_=-1.;
  island_={};
  crossing_queue_={};stopped_edge_={};last_crossing_block_=nullptr;
  reversal_={};
  departure_={};
  step_={};
  requested_=goal.p;
  goal.p=*terminal;
  recent_exit_={};
  route_memory_={};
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
  delayed_trail_.reset();
  stopped_observation_.reset();
  approach_face_={};
  recent_lane_={};
  scan_arc_={};
  watch_.reset();watch_start_=-1.;
  island_={};
  crossing_queue_={};stopped_edge_={};
  reversal_={};
  dock_sweep_=false;
  departure_={};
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
void Navigator::holdForScan(double now,double stamp){
  // Only an isolated scene watchdog tick with valid pose and IMU
  // qualifies. A second hold discards even the inactive record.
  const auto trail=cfg_.field_grade && goal_ && !transit_ && !near_walls_ && !parking()?
      recent_lane_.suspend(now,stamp):std::nullopt;
  hold();
  delayed_trail_=trail;
}
void Navigator::hold(){
  delayed_trail_.reset();
  stopped_observation_.reset();
  approach_face_={};
  recent_lane_={};
  scan_arc_={};
  watch_.reset();
  island_={};
  crossing_queue_={};stopped_edge_={};
  reversal_={};
  if(phase_==Phase::raise) lost_during_raise_=true;
  const bool finish_sweep=dock_sweep_ && phase_==Phase::settle;
  dock_sweep_=false;
  departure_={};
  static_effort_s_=0.;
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
  if(finish_sweep || phase_==Phase::drive || phase_==Phase::align || phase_==Phase::turn ||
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
  island_={};
  route_memory_={};
  planner_.refresh();
  if(goal_) set(Phase::plan,now);
}
bool Navigator::wantSweep() const{
  if(!cfg_.sweep || near_walls_ || (route_hold_.active() && !route_hold_.atExit()) ||
     (phase_==Phase::wait && keep_bearing_)) return false;
  if(scan_arc_.active()) return resumeParkingScan();
  if(dock_sweep_ && goal_ && plan_.parked && !transit_ &&
     (phase_==Phase::dock || phase_==Phase::settle)) return true;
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
  // LOOK can end on a spin-clear cell less than a cruise length from
  // staging. There DRIVE holds the chassis facing the passage. A pending
  // view still needs an independent sweep, even with a crossing planned.
  if(phase_==Phase::drive && view_wait_>=0 && spin_command_==0)
    return true;
  if(phase_==Phase::wait) return spin_.failedSince(entered_);
  return view_wait_>=0 && spin_.failedSince(view_wait_);
}
Command Navigator::stop(std::string why){
  cancel(); detail_=std::move(why);
  Command cmd;cmd.abort=true;return cmd;
}
// Invert a first-order velocity response up to the first zero crossing.
// A proportional controller can still be asking for forward travel when
// momentum alone would carry us across the full alignment band. Include
// the last command while the new request is in transit. Use the model
// only to shape braking, never to certify the actual standstill.
static double brakeAcross(double offset,double rate,double last,double delay,
                          double residual,double nominal){
  constexpr double tau=10.2/80.;
  const double sign=std::copysign(1.,rate);
  const double v=std::abs(rate);
  const double bias=std::clamp(sign*residual,-.070,.070);
  const double held=sign*last+bias;
  const double dt=std::clamp(delay+.004,0.,.045);
  const double next=std::max(0.,held+(v-held)*std::exp(-dt/tau));
  const double lead=held*dt+tau*(v-next);
  const double distance=-offset*sign-lead-.002;
  if(distance>=tau*next) return nominal;
  double lo=0.,hi=.45;
  for(int j=0;j<9;++j){
    const double opposite=.5*(lo+hi);
    const double travel=tau*(next-opposite*std::log1p(next/opposite));
    if(travel>distance) lo=opposite;
    else hi=opposite;
  }
  const double brake=std::clamp(hi+bias,0.,std::min(.45,.10+1.05*v));
  return -sign*brake;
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
    // The perception cache can outlive a rapid brake. Seeding from its
    // extrapolation can put every subsequent fresh wall outside the 7 cm
    // innovation gate. Verify displacement before accepting a cached fix.
    const bool cached=view.t!=view.relative_t || m.t-view.relative_t>.175;
    if(phase_==Phase::align && last_wall_<0. &&
       ((cfg_.field_grade || cached)?!approachWall(view,m.t,projected,speed):
                                      check_wall_ && !initialWall(view))){
      // Continue approaching the mapped staging point. Withhold the fold
      // until an independent close view confirms the lateral reference.
      if(view.relative_t>pending_wall_){
        ++pending_walls_;
        pending_wall_=view.relative_t;
      }
      return;
    }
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

bool ParkingDeparture::retainWarning(const Gimbal& g,const V2& p,double t) const{
  // A rate spike on the upright stop is a reason to stop driving.
  // Preserve the warning only, without extending its observation time.
  if(!motion_ || g.raisedForView() || !g.connected || !g.want_upright) return false;
  return t>=g.joints.t && t-g.joints.t<.040 && std::abs(g.joints.roll-kPi/2)<.010 &&
         std::isfinite(g.joints.droll) && t>=motion_->stamp &&
         t-motion_->stamp<.28 && !withdrawalSide(p,t).isZero();
}

V2 ParkingDeparture::withdrawalSide(const V2& p,double t) const{
  const bool confirmed=motion_ && t>=motion_->stamp && t-motion_->stamp<=1.45;
  if(!confirmed && (caution_stamp_<0. || t<caution_stamp_ || t-caution_stamp_>.80))
    return V2::Zero();
  const V2 r=p-(confirmed?motion_->position(t):anchor_);
  const double radius=confirmed?motion_->radius:caution_radius_;
  const double along=r.dot(axis_);
  const V2 across=normal(axis_);
  const double side=r.dot(across);
  if(along < -kRadius || along>1.50 || std::abs(side)<.10 ||
     std::abs(side)>kRadius+radius+.09) return V2::Zero();
  return side>0.?across:-across;
}

// Keep the side chosen from the broad face while a clipped centroid
// slides across the track. The latest observation is indispensable.
// This is not a new obstacle or clearance exception. It only restricts
// the search for an observed, swept retreat from a rejected stop.
std::optional<ParkingDeparture::Exit> ParkingDeparture::exit(
    const V2& p,const V2& goal,const std::vector<Track>& tracks,double t,const V2& previous) const {
  if(!id_ || tracks.size()!=1 || approach_stamp_<0. || !p.allFinite() ||
     !goal.allFinite() || !(t>=approach_stamp_ && t-approach_stamp_<=1.35)) return {};
  const auto& o=tracks.front();
  if(o.id!=id_ || o.unseen || o.split_axis>=0 || o.hits<8 || !o.p.allFinite() ||
     !o.v.allFinite() || !o.brake_hint.allFinite() || !o.last_step.allFinite() ||
     !(o.radius>=.30 && o.radius<=.62) || o.stamp!=last_ ||
     !(t>=o.stamp && t-o.stamp<=.42) || (o.p-anchor_).norm()>.29) return {};
  const V2 side=normal(axis_);
  const double offset=(goal-anchor_).dot(side);
  const V2 away=std::copysign(1.,offset)*side;
  const V2 rel=p-anchor_,live=p-o.position(t);
  if(rel.dot(axis_)<.55 || rel.dot(axis_)>1.18 ||
     rel.dot(away)<.16 || rel.dot(away)>kRadius+o.radius+.06 ||
     live.dot(away)<.095 || live.dot(axis_)<.35) return {};
  // When the next goal is along the parked side, leave the projected
  // lane diagonally while the scanner is returning home. Start only
  // from a current measurement. During a brief crop, only continue a
  // verified separation in the same quadrant. Each requested speed is
  // independently tested against the live map, visibility and braking.
  const V2 path=goal-p;
  if(resumed(t) && path.norm()>.88 &&
     path.dot(away)>.86*path.norm() && (goal-anchor_).dot(axis_)>.56 &&
     o.shapeKnown() && o.measured.observations>=5 && o.brake_hint.norm()<.15 &&
     (t-o.stamp<=.18 || (previous.dot(away)>.24 && previous.dot(axis_)>.19)))
    return Exit{axis_,away,false,true};
  if(t-o.stamp>.18 || path.norm()>.88 || std::abs(offset)<.15 || std::abs(offset)>.50 ||
     (goal-anchor_).dot(axis_)<.56 || (goal-anchor_).dot(axis_)>.90) return {};
  const double advance=(o.last_measurement-anchor_).dot(axis_);
  const bool closing=advance>.012 && advance<.24 && o.last_step.dot(axis_)>.010 &&
      (o.brake_hint.dot(axis_)>.10 || o.v.dot(axis_)>.12 || o.last_step.dot(axis_)>.019);
  return Exit{axis_,away,closing};
}

V2 ParkingDeparture::waitingStep(const V2& p,const std::vector<Track>& tracks,double t) const{
  // After a rejected approach, a stationary spin inside the neighbour's
  // possible departure lane can hide its first metre of motion. Make
  // space on our current side while its measured face is still visible.
  if(!id_ || tracks.size()!=1 || approach_stamp_<0. ||
     t<approach_stamp_ || t-approach_stamp_>1.55) return V2::Zero();
  const auto& o=tracks.front();
  if(o.id!=id_ || o.unseen || o.stamp!=last_ || t<o.stamp || t-o.stamp>.22 ||
     !o.shapeKnown() || o.measured.observations<4 || o.brake_hint.norm()>.20 ||
     (o.p-anchor_).norm()>.105) return V2::Zero();
  const V2 r=p-o.p,across=normal(axis_);
  const double side=r.dot(across);
  if(r.dot(axis_)<.48 || r.norm()>1.43 || std::abs(side)<.16 ||
     o.separation(p,t)<kRadius+.06) return V2::Zero();
  const double room=kRadius+o.radius+.10-std::abs(side);
  if(room<.05) return V2::Zero();
  return std::copysign(std::min(.62,3.8*room),side)*across;
}

std::optional<double> ParkingDeparture::watchRate(const Motion& m,double t,bool clearing) const{
  // A suspected departure invalidates the parked plan before a new
  // velocity can be confirmed. Keep the old face and the lateral exit in
  // view across that replan, instead of spinning into a blind interval.
  if(!id_ || approach_stamp_<0. || t<approach_stamp_ || t-approach_stamp_>(clearing?1.55:.72) ||
     t<last_ || t-last_>.42) return {};
  const V2 r=m.base.xy()-anchor_;
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(r.dot(axis_)<.4 || r.norm()>1.48 || low.norm()<.32) return {};
  const V2 lateral=normal(axis_);
  const V2 look=-axis_+.46*std::clamp(r.dot(lateral)/.24,-1.,1.)*lateral;
  const double angle=std::atan2(normal(low).dot(look),low.dot(look));
  // Do not initiate another revolution when the face is already behind
  // the scanner. The ordinary scan policy remains in charge there.
  if(std::abs(angle)>1.30) return {};
  return std::clamp(7.*angle-.64*m.omega.z(),-2.35,2.35);
}

// Test the two measured ends of the footprint before a crop moves
// the apparent centroid sideways. Keep this evidence local to the
// monitored parking face. Neither hidden corners nor a larger union
// of old measurements can corroborate a new displacement.
double ParkingDeparture::closingSpeed(const Track& car) const{
  const auto& prior=edges_;
  const auto& current=car.edges;
  const double a=prior.end-prior.begin,b=current.end-current.begin;
  if(!car.shapeKnown() || car.measured.observations<5 || car.split_axis>=0 ||
     prior.begin<0. || prior.end!=last_ || current.begin!=last_ || current.end!=car.stamp ||
     a<.055 || a>.15 || b<.055 || b>.15 || !prior.older.observations ||
     !current.older.observations || !current.previous.observations) return 0.;
  const auto front=[&](const Track::Bounds& s){
    return std::max(s.high.dot(axis_),s.low.dot(axis_));
  };
  const auto back=[&](const Track::Bounds& s){
    return std::min(s.high.dot(axis_),s.low.dot(axis_));
  };
  const auto& first=prior.older;
  const auto& middle=current.older;
  const auto& last=current.previous;
  const double u=front(middle)-front(first),v=front(last)-front(middle);
  const double advance=front(last)-front(first),opposite=back(last)-back(first);
  const double shift=front(last)-wall_;
  if(u<.009 || v<.022 || std::max(u,v)>.11 || advance<.046 || shift<.032 || shift>.25 ||
     opposite<.017 || std::abs(advance-opposite)>.037 ||
     back(last)-back(middle)<.012 || car.last_step.dot(axis_)<.019 ||
     (car.last_measurement-anchor_).dot(axis_)<.032 ||
     std::abs((car.last_measurement-anchor_).dot(normal(axis_)))>.14) return 0.;
  return advance/(a+b);
}

std::optional<Track> ParkingDeparture::observe(const std::optional<ParkedApproach>& parked,
    const V2& p,const std::vector<Track>& tracks,double t,bool paired_edges){
  if(id_ && (t<last_ || (t-last_>.65 && withdrawalSide(p,t).isZero()) ||
             (p-anchor_).norm()>1.75 ||
             (parked && parked->id!=id_))) *this={};
  const int id=id_?id_:(parked?parked->id:0);
  if(id<=0) return {};
  const auto car=std::find_if(tracks.begin(),tracks.end(),[&](const Track& o){
    return !o.unseen && o.id==id && t>=o.stamp && t-o.stamp<.19;
  });
  if(car!=tracks.end() && car->stamp>last_){
    const auto& o=*car;
    if(!id_){
      if(!o.shapeKnown() || o.measured.observations<4 || o.hits<8 ||
         (p-o.p).norm()>1.48 || parked->axis<0 || parked->axis>1 ||
         std::abs(parked->sign)!=1) return {};
      axis_=parked->sign*V2::Unit(parked->axis);
      if((p-o.p).dot(axis_)<.45) return {};
      id_=id;anchor_=o.p;
      if(paired_edges) edges_=o.edges;
      approach_stamp_=o.stamp;
      wall_=std::max(axis_.dot(o.measured.high),axis_.dot(o.measured.low));
      if(paired_edges) strip_.observe(o,axis_,wall_,anchor_);
      last_=o.stamp;return {};
    }
    if(parked && o.shapeKnown()) approach_stamp_=o.stamp;
    const double dt=o.stamp-last_;
    const bool broad=o.measured.observations>=4 && o.shapeKnown();
    const double rise=broad?std::max(axis_.dot(o.measured.high),axis_.dot(o.measured.low))-wall_:0.;
    const double delta=rise-rise_;
    // Compare raw extrema against the outline established at the start
    // of the approach. Require two consecutive advances beyond that
    // outline, or a closing velocity corroborated by actual displacement.
    const bool advancing=broad && dt_>.045 && dt_<.16 && dt>.045 && dt<.16 &&
        delta_>.008 && delta>.018 && delta_+delta>.050 && rise>.050 && rise<.25 &&
        std::max(delta,delta_)<.12 && (o.last_measurement-anchor_).dot(axis_)>.022;
    const double along=(o.p-anchor_).dot(axis_);
    const bool moving=!o.parked() && o.hits>=8 && o.radius>=.30 &&
        o.v.dot(axis_)>.22 && along>.045 && along<.85 &&
        std::abs(normal(axis_).dot(o.p-anchor_))<.18;
    // When an edge disappears the filtered velocity can point mostly
    // sideways. Two closing raw steps still justify guarding the original
    // side for one moving-track lifetime. Never extrapolate this hint.
    if(!o.parked() && o.hits>=8 && o.radius>=.30 && o.v.squaredNorm()>=.065 &&
       o.v.dot(axis_)>.10 && o.brake_hint.dot(axis_)>.22 && along>.030 &&
       along<.85 && std::abs(normal(axis_).dot(o.p-anchor_))<.18){
      caution_stamp_=o.stamp;
      caution_radius_=std::max(o.radius,o.anchor_radius);
    }
    const double paired=paired_edges?closingSpeed(o):0.;
    const auto strip=paired_edges?strip_.observe(o,axis_,wall_,anchor_):ParkingStrip::Closing{};
    if(paired_edges) edges_=o.edges;
    if(advancing || moving || paired>0. || strip.speed>0.){
      const double speed=advancing?(delta+delta_)/(dt+dt_):
          std::max({paired,strip.speed,o.v.dot(axis_)});
      const double shift=advancing || paired>0.?rise:(strip.speed>0.?strip.advance:along);
      if(!motion_ || speed>=.8*motion_->v.norm() || o.stamp-motion_->stamp>.40){
        motion_=Track{0,o.hits,anchor_+shift*axis_,std::min(speed,1.35)*axis_,
                      std::max(o.radius,o.anchor_radius),o.stamp,o.first};
        motion_->closing_face=true;
      }
    }
    rise_=rise;delta_=delta;dt_=broad?dt:0.;last_=o.stamp;
  }
  if(!motion_ || t-motion_->stamp>Track::closing_horizon) return {};
  const V2 relative=p-motion_->position(t);
  if(relative.dot(axis_)<=0. || relative.norm()>1.5) return {};
  return motion_;
}

bool ParkingObservation::observe(const V2& p,const std::vector<Track>& tracks,double t){
  if(!(t>=began && t-began<=1.55 && (p-base).norm()<.085) ||
     face.id<=0 || tracks.size()!=1) return false;
  const auto& o=tracks.front();
  if(o.id!=face.id || o.hits<8 || o.unseen || o.split_axis>=0 ||
     !(o.radius>=.29 && o.radius<=.64) || !o.p.allFinite() || !o.v.allFinite() ||
     !o.last_measurement.allFinite() || !o.brake_hint.allFinite() ||
     !(t>=o.stamp && t-o.stamp<=.175 && o.stamp>=stamp && o.stamp-stamp<=.16) ||
     (p-o.p).norm()>1.44) return false;
  if(o.stamp>stamp){
    history.observe(face,p,tracks,t,true);
    stamp=o.stamp;
  }
  return true;
}

void Navigator::observeIdle(const Motion& m,const Perception& scene,const Gimbal& g,double t){
  if(!stopped_observation_) return;
  if(goal_ || phase_!=Phase::idle || !g.raisedForView() || m.velocity.norm()>.12 ||
     !stopped_observation_->observe(m.base.xy(),scene.obstacles(t),t))
    stopped_observation_.reset();
}

// Reuse the planner's elevation price when the only available bypass
// crosses the crest of a ramp. Count just one verified up-and-down
// excursion beyond the interval spanned by the endpoints. Do not add
// distance for noise, a destination on another level, or a missing path.
double CrossingWatch::budget(const World& w,const Plan& route,const V2& start,const V2& goal){
  constexpr double ordinary=3.60;
  const auto a=w.cell(start),b=w.cell(goal);
  if(a<0 || b<0 || !route.valid() || route.crossing || route.approach ||
     std::abs(w.terrain[a].z-w.terrain[b].z)>.032) return ordinary;
  const double upper=std::max(w.terrain[a].z,w.terrain[b].z);
  const double lower=std::min(w.terrain[a].z,w.terrain[b].z);
  double relief=0.;
  for(const auto& point:route.points){
    const int j=w.cell(point.p);
    if(j<0 || w.terrain[j].blocked) return ordinary;
    const double z=w.terrain[j].z;
    relief=std::max({relief,z-upper,lower-z});
  }
  return ordinary+(relief>.07?std::min(3.60,2.*kGradeWeight*relief):0.);
}

std::optional<CrossingWatch> CrossingWatch::pick(const V2& from,const V2& goal,
                                                 const std::vector<Track>& tracks,double t){
  const V2 travel=goal-from;
  const double remaining=travel.norm();
  if(remaining<1.45 || remaining>4.60) return {};
  std::optional<CrossingWatch> choice;
  double guard=remaining;
  for(const auto& o:tracks){
    if(o.id<=0 || o.unseen || o.hits<4 || o.radius<.28 || o.moving_stamp<0. ||
       t<o.stamp || t-o.stamp>.78 || o.moving_stamp>o.stamp ||
       (t-o.moving_stamp>1.48 && o.returnSweep(t).norm()<.055) ||
       o.inbound.squaredNorm()<.38*.38) continue;
    const V2 axis=o.inbound.normalized();
    if(std::abs(axis.dot(travel))>.83*remaining) continue;
    const V2 outward=std::copysign(1.,(from-o.p).dot(normal(axis)))*normal(axis);
    const double before=(from-o.p).dot(outward),after=(o.p-goal).dot(outward);
    // Already in the lane? Give priority to clearing it. Never hold a
    // position that a visible closing car can occupy before braking.
    const double width=kRadius+std::max(.36,o.radius);
    // Wait beside the end of the reversal lane, facing the way past
    // the vehicle. A side step toward its rear is allowed only after
    // repeated broad views of a stop, and only on the clear shoulder.
    // Preserve the complete possible reversal through the last scan.
    const double behind=-(from-o.p).dot(axis);
    const double until=o.moving_stamp+Track::return_time-t;
    const bool ready=behind>1.30 && behind<2.35 && until>0. && until<=.68 &&
        tracks.size()==1 && t-o.stamp<.15 && o.observedStop(t);
    if(behind>.82 && behind<2.35 && std::abs((goal-o.p).dot(axis))<.55 &&
       before>width-(ready?.38:.045) && before<1.62 && after>=.33 && after<=1.55 &&
       o.parked() && !o.departing && o.v.isZero() && !o.returnSweep(t).isZero()){
      const double radius=width+.24,tail=std::max(0.,behind-Track::max_return);
      const double stand=std::max(width+.005,
          std::sqrt(std::max(0.,radius*radius-tail*tail)));
      const bool fresh=o.observedStop(t);
      const double side=fresh?std::clamp(1.72-behind,0.,.38):0.;
      const double step=fresh?std::clamp(before-stand,0.,.40):0.;
      V2 change=-step*outward-side*axis;
      if(ready){
        // Move only inside the free space outside every remaining
        // reversal. Distance to a segment is 1-Lipschitz. Subtract
        // the whole proposed chord, even on an oblique crossing.
        const double dx=std::max(0.,behind-o.remainingReturn(t));
        const double free=std::hypot(dx,before)-width-.20;
        const V2 u=(.55*axis-outward).normalized();
        if(free>change.norm()) change=std::min(.36,free)*u;
      }
      if(change.norm()<guard){
        // Share the low sector with the projected exit. Pointing
        // straight at the stationary face may hide the first turn.
        const double offset=std::clamp(behind-.72,.36,1.18);
        const double look=std::max(offset,std::clamp(2.18-behind,0.,1.22));
        choice=CrossingWatch{from+change,o.p-look*axis};
        guard=change.norm();
      }
      continue;
    }
    if(before<width+.13 || before>2.90 || after<.33 || after>1.55) continue;
    const V2 intersection=from+before/(before+after)*travel;
    const double gap=(intersection-o.p).dot(axis);
    if(gap < -width-.16 || gap>width+std::min(1.25,1.3*o.inbound.norm())) continue;
    const double step=std::max(0.,before-width-.36)/(before+after)*remaining;
    if(step>=guard) continue;
    const V2 stop=from+step/remaining*travel;
    const V2 face=o.position(std::min(t+.13,o.stamp+.42));
    choice=CrossingWatch{stop,.73*face+.27*intersection};
    guard=step;
  }
  return choice;
}

std::optional<double> CrossingWatch::rate(const Motion& m) const {
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  const V2 delta=look-m.base.xy();
  if(low.norm()<.32 || delta.norm()<.40) return {};
  const double error=std::atan2(normal(low).dot(delta),low.dot(delta));
  const double feed=-normal(delta).dot(m.velocity.head<2>())/delta.squaredNorm();
  return std::clamp(7.2*error-.70*m.omega.z()+std::clamp(feed,-1.2,1.2),-3.6,3.6);
}

// A short stop after a coherent translation is different from an
// established parked object. Keep a temporary braking reserve along
// the measured inbound path in case the car immediately doubles back.
// This is never used as a detection, a measured velocity or a map edit.
bool TrafficView::reversal(const Motion& m,const Track& o,const V2& command,
                           double now,double delay){
  if(command.squaredNorm()<1.e-5) return false;
  const V2 corridor=o.returnSweep(now);
  if(corridor.isZero()) return false;
  const V2 from=m.base.xy();
  const V2 toward=corridor.normalized();
  const V2 brake=from+(.145+std::clamp(delay,0.,.10))*m.velocity.head<2>();
  if((brake-o.p).dot(toward)<.18) return false;
  const double reach=corridor.norm();
  const auto gap=[&](const V2& q){
    const double along=std::clamp((q-o.p).dot(toward),0.,reach);
    return (q-o.p-along*toward).norm();
  };
  // Do not inhibit a withdrawal which is already gaining clearance.
  const double radius=kRadius+o.radius+.125;
  const double threshold=std::min({radius,gap(from)-.005,gap(brake)-.005});
  for(int i=1;i<=6;++i) if(gap(brake+(.045*i)*command)<threshold) return true;
  return false;
}

// A receding car may leave one corner at the edge of the tilted
// scan just before it reverses. Do not turn a smaller last cluster
// into extra braking distance. Use a recently measured broad span only
// for looking and slowing, without changing association or the map.
static double trafficRadius(const Track& o,double now){
  if(o.id<=0 || o.unseen || o.hits<5 || o.moving_stamp<0. ||
     now<o.stamp || now-o.moving_stamp>1.65 || o.moving_stamp>o.stamp ||
     o.span_count<2 || o.span_stamp<0. || o.span_stamp>o.stamp ||
     now-o.span_stamp>1.45 || o.observed_span.minCoeff()<.30) return o.radius;
  const double extent=.5*o.observed_span.norm()+.07;
  if(extent<.36 || extent>.67) return o.radius;
  return std::max(o.radius,extent);
}

// A vehicle in sight beyond the ramp must not disable the yaw
// damping used at axle impact. Require the whole braking interval
// to stay outside a disk expanded in every direction since each
// observation. This changes angular damping only, never permission
// to translate, the fold limits or the collision rollout.
bool TrafficView::dampingClear(const Motion& m,const V2& command,
                               const std::vector<Track>& tracks,double now){
  const double speed=std::max(m.velocity.head<2>().norm(),command.norm());
  if(!std::isfinite(now+speed) || !m.base.xy().allFinite() || !command.allFinite()) return false;
  constexpr double horizon=.42;
  for(const auto& o:tracks){
    const double age=now-o.stamp;
    if(age<0. || age>o.lifetime() || !std::isfinite(age+o.radius) || o.radius<=0. ||
       !o.p.allFinite() || !o.v.allFinite()) return false;
    // A stale, stationary occupancy behind an advancing chassis is
    // still reserved for braking, including any closing sweep. Its
    // timestamp is not a velocity observation. Never grow it as a
    // moving disk for several seconds to turn off yaw stabilization.
    if(o.unseen && o.v.isZero() && age>1.45){
      const V2 away=m.base.xy()-o.p;
      const V2 v=m.velocity.head<2>();
      if(away.norm()>kRadius+o.radius+1.08 &&
         v.norm()>.18 && command.norm()>.28 &&
         away.dot(v)>.82*away.norm()*v.norm() &&
         away.dot(command)>.82*away.norm()*command.norm()) continue;
    }
    const double closing=std::max({1.65,o.v.norm()+.55,o.inbound.norm()+.55});
    const double reach=(horizon+age)*closing+horizon*speed;
    const double guard=kRadius+std::max(.45,trafficRadius(o,now))+.16+reach;
    if((m.base.xy()-o.p).squaredNorm()<=guard*guard) return false;
  }
  return true;
}

// A moving car can stop and reverse while the high side of the scanner faces
// it. Estimate only a braking reserve. Do not move its observed footprint
// or attribute a velocity measurement to a missed exposure.
bool TrafficView::closingBlind(const Motion& m,const Track& o,const V2& command,
                               double now,double delay){
  const double age=now-o.stamp;
  // The planning history keeps the last broad footprint and a short
  // set of swept samples after a moving track expires. For that one
  // interval the samples may veto driving *toward* the occluded patch.
  // They can never initiate an escape, claim a sighting or renew its age.
  const bool history=o.unseen && o.hits>=4 && age>=.80 && age<=1.45 &&
      o.last_extent>=.32 && o.last_extent<=.68 && o.v.isZero();
  // At high speed two missed frames can use most of the free
  // shoulder. Start braking on the first missed broad exposure if
  // the drive is already closing on a recently moving car.
  const V2 velocity=m.velocity.head<2>();
  const V2 to=o.p-m.base.xy();
  const double radius=trafficRadius(o,now);
  const bool fast=o.hits>=5 && radius>=.32 && velocity.squaredNorm()>1.50*1.50 &&
      o.v.squaredNorm()>.30*.30 && velocity.dot(to)>.45*velocity.norm()*to.norm();
  if(o.id<=0 || (o.unseen && !history) || o.hits<4 || radius<.28 ||
     age<(fast?.16:.27) || age>2.1 || o.v.squaredNorm()>2.8*2.8 ||
     command.squaredNorm()<1.e-5) return false;
  const V2 coast=(.145+std::clamp(delay,0.,.10))*velocity;
  const V2 delta=to-coast;
  if(command.dot(delta)<=0.) return false;
  const double time=std::min(.26,command.dot(delta)/command.squaredNorm());
  const double gap=(delta-time*command).norm();
  // Even a visibly receding car can stop during an occlusion.
  // Reserve the last measured patch as well as the ordinary moving
  // prediction. The faster extrapolation alone can vacate it too soon.
  double allowance=o.v.squaredNorm()>.38*.38?
      std::min(.79,.22+.74*age):std::min(1.12,.92*(age+.47));
  // A receding vehicle may stop and reverse before our next low
  // exposure. Reserve enough distance to coast and take another scan.
  // This bound changes only the brake decision, never the object speed.
  const bool recent=o.moving_stamp>=0. && o.moving_stamp<=o.stamp && now-o.moving_stamp<1.6;
  if(history || (o.hits>=5 && radius>=.32 && (recent || o.v.squaredNorm()>.28*.28))){
    const double speed=std::clamp(std::max(o.v.norm(),recent?o.inbound.norm():0.)+.18,1.05,1.50);
    allowance=std::max(allowance,std::min(1.55,speed*(age+.53)));
  }
  return gap<kRadius+radius+.070+allowance && gap+.004<std::min(to.norm(),delta.norm());
}

std::optional<double> TrafficView::rate(const Motion& m,const V2& travel,
                                        const std::vector<Track>& tracks,double now){
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(low.norm()<.32 || travel.norm()<.25) return {};
  const V2 u=travel.normalized();
  const V2 v=m.velocity.head<2>();
  std::optional<double> rate;
  double best=10.;
  for(const auto& o:tracks){
    const double age=now-o.stamp;
    const double radius=trafficRadius(o,now);
    if(o.id<=0 || o.unseen || o.hits<3 || radius<.28 || age<0. || age>1.60) continue;
    const V2 r=o.position(now)-m.base.xy();
    const double range=r.norm();
    // At cruise speed the next low sweep can be almost five metres
    // farther down the lane. Look early only for a repeatedly observed,
    // broad body on a near-straight approach. A turn still uses the
    // shorter horizon and the side-view check below.
    const bool cruise=o.hits>=5 && radius>=.32 && v.norm()>1.65 &&
        v.dot(u)>.85*v.norm() && r.dot(u)>.75*range;
    const double reach=cruise?std::min(6.10,1.50+1.76*v.norm()):
        std::clamp(1.5+1.25*v.norm(),2.,4.6);
    if(range<.35 || range>std::max(5.70,reach)) continue;
    const double ahead=r.dot(u)/range;
    // At the entry to a bend the speed can dip for a few frames. A
    // full sweep then loses a stopped car just as we accelerate again.
    // If the observed and requested bearings agree, retain the current
    // low exposure along their bisector. This only steers the view.
    const bool bend=range>=3.25 && range<=5.70 && age<=.18 && o.hits>=5 &&
        radius>=.34 && o.v.squaredNorm()<=.54*.54 && v.norm()>1.35 &&
        travel.norm()>1.20 && ahead>.90 && r.dot(v)>.92*range*v.norm() &&
        v.dot(u)>.82*v.norm() && low.dot(r)>.14*low.norm()*range &&
        std::abs(normal((u+v.normalized()).normalized()).dot(r))<=1.+radius;
    if(range>reach && !bend) continue;
    // A quick change of direction can put a close crossing car just
    // behind the new travel bearing before we clear its lane. Retain
    // both in one low sector while they are at most 120 degrees apart.
    const bool alongside=range<2.10 && ahead>=-.50 && radius>=.32 && age<.55;
    if(ahead<.28 && !alongside) continue;
    const V2 relative=o.v-v;
    const double closest=std::clamp(-r.dot(relative)/std::max(.01,relative.squaredNorm()),0.,1.25);
    // A receding car can brake during the next sweep. Check the last
    // observed position as well as the velocity prediction when choosing
    // a bearing. Neither hypothesis adds a detection or commands motion.
    const V2 seen=o.p-m.base.xy();
    const double stop=std::clamp(seen.dot(v)/std::max(.01,v.squaredNorm()),0.,cruise?1.82:1.45);
    const double gap=std::min((r+closest*relative).norm(),(seen-stop*v).norm())-radius;
    if((gap>1.24 && !alongside && !bend) || range+gap>=best) continue;
    const double weight=std::clamp(.50+.30*ahead,.50,.68);
    const V2 look=weight*r/range+(1.-weight)*u;
    double error=std::atan2(normal(low).dot(look),low.dot(look));
    if(error*m.omega.z()<0. && std::abs(error-.13*m.omega.z())>kPi)
      error-=std::copysign(2.*kPi,error);
    // Retain a close vehicle across a change of drive direction. If
    // angular inertia will carry the sector past its bearing, slowing
    // the turn now is faster than waiting for the next revolution.
    const bool crossing=o.hits>=5 && radius>=.32 && range<2.45 && ahead>=-.5;
    if(age<.25 && std::abs(wrap(error-.12*m.omega.z()))>(crossing?2.35:1.55)) continue;
    const double feed=weight*normal(r).dot(relative)/r.squaredNorm();
    rate=std::clamp(7.*error-.64*m.omega.z()+std::clamp(feed,-1.8,1.8),-3.6,3.6);
    best=range+gap;
  }
  return rate;
}

// After the side of a retreat has been observed, a continued yaw
// sweep can hide an oncoming vehicle before we have gained speed.
// Brake that sweep while the car is still closing in relative motion.
// The normal view checks for the departure run separately.
std::optional<double> TrafficView::outwardBrake(const Motion& m,const V2& step,
                                                const std::vector<Track>& tracks,double t){
  const V2 v=m.velocity.head<2>(),p=m.base.xy(),low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(!(step.norm()>.26 && v.norm()<1.23 && low.norm()>.32)) return {};
  std::optional<double> rate;
  for(const auto& o:tracks){
    const V2 to=o.position(t)-p;
    const double d=to.norm();
    if(d>2.80 && (o.p-p).norm()>2.80) continue;
    // Do not pick a preferred hazard in a group.
    if(rate || o.id<=0 || o.unseen || o.split_axis>=0 || o.hits<6 ||
       !(t>=o.stamp && t-o.stamp<=.19 && o.radius>=.33 && o.radius<=.65 &&
         d>.75 && d<2.45 && o.v.norm()<1.65)) return {};
    const double ahead=to.dot(step)/(d*step.norm());
    if(!(ahead<-.50 && ahead>-.982 && o.v.dot(to)<-.48*d &&
         (o.v-v).dot(to)<-.12*d && std::abs(normal(o.v.normalized()).dot(to))<.84)) return {};
    const double error=std::atan2(normal(low).dot(to),low.dot(to));
    if(!(std::abs(error)>1.12 && std::abs(error)<2.25 && error*m.omega.z()<-.80)) return {};
    // Keep an angular offset toward the measured side step. Turning
    // all the way to the other car could hide that side in turn.
    rate=std::clamp(5.*(error-std::copysign(1.02,error))-.72*m.omega.z(),-3.4,3.4);
  }
  return rate;
}

// At the end of a crossing we can be braking away from a car while
// the normal sweep turns off its face. Keep the destination and the
// *measured* car in one low sector through this deceleration. The
// caller has already excluded competing hazards with watchTarget.
std::optional<double> TrafficView::brakingAtGoal(const Motion& m,const V2& goal,
                                                 const Track& car,double now,double spin){
  const V2 v=m.velocity.head<2>(),p=m.base.xy(),to=car.p-p,route=goal-p;
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(car.id<=0 || car.unseen || car.hits<8 || car.split_axis>=0 ||
     !(car.radius>=.35 && car.radius<=.62 && now>=car.stamp && now-car.stamp<=.17) ||
     !(v.norm()>=.52 && v.norm()<=2.75 && low.norm()>.32 && car.v.norm()<1.45) ||
     !(route.norm()>.45 && route.norm()<1.48 && to.norm()>1.26 && to.norm()<2.42) ||
     to.dot(v)>-.34*to.norm()*v.norm() || route.dot(to)<.68*route.norm()*to.norm())
    return {};
  const double error=std::atan2(normal(low).dot(to),low.dot(to));
  if(!(std::abs(error)>.55 && std::abs(error)<1.58 && spin*error<0.)) return {};
  const V2 look=p+to.normalized()+route.normalized();
  const auto rate=CrossingWatch{p,look}.rate(m);
  if(!rate || *rate*error<=0.) return {};
  return std::clamp(*rate,-std::abs(spin),std::abs(spin));
}

// While withdrawing, continuing the full sweep can hide the oncoming
// vehicle before the chassis has cleared its lane. Look into the angle
// between its last measured centre and our lateral escape, keeping both
// the moving track and a possible side step in the low sector.
bool TrafficView::holdYieldView(const Motion& m,const V2& step,
                                const std::vector<Track>& tracks,double t){
  // A retreat can briefly exclude the turning disk. Starting a full
  // joint sweep here can lose the oncoming vehicle. Retain the current
  // view only while the low sector covers every nearby hazard and
  // a live car is still closing.
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(!(low.norm()>.32 && step.norm()>.26) || !m.base.xy().allFinite()) return false;
  const V2 facing=low.normalized();
  const V2 next=Eigen::Rotation2Dd(.12*m.omega.z())*facing;
  bool approaching=false;
  for(const auto& o:tracks){
    if(!o.p.allFinite() || !o.v.allFinite() || !(t>=o.stamp)) return false;
    const V2 to=o.position(t)-m.base.xy();
    if(to.norm()>2.25 && (o.p-m.base.xy()).norm()>2.25) continue;
    if(o.id<=0 || o.unseen || o.split_axis>=0 || t-o.stamp>.16 ||
       !(to.norm()>.45) || facing.dot(to)<.76*to.norm()) return false;
    const V2 soon=to+.12*(o.v-m.velocity.head<2>());
    if(!(next.dot(soon)>.70*soon.norm())) return false;
    if(o.hits>=4 && o.radius>=.30 && o.radius<=.61 && to.norm()<1.85 &&
       o.v.dot(to)<-.24*to.norm() && step.dot(to)<-.20*to.norm()*step.norm())
      approaching=true;
  }
  return approaching;
}

std::optional<double> TrafficView::retreat(const Motion& m,const V2& step,
                                          const std::vector<Track>& tracks,double t,
                                          bool turn_clear,double sweep){
  const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
  if(low.norm()<.32 || step.norm()<.15) return {};
  const V2 p=m.base.xy(),velocity=m.velocity.head<2>();
  double best=2.30;
  std::optional<double> rate;
  int nearby=0;
  bool losing=false;
  for(const auto& o:tracks){
    if(!turn_clear && (o.p-p).squaredNorm()<2.8*2.8) ++nearby;
    if(o.id<=0 || o.unseen || o.hits<4 || o.radius<.28 || t<o.stamp || t-o.stamp>.47 ||
       o.v.squaredNorm()<.065) continue;
    const V2 to=o.position(t)-p;
    const double range=to.norm();
    if(range<.50 || range>=best || to.dot(o.v)>-.10) continue;
    const V2 side=normal(o.v.normalized());
    const double lateral=side.dot(-to+.14*velocity);
    if(std::abs(lateral)>kRadius+o.radius+.19) continue;
    const V2 escape=std::copysign(1.,std::abs(lateral)>.12?lateral:step.dot(side))*side;
    V2 look=to/range+.64*escape;
    if(look.squaredNorm()<.26) look=to/range;
    const double error=std::atan2(normal(low).dot(look),low.dot(look));
    const double feed=normal(to).dot(o.v-velocity)/to.squaredNorm();
    rate=std::clamp(6.8*error-.72*m.omega.z()+std::clamp(feed,-1.6,1.6),-3.4,3.4);
    if(!turn_clear)
      losing=o.hits>=6 && o.split_axis<0 && t-o.stamp<.20 && o.radius<=.65 &&
             o.v.dot(to)<-.35*range && sweep*normal(low).dot(to)<0. &&
             low.dot(to)<.55*low.norm()*range && *rate*sweep<0.;
    best=range;
  }
  // A new reservation can interrupt a turn during a lateral escape.
  // Restoring the default sweep on those ticks reverses yaw just as
  // the oncoming car reaches the edge of the view. Brake yaw only.
  // A nonzero tracking rate still requires the whole segment to clear.
  if(!turn_clear){
    if(nearby==1 && losing) return 0.;
    return {};
  }
  return rate;
}

bool ParkingView::returnAcrossSide(const ParkedApproach& face,const Track& car,const Motion& m,
                                   double goal_yaw,double joint,double rate,double now){
  if(face.axis<0 || face.axis>1 || std::abs(face.sign)!=1 || face.id<=0 ||
     face.id!=car.id || !car.shapeKnown() || car.unseen || car.measured.observations<4 ||
     now<car.stamp || now-car.stamp>.18 || car.brake_hint.norm()>.20 ||
     !std::isfinite(joint) || !(rate>1.12 && rate<1.82)) return false;
  const V2 axis=face.sign*V2::Unit(face.axis),side=normal(axis);
  const V2 outside=m.base.xy()-car.p;
  const V2 home(-std::sin(goal_yaw),std::cos(goal_yaw));
  if(axis.dot(home)<.995 || side.dot(outside)<.14 || outside.dot(axis)<.63 ||
     (m.base.xy()-face.pivot).norm()>.028 || std::abs(wrap(goal_yaw-m.base.heading()))>.55)
    return false;
  const double azimuth=wrap(joint+std::atan2(side.dot(home),axis.dot(home)));
  return azimuth>=2.32 && azimuth<2.53;
}

// While sliding past a stopped vehicle we can sometimes finish
// looking straight at its side before the reversal reservation ends.
// The entire approach, including drift under braking, has to stay
// outside the full remaining sweep. This authorizes a gaze target
// only. The velocity cap, pivot stop and release checks stay live.
static bool besideReturn(const Motion& m,const ParkedApproach& face,
                         const Track& o,double t,const V2& sweep){
  const int k=face.axis,s=1-k;
  const auto& a=o.previous_strip;
  const auto& b=o.strip;
  if(o.stamp-o.moving_stamp<1.08 || t-o.stamp>.16 || o.step_dt<.055 || o.step_dt>.15 ||
     !std::isfinite(o.step_dt+o.moving_stamp) || o.radius<.32 || o.radius>.60 ||
     o.box.observations<6 || o.last_step.norm()>.04 ||
     std::min(a.observations,b.observations)<450 || !a.low.allFinite() ||
     !a.high.allFinite() || !b.low.allFinite() || !b.high.allFinite() ||
     std::min(a.high[s]-a.low[s],b.high[s]-b.low[s])<.45 ||
     std::max(std::abs(b.high[s]-a.high[s]),std::abs(b.low[s]-a.low[s]))>.036 ||
     !sweep.allFinite() || !(sweep.norm()>0.)) return false;
  const auto plane=[&](const Track::Bounds& e){return face.sign>0?e.high[k]:e.low[k];};
  if(std::abs(plane(b)-plane(a))>.016 ||
     std::abs(plane(b)-plane(o.measured))>.036) return false;
  const V2 n=face.sign*V2::Unit(k),lane=sweep.normalized();
  const V2 here=m.base.xy(),velocity=m.velocity.head<2>();
  const double margin=kRadius+std::max(o.radius,.46)+.16+
                      std::max(0.,lane.dot(n))*o.remainingReturn(t);
  return std::abs(lane[k])<=.14 && std::abs(velocity[k])<=.14 &&
         std::min((here-o.p).dot(n)+std::min(.0,.25*velocity.dot(n)),
                  (face.pivot-o.p).dot(n))>=margin;
}

std::optional<ParkingView::Watch> ParkingView::approach(
    const Motion& m,const ParkedApproach& face,const std::vector<Track>& tracks,double t,
    std::optional<double> arrival,const Joints* returning){
  const V2 p=m.base.xy(),low=(m.sensor.q*V3::UnitZ()).head<2>();
  const auto car=std::find_if(tracks.begin(),tracks.end(),
                              [&](const Track& o){return o.id==face.id;});
  if(face.id<=0 || face.axis<0 || face.axis>1 || (face.sign!=1 && face.sign!=-1) ||
     car==tracks.end() || !car->shapeKnown() || car->unseen || car->brake_hint.norm()>.20 ||
     t<car->stamp || t-car->stamp>.65 || low.norm()<.32) return {};
  const V2 to=car->p-p;
  if(to.squaredNorm()<.01) return {};
  // Aim the low part of the scanner at the neighbour rather than completing
  // a blind revolution on the way to the pivot. Account for the moving
  // bearing as the chassis passes the near corner of the parked car.
  // At the last metre also observe a lateral way out. Looking only at
  // the centroid can leave the withdrawal side behind the tilted lidar.
  const V2 toward=-face.sign*V2::Unit(face.axis);
  const double mix=std::clamp((1.65-to.norm())/.50,0.,1.)*
      std::clamp((to.normalized().dot(toward)-.45)/.30,0.,1.);
  // Keep the low sector over both the observed face and a diagonal
  // withdrawal on our own side. The old face-only view could certify a
  // purely lateral retreat but leave its outward component unobserved.
  const V2 lateral=normal(toward);
  const double side=std::clamp((face.pivot-car->p).dot(lateral)/.24,-1.,1.);
  const V2 look=(1.-mix)*to.normalized()+mix*(toward+.46*side*lateral);
  const double angle=std::atan2(normal(low).dot(look),low.dot(look));
  const double bearing_rate=-normal(to).dot(m.velocity.head<2>())/to.squaredNorm();
  const double rate=std::clamp(7.*angle-.64*m.omega.z()+(1.-mix)*bearing_rate,-3.2,3.2);
  // Two missed scans invalidate the approach. At rest we can look again,
  // but the old box cannot release translation. Limit the speed early
  // enough to leave room for the next exposure and the drive response.
  const double gap=car->separation(p,t)-kRadius;
  const double speed=std::clamp((gap-.075)/.68,0.,.78);
  // Ending an independent sweep does not bring the joint home at
  // once. During its return the chassis can rotate at the commanded
  // rate while the low sector stays on a sliver of the old box. Keep
  // both the actual face and our side in view using the encoder rate.
  // A newly visible tip alone cannot resume the approach.
  if(returning && t>=returning->t && t-returning->t<.040 &&
     std::abs(returning->dyaw)>.32 && std::abs(returning->dyaw)<2.20 &&
     wrap(returning->yaw)*returning->dyaw<-.10 &&
     to.norm()<1.70 && car->hits>=8 && car->split_axis<0 &&
     to.dot(toward)>.50*to.norm()){
    const V2 both=look.normalized()+to.normalized();
    const double error=std::atan2(normal(low).dot(both),low.dot(both));
    const double omega=m.omega.z()+returning->dyaw;
    const double compensate=7.*error-.64*omega+.50*bearing_rate-returning->dyaw;
    const V2 width=car->strip.high-car->strip.low;
    const bool visible=t-car->stamp<=.18 && car->strip.observations>=70 &&
        width.minCoeff()>=0. && width.maxCoeff()>=.20 &&
        low.dot(to)>.38*low.norm()*to.norm();
    return Watch{std::clamp(compensate,-3.2,3.2),visible?speed:0.};
  }
  // When the final heading looks straight into a centred parked face,
  // remove the small yaw error while decelerating to the pivot. Keep
  // the lateral view for off-centre stops and for emerging traffic.
  // The pivot stop, observation, rotation check and slide still run.
  if(arrival && std::isfinite(*arrival) && (face.pivot-p).norm()<.58 &&
     std::abs(side)<.43 && gap>.115 && t-car->stamp<=.18 &&
     car->hits>=12 && car->measured.observations>=6 && car->split_axis<0 &&
     car->brake_hint.isZero() &&
     low.dot(to)>.84*low.norm()*to.norm() &&
     std::abs(wrap(*arrival-m.base.heading()))<.35 &&
     std::none_of(tracks.begin(),tracks.end(),[&](const Track& o){
       return &o!=&*car && (o.p-p).norm()<2.65;
     })){
    const V2 final(-std::sin(*arrival),std::cos(*arrival));
    const V2 sweep=car->returnSweep(t);
    if(final.dot(toward)>.995 && final.dot(to)>.90*to.norm() &&
       (sweep.isZero() || besideReturn(m,face,*car,t,sweep))){
      const double error=wrap(*arrival-m.base.heading());
      return Watch{std::clamp(8.*error-.72*m.omega.z(),-2.60,2.60),speed,true,!sweep.isZero()};
    }
  }
  return Watch{rate,t-car->stamp<=.23?speed:0.};
}

bool Navigator::risk(const Motion& m,const V2& cmd,const std::vector<Track>& tracks,double t) const {
  // A clipped side can erase half the apparent speed before several
  // missed exposures. The standard spinning chassis also needs the
  // blind-approach veto used by the field controller. Test each speed
  // fraction separately, never veto an escape or a passage on this basis.
  if(!cfg_.field_grade && cfg_.sweep && w_.mode=="adapted" && phase_==Phase::drive &&
     !near_walls_ && !plan_.parked && !plan_.departure && !plan_.approach &&
     !cmd.isZero()){
    const double delay=cfg_.drive_delay+std::clamp(t-m.t,0.,.06);
    for(const auto& o:tracks)
      if(o.id>0 && o.hits>=5 && !o.unseen && o.radius>=.30 &&
         o.v.squaredNorm()>.28*.28 && (m.base.xy()-o.p).dot(o.v)>0. &&
         TrafficView::closingBlind(m,o,cmd,t,delay)) return true;
  }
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
      if(plan_.parked && plan_.parked->id==o.id &&
         ((phase_==Phase::dock && dock_==Dock::finish) || phase_==Phase::settle)){
        if(!ParkedApproach::aligned(m.base.heading(),m.omega.z()) ||
           plan_.parked->margin(o,p,t)<ParkedApproach::rolling) return true;
        continue;
      }
      const double distance=o.separation(p,t+dt);
      if(distance<kRadius+.045 && distance<o.separation(start,t+dt)-.003) return true;
    }
    if((phase_==Phase::drive || phase_==Phase::turn || phase_==Phase::look || phase_==Phase::dock) &&
       !planner_.standable(p) && w_.clear(p)<.34 &&
       w_.clear(p)<w_.clear(start)-.005) return true;
  }
  if((phase_==Phase::drive || phase_==Phase::wait) && !cmd.isZero())
    for(const auto& o:tracks)
      if(o.crossesStop(start,m.velocity.head<2>(),cmd,t,
                       std::clamp(t-m.t,0.,.06)+cfg_.drive_delay)) return true;
  return false;
}

bool RouteHold::safe(const Motion& m,const std::vector<Track>& tracks,double t,bool preview) const {
  const bool fast=cruise_ || preview;
  if((active() && t>=until_) || tracks.empty() || m.velocity.head<2>().norm()>(fast?3.08:1.75) ||
     std::abs(m.omega.z())>3.2) return false;
  // Test the complete braking segment against all tracks, including
  // unseen footprints. Cover motion between prediction samples too.
  const V2 drift=(fast?.25:.14)*m.velocity.head<2>();
  for(const auto& o:tracks){
    const double pad=(fast?.19:.09)+.05*o.v.norm();
    for(int i=0;i<=15;++i){
      const double h=.1*i;
      const V2 d=o.position(t+h)-m.base.xy();
      const double u=std::clamp(d.dot(drift)/std::max(1.e-8,drift.squaredNorm()),0.,1.);
      if((d-u*drift).norm()<kRadius+o.radius+pad) return false;
    }
  }
  return true;
}

// While observing a departure, a transient predicted footprint can
// change a direct path into a long detour back through the gate beside
// us. Keep the stationary sight check alive for a few more exposures.
// The old route is never driven while it is obstructed.
bool RouteHold::checkReversal(const Plan& route,const Plan& detour,const Motion& m,
                              const std::vector<Track>& tracks,double t,double view_start){
  if(!route.valid() || route.crossing || route.parked || route.approach || route.departure ||
     route.yielding || !detour.valid() || !detour.crossing || detour.crossing->upright() ||
     detour.yielding || !(detour.estimate-route.estimate>4.0) ||
     !(view_start>=0. && t>=view_start && t-view_start<4.) ||
     !(m.velocity.norm()<.10 && std::abs(m.omega.z())<.15) ||
     !((m.base.xy()-detour.crossing->entry).norm()<.32)) return false;
  const V2 ahead=route.points.back().p-m.base.xy();
  const V2 back=detour.crossing->exit-detour.crossing->entry;
  if(!(ahead.norm()>1.35 && back.dot(ahead)<-.54*back.norm()*ahead.norm()) ||
     !safe(m,tracks,t)) return false;
  if(active()) return at_exit_;
  for(const auto& o:tracks){
    const V2 delta=o.p-m.base.xy();
    if(o.id<=0 || o.unseen || o.hits<4 || !(t>=o.stamp && t-o.stamp<.52) ||
       !(o.v.norm()>.22 && delta.norm()<5.5 && delta.dot(ahead)>0.)) continue;
    at_exit_=true;
    until_=std::min(t+1.45,view_start+4.);
    return true;
  }
  return false;
}

// The approaching car can momentarily close the open end of a
// measured return lane. A new path straight through the middle would
// then follow the car back across the intersection. Brake in sight of
// the turn for a bounded time and run the full search on every scan.
bool RouteHold::checkLane(const Plan& route,const Plan& detour,const ReversingLane& lane,
                          const Motion& m,const std::vector<Track>& tracks,double t){
  if(!route.around_lane || route.points.size()<2 || detour.points.size()<2 ||
     detour.yielding || detour.approach || detour.departure || detour.crossing ||
     tracks.size()!=1 || (active() && (at_exit_ || !cruise_))) return false;
  const V2 start=m.base.xy(),goal=route.points.back().p;
  if((goal-detour.points.back().p).norm()>.05 || !lane.separates(start,goal,t) ||
     !safe(m,tracks,t,true)) return false;
  const auto& o=tracks.front();
  const V2 axis=(lane.b-lane.a).normalized(),mid=.5*(lane.a+lane.b);
  const V2 n=std::copysign(1.,(goal-mid).dot(normal(axis)))*normal(axis);
  const double half=.5*(lane.b-lane.a).norm();
  const V2 view=(m.sensor.q*V3::UnitZ()).head<2>(),face=o.p-start;
  const V2 stopped=Eigen::Rotation2Dd(.14*m.omega.z())*view;
  if(o.id<=0 || o.hits<5 || o.unseen || o.split_axis>=0 ||
     !(t>=o.stamp && t-o.stamp<.18 && face.norm()<2.55) ||
     std::abs((o.p-mid).dot(n))>.28 || std::abs((o.p-mid).dot(axis))>half+.30 ||
     !(stopped.dot(face)>.70*stopped.norm()*face.norm()) ||
     (mid-start-.25*m.velocity.head<2>()).dot(n)<kRadius+std::max(.48,o.radius)+.16)
    return false;
  // Measure the actual intersection on each polyline, independent of
  // waypoint spacing and of the order in which the ends were observed.
  const auto margin=[&](const Plan& path){
    for(size_t i=1;i<path.points.size();++i){
      const V2 a=path.points[i-1].p-mid,b=path.points[i].p-mid;
      if(a.dot(n)<0. && b.dot(n)>=0.){
        const V2 q=a-(b-a)*(a.dot(n)/(b-a).dot(n));
        return std::abs(q.dot(axis))-half;
      }
    }
    return std::numeric_limits<double>::infinity();
  };
  const double old=margin(route);
  if(!(old>=.90 && old<=2.55 && margin(detour)<.48)) return false;
  if(!active()){
    cruise_=true;
    until_=t+1.15;
  }
  return true;
}

bool RouteHold::wait(const Plan& route,const Plan& detour,const Motion& m,
                     const std::vector<Track>& tracks,double t,bool flat_brake){
  if(!route.crossing || route.crossing->upright() || route.yielding ||
     !detour.valid() || !detour.crossing || detour.crossing->gate==route.crossing->gate ||
     detour.estimate-route.estimate<1.6) return false;
  if(active()) return safe(m,tracks,t);
  const V2 ahead=route.crossing->entry-m.base.xy();
  const V2 view=(m.sensor.q*V3::UnitZ()).head<2>();
  // A brief sweep of a neighbouring entrance can temporarily rule out
  // both nearby passages. Before committing to a long reversal, brake
  // on a verified level chord and re-evaluate on each fresh scan.
  const bool fast=ahead.norm()>2.65 || m.velocity.head<2>().norm()>1.75;
  if(fast && (!flat_brake || ahead.norm()<2.05 || ahead.norm()>4.25 ||
              detour.estimate-route.estimate<4. ||
              (m.velocity.head<2>().norm()>=1.10 && ahead.dot(m.velocity.head<2>())<1.)))
    return false;
  if(ahead.norm()<.80 || !safe(m,tracks,t,fast)) return false;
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
    if(fast){
      const V2 towards=o.position(t)-m.base.xy();
      const V2 stopped=Eigen::Rotation2Dd(.14*m.omega.z())*view;
      if(o.hits<4 || t-o.stamp>.18 || !visible(towards) ||
         stopped.dot(towards)<.65*stopped.norm()*towards.norm()) continue;
    }
    // Do not reset the deadline when a new scan reaffirms the block.
    cruise_=fast;
    until_=t+(fast?1.15:1.45);
    return true;
  }
  return false;
}

Command Navigator::update(const Motion& m,const Perception& scene,const Gimbal& g,double t,
                          const std::vector<Track>& peers){
  Command cmd;
  keep_bearing_=false;
  view_age_.reset();
  withdrawal_veto_=nullptr;
  const bool after_hold=check_wall_ && phase_==Phase::cross && last_t_>=0. && t-last_t_>.38;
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
  if(cfg_.fixed_fold) return fixedDrive(m,scene,g,t,dt,tracks);
  if(stopped_observation_){
    auto& watch=*stopped_observation_;
    if(phase_==Phase::plan && !near_walls_ && !transit_ && g.raisedForView() &&
       watch.observe(p,tracks,t) && watch.stamp>=watch.began){
      departure_=watch.history;
      departure_.resume(t);
    }
    stopped_observation_.reset();
  }
  if(scan_arc_.active()){
    if(!plan_.parked || near_walls_ || transit_ || !cfg_.sweep) scan_arc_={};
    else{
      auto stroke=ParkingScan::Stroke::exit;
      if((parked_>=0. && handoff_.scanned>=2) || scan_arc_.exit.stage>=2)
        stroke=ParkingScan::Stroke::return_face;
      else if(phase_==Phase::settle && !handoff_.scanned) stroke=ParkingScan::Stroke::first_face;
      scan_arc_.update(g,t,stroke);
    }
  }
  bool withdrawing=false;
  if(cfg_.field_grade && phase_==Phase::wait && !near_walls_ && !transit_ &&
     departure_.retainWarning(g,p,t)){
    // Keep the parked face's closing direction through an interrupted
    // view. A fresh, raised view and all retreat checks must run again.
    last_.setZero();
    withdrawal_veto_="HEAD_RATE";
    detail_="WAIT_HEAD";
    return {};
  }
  if(detail_=="WAIT_HEAD") detail_.clear();
  if(!near_walls_ && !transit_ && g.raisedForView() &&
     (phase_==Phase::drive || phase_==Phase::dock || phase_==Phase::settle ||
      phase_==Phase::wait || phase_==Phase::plan)){
    if(auto motion=departure_.observe(plan_.parked,p,tracks,t,cfg_.field_grade)){
      if(cfg_.field_grade) recent_lane_.leaving(*motion,p,t);
      tracks.push_back(*motion);
      if(phase_!=Phase::wait) set(Phase::wait,t);
      detail_="PARKED_MOVED";
      withdrawing=true;
    }
  } else departure_={};
  if(scan_arc_.interrupted>=0. && !withdrawing &&
     (phase_==Phase::dock || phase_==Phase::settle)){
    last_.setZero();still_=parked_=-1.;handoff_={};
    return {};
  }
  if(cfg_.field_grade && scan_arc_.active() && plan_.parked &&
     ((phase_==Phase::dock && dock_==Dock::finish) || phase_==Phase::settle) &&
     g.raisedForView() && tracks.size()==1 && v.norm()<.38 &&
     ParkedApproach::aligned(m.base.heading(),m.omega.z()) &&
     recheck_.hold(*plan_.parked,tracks.front(),t)){
    if(phase_==Phase::settle && last_.isZero() && (requested_-p).norm()<.032){
      scan_arc_.exit.observe(*plan_.parked,tracks.front(),m,g.joints,t,
                            parked_>=0.?&handoff_:nullptr);
      if(scan_arc_.exit.stage) handoff_={};
    } else scan_arc_.exit={};
    detail_="PARKED_RECHECK";
    still_=parked_=-1.;
    last_.setZero();
    return {};
  }
  if(detail_=="PARKED_RECHECK"){
    recheck_={};detail_.clear();
  }
  if(scan_arc_.exit.stage){
    if(phase_!=Phase::settle || !plan_.parked || tracks.size()!=1 ||
       !last_.isZero() || (requested_-p).norm()>=.032)
      scan_arc_.exit={};
    else scan_arc_.exit.observe(*plan_.parked,tracks.front(),m,g.joints,t);
  }
  if(cfg_.field_grade && cfg_.sweep && plan_.parked && tracks.size()==1 &&
     !scan_arc_.active() && !near_walls_ && !transit_ && !g.spinning && g.raisedForView() &&
     ((phase_==Phase::dock && dock_==Dock::finish) || phase_==Phase::settle) &&
     ParkedApproach::aligned(m.base.heading(),m.omega.z()))
    approach_face_.observe(*plan_.parked,tracks.front(),p,t);
  else approach_face_={};
  // Losing the last view halfway through the stationary dwell must not
  // cause a blind BACK_OFF from an already achieved pose. Never release
  // a nonzero command under this rule. Use the normal stop criteria.
  const auto stopComplete=[&](bool correct,bool tilted){
    const bool at_rest=parked_>=0 && correct && v.norm()<.028 && std::abs(m.omega.z())<.065;
    const bool stopped=stable(at_rest,.14) && t-parked_>=(tilted?.66:.26);
    if(!cfg_.field_grade || !plan_.parked || !cfg_.sweep || parked_<0.) return stopped;
    // A stop next to a measured face relinquishes all motion control.
    // Keep observing while the normal speed dwell runs, then release
    // only if the unfiltered edges corroborate a stationary neighbour.
    const bool broad=tracks.size()==1 && handoff_.stationary(*plan_.parked,tracks.front(),parked_,t);
    bool frontal=false;
    // Verify both parties over the same interval of measured rest.
    // A rolling scan, a resumed correction or a new brake restarts
    // the five-view check. No result can be sent before both dwells.
    if(at_rest && !scan_arc_.active() && !g.spinning)
      frontal=handoff_.head_on.ready(*plan_.parked,tracks,p,
                                     std::max(parked_,still_),t,approach_face_);
    else handoff_.head_on={};
    bool ready=broad || frontal;
    if(scan_arc_.active()){
      const bool visible=handoff_.reacquired(wrap(g.joints.yaw),g.joints.dyaw,broad,
                                            scan_arc_.exit.stage==3);
      const auto& face=*plan_.parked;
      double front=0.;
      if(visible){
        const auto& strip=tracks.front().strip;
        front=face.sign>0.?strip.high[face.axis]:-strip.low[face.axis];
      }
      ready=handoff_.confirmReturn(visible,front);
    }
    if(!ready){
      if(stopped) detail_="HANDOFF_VIEW";
      return false;
    }
    if(detail_=="HANDOFF_VIEW") detail_.clear();
    return stopped;
  };
  // Explicit cancellation, interruption or lost trust discards all
  // evidence. Only a successful, verified parking stop can start this
  // read-only observation, with no drive or independent sweep request.
  const auto release=[&](){
    std::optional<ParkingObservation> observation;
    if(cfg_.field_grade && cfg_.sweep && plan_.parked && !transit_ && !near_walls_ &&
       tracks.size()==1 && tracks.front().id==plan_.parked->id)
      observation=ParkingObservation{*plan_.parked,departure_,p,t,tracks.front().stamp};
    cancel();
    stopped_observation_=std::move(observation);
  };
  // The tilt watchdog above needs 660 ms. Its zero-only dwell used to
  // expire at 550 ms even while the original track was still valid.
  if(plan_.parked && phase_==Phase::settle && parked_>=0 && t-parked_<=.72 &&
     last_.isZero() && !level_stop_ && !slope_stop_ && g.ready(true) && v.norm()<.085 &&
     std::abs(wrap(goal_->yaw-m.base.heading()))<.035 && (requested_-p).norm()<.032 &&
     ParkedApproach::aligned(m.base.heading(),m.omega.z()) && plan_.parked->stationaryHold(tracks,t)){
    cmd.rest=true;detail_="PARKED_BRAKE";
    if(stopComplete(true,(m.base.q*V3::UnitZ()).head<2>().norm()>.010)){
      cmd.success=true;release();
    }
    return cmd;
  }
  const auto dockingAim=[&]()->V2{
    if(!plan_.parked || goalOffset()>.0001) return goal_->p;
    return planner_.besideAim(*plan_.parked,goal_->p,tracks,t);
  };
  // A lost clearance certificate in a narrow parking slot is a
  // reason to test the withdrawal now. The standard wait strategy
  // would otherwise spend the next two scans stopped in the lane.
  // Only a live return from the same car is allowed to request the
  // immediate replan. It grants no clearance by itself.
  const auto interruptedParking=[&](const char* reason){
    const bool retest=cfg_.field_grade && tracks.size()==1 && !near_walls_ &&
        !transit_ && g.raisedForView() && v.norm()<.45 &&
        plan_.parked && plan_.parked->id==tracks.front().id &&
        tracks.front().hits>=8 && !tracks.front().unseen &&
        t>=tracks.front().stamp && t-tracks.front().stamp<.18 &&
        (p-tracks.front().p).norm()<1.20 &&
        (tracks.front().departing || !tracks.front().parked() ||
         plan_.parked->sign*tracks.front().last_step[plan_.parked->axis]>.015 ||
         plan_.parked->sign*tracks.front().brake_hint[plan_.parked->axis]>.14);
    set(retest?Phase::plan:Phase::wait,t);
    last_.setZero();detail_=reason;
    return !retest;
  };
  const auto fresh_parked=[&]{
    return plan_.parked && std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
      return o.id==plan_.parked->id && o.shapeKnown() && !o.unseen &&
             t>=o.stamp && t-o.stamp<=.23;
    });
  };
  if(plan_.parked && ((phase_==Phase::dock && dock_==Dock::finish) ||
                     (phase_==Phase::settle && parked_<0.)) &&
     ((dock_sweep_ && !g.spinning) || !fresh_parked())){
    if(interruptedParking("PARKED_VIEW")) return {};
  }
  if(plan_.parked && ((phase_==Phase::dock && dock_==Dock::finish) || phase_==Phase::settle) &&
     (!ParkedApproach::aligned(m.base.heading(),m.omega.z()) ||
      !planner_.besideClear(*plan_.parked,p,goal_->p,tracks,t))){
    if(interruptedParking("PARKED_CLEARANCE")) return {};
  }
  // A stop during SETTLE need not change phase. Report the interlock
  // only while it is applied, not on the subsequent successful action.
  // The brake counter and the previously published samples retain it.
  if(detail_=="STALE_INPUT" || detail_=="BRAKING" ||
     (detail_=="PREDICTED_COLLISION" && phase_!=Phase::wait)) detail_.clear();
  const auto final_error=(goal_->p-p).norm();
  const V3 up=m.base.q*V3::UnitZ();
  const double xy=up.head<2>().norm();
  // A full route can select a gate many metres in advance. While
  // still on open ground, keep observing and yielding to traffic.
  // Exclude the final approach, the interlock and the whole passage.
  const bool far_gate=transit_ && phase_==Phase::drive && !near_walls_ &&
      !plan_.approach && !plan_.departure && !plan_.yielding && !limited_spin_ &&
      left_>3.10 && (transit_->entry-p).squaredNorm()>3.10*3.10;
  if(delayed_trail_){
    if(cfg_.field_grade && !near_walls_ && !transit_ && xy<.042 &&
       recent_lane_.restore(*delayed_trail_,tracks,t)) ++restored_trails_;
    delayed_trail_.reset();
  }
  if(cfg_.field_grade && !near_walls_ && (!transit_ || far_gate) && xy<.065)
    for(const auto& car:tracks) recent_lane_.observe(car,t);
  const Track* const crossing_car=cfg_.field_grade?
      CrossingQueue::conflict(tracks,p,goal_->p,t):nullptr;
  if(crossing_car && xy<.045 && (goal_->p-crossing_car->p).squaredNorm()<2.8*2.8){
    crossing_queue_.observe(*crossing_car,t);
    reversal_.observe(*crossing_car,t);
  } else if(cfg_.field_grade && !crossing_car && tracks.size()>1 && xy<.045 &&
            !near_walls_ && !transit_ && !plan_.parked && watch_start_<0.){
    reversal_.observeNearGoal(tracks,goal_->p,t);
  }
  const Track* const near_goal=cfg_.field_grade && watch_start_>=0.?
      CrossingQueue::watchTarget(tracks,p,goal_->p,t):nullptr;
  // After a crossing, a dense frontal strip can replace the disk on
  // one side of a stopped car. Only annotate the local control copy.
  // A fresh sighting is required on every tick. Neither the track nor
  // its complete reversal reserve is changed for the next exposure.
  if(cfg_.field_grade && watch_start_>=0. && !near_walls_ && !transit_ &&
     !plan_.parked && final_error<1.48 && xy<.040 && goalOffset()<.0001 &&
     g.raisedForView() && !g.spinning && v.norm()<1.10 &&
     (phase_==Phase::wait || phase_==Phase::drive || phase_==Phase::plan ||
      phase_==Phase::settle)){
    // Continue collecting real exposures during a look at a distant
    // hazard. A local face may only be applied when that car again
    // passes the complete conflict or attention check.
    for(auto& o:tracks){
      if(o.confirmedFace(t) || o.shapeKnown()) continue;
      const bool apply=&o==(crossing_car?crossing_car:near_goal);
      if(!apply && (phase_!=Phase::wait || plan_.error!="GOAL_OCCUPIED" ||
                    !CrossingQueue::sharedView(tracks,p,o,t))) continue;
      if(auto face=stopped_edge_.observe(o,p,goal_->p,t); apply && face) o.face=*face;
    }
  } else stopped_edge_={};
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
  const auto distantOnly=[&](const V2& end){
    return std::all_of(tracks.begin(),tracks.end(),[&](const auto& o){
      return cfg_.field_grade && StopLoad::distant(o,p,end,t);
    });
  };
  const auto quietLanding=[&]{
    return std::all_of(tracks.begin(),tracks.end(),[&](const auto& o){
      return StopLoad::beside(o,p,goal_->p,t) ||
             (cfg_.field_grade && StopLoad::distant(o,p,goal_->p,t));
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
    const bool finished=!g.raisedForView() || near_walls_ || t-entered_>1.35 ||
        (reached && v.norm()<(tight?.045:.08));
    const bool retry=look_recheck_>=0.;
    const bool fresh=retry ? scene.stamp>look_recheck_ && scene.departureAge(delta,t)<=.36 :
        delta.norm()<=(tight?.018:.05) || scene.departureAge(delta,t)<=.46;
    const bool blocked=!fresh || !planner_.viewShift(p,turn_point_,m.base.heading()) ||
        risk(m,cmd.world,tracks,t);
    // A scan update at a cell edge can invalidate a side step before
    // its very first command. Keep the stopped chassis still for up to
    // two more scans. A new observation must verify the entire shift.
    // Never resume a lost view mid-manoeuvre or reset the timeout.
    const bool stationary=last_.isZero() && v.norm()<.08 && std::abs(m.omega.z())<.09 &&
        tracks.empty() && t-entered_<=.28;
    if(finished || ((retry || blocked) && !stationary)){
      set(Phase::plan,t);cmd.world.setZero();
    } else if(blocked){
      look_recheck_=scene.stamp;
      detail_="LOOK_RECHECK";
      cmd.world.setZero();
    } else if(retry){
      look_recheck_=-1.;
      detail_.clear();
    }
    last_=cmd.world;
    return cmd;
  }
  // The planner can find a different way to the destination just as a
  // crossing vehicle turns. Test the original exit first until the body
  // clears the lane. A replan is never evidence for a safe continuation.
  if(cfg_.field_grade && cfg_.sweep && phase_==Phase::drive && crossing_queue_.crossingAt(t)){
    const char* blocked=nullptr;
    if(transit_ || near_walls_ || limited_spin_ || grade_turn_ || !plan_.valid() ||
       plan_.parked || plan_.approach || plan_.departure) blocked="route";
    else if(view_wait_>=0. || !g.raisedForView() || g.spinning) blocked="view";
    else if(xy>=.040 || !roomToSpin()) blocked="footprint";
    else if(!crossing_car || CrossingQueue::conflict(tracks,p,crossing_queue_.exit(),t)!=crossing_car)
      blocked="tracks";
    else {
      const auto& car=*crossing_car;
      const double delay=cfg_.drive_delay+std::clamp(t-m.t,0.,.06);
      auto exit=crossing_queue_.clearing(p,v,last_,car,t,cfg_.speed,delay,dt,&blocked);
      if(exit){
        if(scene.blindTime(exit->command,t)>=.24) blocked="exposure";
        else if(risk(m,exit->command,tracks,t)) blocked="braking";
        else if(TrafficView::closingBlind(m,car,exit->command,t,delay)) blocked="stale";
        else if(!planner_.spinSegment(p,crossing_queue_.exit()) ||
                !planner_.spinSegment(p,p+.25*v)) blocked="chord";
        else if(auto rate=CrossingWatch{crossing_queue_.exit(),exit->look}.rate(m)){
          cmd.world=exit->command;
          spin_command_=cmd.yaw_rate=*rate;
          detail_="CLEAR_BYPASS";
          last_=cmd.world;
          return cmd;
        } else blocked="look";
      }
    }
    if(blocked){
      last_crossing_block_=blocked;
      crossing_block_at_=t;
    }
  }
  // When a vehicle starts crossing late, the old transverse velocity
  // can be the only way out of its lane. Recompute the clearance rollout
  // every tick before accepting a turn that would stop in the crossing.
  // Respect the usual blind-sector, braking and spinning interlocks.
  if(cfg_.field_grade && cfg_.sweep && phase_==Phase::drive && !transit_ &&
     !near_walls_ && !limited_spin_ && !grade_turn_ && !route_hold_.active() &&
     view_wait_<0. && !plan_.approach && !plan_.yielding && !plan_.parked &&
     xy<.043 && left_>2.1 && v.squaredNorm()>1.85*1.85 &&
     g.raisedForView() && !g.spinning && tracks.size()==1 && roomToSpin() &&
     (clearing_since_<0. || (t-clearing_since_<.72 && tracks.front().id==clearing_id_))){
    const auto& car=tracks.front();
    const double delay=cfg_.drive_delay+std::clamp(t-m.t,0.,.06);
    auto exit=CrossingExit::choose(w_,planner_,p,v,last_,goal_->p,car,t,delay,cfg_.speed,
        [&](const V2& u){
          return scene.blindTime(u,t)<.20 && !risk(m,u,tracks,t) &&
                 !TrafficView::reversal(m,car,u,t,delay) &&
                 !TrafficView::closingBlind(m,car,u,t,delay);
        });
    if(exit){
      if(clearing_since_<0.){clearing_since_=t;clearing_id_=car.id;}
      cmd.world=*exit;
      const V2 low=(m.sensor.q*V3::UnitZ()).head<2>();
      const V2 look=(car.position(t)-p).normalized()+exit->normalized();
      if(look.norm()>.30 && low.norm()>.32){
        const double error=std::atan2(normal(low).dot(look),low.dot(look));
        cmd.yaw_rate=std::clamp(6.8*error-.70*m.omega.z(),-3.4,3.4);
        spin_command_=cmd.yaw_rate;
      }
      detail_="CLEAR_LANE";
      last_=cmd.world;
      return cmd;
    }
  }
  if(clearing_since_>=0.) set(Phase::plan,t);
  const V2 withdrawal=departure_.withdrawalSide(p,t);
  if(phase_==Phase::wait && !withdrawing && withdrawal.isZero() && t-entered_>.20 &&
     (detail_!="CLEAR_PARKING" || t-entered_>1.05))
    set(Phase::plan,t);
  // Reconsider a closing track as soon as another exposure is available.
  // Waiting three frames can commit the chassis to the wrong side of a post.
  const bool closing=std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
    const V2 relative=o.position(t)-p;
    return o.stamp>planned_scan_ && relative.squaredNorm()<3.6*3.6 &&
           o.v.squaredNorm()>.06 && relative.dot(o.v)<-.15;
  });
  const bool yielding=plan_.yielding && (tracks.empty() || scene.stamp>planned_scan_);
  const auto beginDock=[&](const V2& pivot){
    dock_sweep_=false;
    turn_point_=pivot;
    heading_=m.base.heading();
    dock_=Dock::approach;
    bend_.reset();
    set(Phase::dock,t);
  };
  if(route_hold_.active() && scene.stamp<=planned_scan_ && g.raisedForView() &&
     (!g.spinning || route_hold_.atExit()) &&
     route_hold_.safe(m,tracks,t) && !risk(m,V2::Zero(),tracks,t)) return cmd;
  if(phase_==Phase::plan || (phase_==Phase::drive && (yielding || route_hold_.active() ||
      (!tracks.empty() && (t-planned_>.28 || (closing && t-planned_>=.09)))))){
    auto begin=Clock::now();
    const bool price_traffic=cfg_.field_grade && !transit_ && !near_walls_ &&
        !plan_.parked && watch_start_<0. && xy<.045 && goalOffset()<.0001;
    const auto* lane=price_traffic?reversal_.lane(t):nullptr;
    const auto section=price_traffic && !lane?reversal_.repeatedSection(t):std::nullopt;
    const int excluded_gate=recent_exit_.exclusion(p,t,avoid_);
    auto next=planner_.plan(p,goal_->p,tracks,t,excluded_gate,m.base.heading(),goal_->yaw,
                            t-began_,section?&*section:lane);
    const Plan* prior=phase_==Phase::drive && plan_.valid()?&plan_:nullptr;
    decision_={};
    decision_.tracks=int(tracks.size());
    decision_.candidate=next.firstGate();
    decision_.live=next.valid()?next.estimate:-1.;
    decision_.reason="special";
    // The normal terminal projection can move a goal by millimetres.
    // Compare both searches at the same projected pose. Docking, withdrawal
    // and the specialised crossing manoeuvres retain their own arbitration.
    if(!near_walls_ && !withdrawing && withdrawal.isZero() && watch_start_<0. &&
       !next.around_lane && !plan_.parked)
      planner_.stabilize(next,prior,cursor_,route_memory_,decision_,p,goal_->p,tracks,
                         t,avoid_,excluded_gate,m.base.heading(),goal_->yaw,t-began_);
    // A neighbouring parked body can block rotation without covering
    // the requested pose. Keep goal_ unchanged. Use the normal full
    // footprint planner up to the pivot and only slide after alignment.
    if(next.error=="GOAL_OCCUPIED" && goalOffset()<.0001 && !near_walls_){
      if(auto face=planner_.beside(goal_->p,goal_->yaw,tracks,t)){
        auto staged=planner_.plan(p,face->pivot,tracks,t,excluded_gate,m.base.heading(),goal_->yaw,t-began_);
        if(staged.valid() && !staged.approach && !staged.yielding){
          staged.approach=face->pivot;
          staged.parked=face;
          next=std::move(staged);
        }
      }
    }
    // A temporary reservation at the destination can change the cost
    // of the last metre on every scan. If a normal crossing to a safe
    // intermediate stop is still competitive, prefer the original gate
    // before committing to a reversal on the other side of the field.
    const bool changing_gate=transit_ && next.crossing && !transit_->upright() &&
        next.crossing->gate!=transit_->gate;
    const bool remote=next.valid() && next.crossing && !next.crossing->upright() &&
        (next.crossing->grade_cost>0. || changing_gate) && !next.yielding && !next.approach;
    if(cfg_.field_grade && (next.error=="GOAL_OCCUPIED" || remote) && !near_walls_ &&
       !plan_.parked && goalOffset()<.0001 && !tracks.empty()){
      auto stage=planner_.busyApproach(p,goal_->p,tracks,t,excluded_gate,m.base.heading(),goal_->yaw,t-began_);
      if(stage.valid() && (!remote || (stage.crossing && !stage.yielding &&
          stage.crossing->gate!=next.crossing->gate && stage.estimate<=next.estimate+.55)))
        next=std::move(stage);
    }
    // Do not commit to a climb or a race across a recently occupied lane
    // for the last few metres. Move only along a verified level chord and
    // re-evaluate on each scan. A prolonged obstruction still gets the
    // ordinary full detour search. Never restart this budget on a replan.
    watch_.reset();
    if(cfg_.field_grade && cfg_.prefer_level && cfg_.sweep && !cfg_.shortest &&
       !tracks.empty() && !near_walls_ &&
       !transit_ && !next.crossing && !next.departure && !next.approach &&
       !plan_.parked && goalOffset()<.0001 && xy<.045 && destination>=0 &&
       w_.terrain[destination].slope<.045 && (next.valid() || next.error=="GOAL_OCCUPIED") &&
       g.raisedForView() && !g.spinning && roomToSpin()){
      // A temporary stage can be shorter than the complete bypass.
      // Retain the cost already measured on a previous exposure. It
      // cannot extend the maximum beyond one climb and descent.
      if(watch_start_<0.) watch_budget_=0.;
      const double current=CrossingWatch::budget(w_,next,p,goal_->p);
      const double budget=std::max(watch_budget_,current);
      // A temporary approach can point straight back up the ramp
      // while the last observed reversal still covers the flat path.
      // Stay on the visible shoulder for at most one such reservation.
      // Never renew the timer, and release a complete level route at
      // the ordinary deadline even if a car remains nearby.
      const bool partial=next.yielding || !next.valid() || current>3.60;
      // A nearly expired reservation can still force a temporary
      // route back up the slope. Keep the shoulder for one additional
      // braking interval when the car has stopped near the goal. The
      // bound stays relative to the first wait, independent of replans.
      const bool stopped=std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
        return o.observedStop(t) && (o.p-goal_->p).norm()<1.60 &&
               !o.returnSweep(t).isZero();
      });
      const double limit=budget+(partial && budget>3.60?(stopped?2.85:2.15):0.);
      // Start following the level route as soon as its reachable
      // portion is clear. A partial, uphill or stale plan cannot end
      // this watch. Keep the reverse-lane veto on every command.
      const bool depart=stopped && tracks.size()==1 && !partial && watch_start_>=0. &&
          tracks.front().moving_stamp+Track::return_time-t<=.55 &&
          t-tracks.front().stamp<=.15 && v.norm()<.65;
      if(auto view=CrossingWatch::pick(p,goal_->p,tracks,t);
         view && !depart && (watch_start_<0. || t-watch_start_<limit)){
        const V2 end=view->stop;
        const int start=w_.cell(p);
        const auto level=[&](const V2& q){
          const int j=w_.cell(q);
          return j>=0 && w_.terrain[j].slope<.055 &&
                 std::abs(w_.terrain[j].z-w_.terrain[start].z)<.032;
        };
        if(start>=0 && level(p) && level(goal_->p) && level(end) &&
           planner_.spinSegment(p,p+.23*v) && planner_.spinSegment(p,end)){
          auto leg=planner_.plan(p,end,tracks,t,excluded_gate,m.base.heading(),m.base.heading(),t-began_);
          if(leg.valid() && !leg.crossing && !leg.approach && !leg.departure &&
             leg.points.back().s<=(end-p).norm()+.10 &&
             std::all_of(leg.points.begin(),leg.points.end(),[&](const auto& a){return level(a.p);})){
            leg.yielding=true;
            leg.lane.reset();
            watch_=view;watch_budget_=budget;
            if(watch_start_<0.) watch_start_=t;
            next=std::move(leg);
          }
        }
      }
    }
    // Try the other end of a measured crossing on the same floor.
    // Reuse the normal swept planner with the actual traffic. A short
    // shoulder or exit point must never complete the requested goal.
    if(cfg_.field_grade && watch_start_>=0. && cfg_.sweep && !transit_ && !near_walls_ &&
       !plan_.parked && (crossing_queue_.staged() ||
       (!next.crossing && !next.approach && !next.departure)) &&
       goalOffset()<.0001 && g.raisedForView() && !g.spinning && crossing_car &&
       xy<.045 && w_.cell(p)>=0 && destination>=0 && roomToSpin()){
      const auto& car=*crossing_car;
      const double height=w_.terrain[w_.cell(p)].z;
      const auto level=[&](const V2& q){
        const int i=w_.cell(q);
        return i>=0 && w_.terrain[i].slope<.055 &&
               std::abs(w_.terrain[i].z-height)<.030;
      };
      const auto chord=[&](const V2& end){
        if(!planner_.spinSegment(p,end)) return false;
        const int n=std::max(1,int(std::ceil(2.*(end-p).norm()/w_.res)));
        for(int i=0;i<=n;++i) if(!level(p+(end-p)*double(i)/n)) return false;
        return true;
      };
      if(level(p) && level(goal_->p) && planner_.spinSegment(p,p+.23*v)){
        auto step=crossing_queue_.choose(p,v,goal_->p,car,t,cfg_.speed,cfg_.drive_delay,chord,&w_);
        if(!step && final_error>1.45) step=crossing_queue_.shelter(p,v,car,t);
        // After clearing a repeatedly observed lane, the destination
        // may still be inside its reversal reserve. Keep the car and
        // the final run in view from the far side instead of stopping
        // in the lane or spinning away from the next exposure.
        if(!step && (next.error=="GOAL_OCCUPIED" || next.yielding) &&
           final_error<1.55 && v.norm()<1.25 && car.hits>=6 && car.id>0 &&
           !car.unseen && t>=car.stamp && t-car.stamp<.29 && car.moving_stamp>=0. &&
           t-car.moving_stamp<2.25 && car.inbound.norm()>.43 && car.radius>=.32){
          const V2 axis=car.inbound.normalized();
          const V2 out=std::copysign(1.,(goal_->p-car.p).dot(normal(axis)))*normal(axis);
          const double distance=(goal_->p-car.p).dot(out);
          const double along=(goal_->p-car.p).dot(axis);
          const double pad=kRadius+std::max(.46,car.radius)+.27;
          if(std::abs(along)<1.62 && distance>.71 && distance<1.05 &&
             (p-car.p).dot(out)>distance-.06 && (p-goal_->p).dot(out)>-.075){
            const V2 end=goal_->p+(pad-distance)*out;
            const V2 look=.6*goal_->p+.40*car.p;
            if((end-p).norm()<1.36 && chord(end))
              step=CrossingQueue::Step{end,look,false};
          }
        }
        // A short, parallel approach can use six recent face exposures
        // even when the final incoming velocity is poorly conditioned.
        // The same live crossing planner checks the complete chord.
        if(!step && next.error=="GOAL_OCCUPIED" && tracks.size()==1){
          const auto slide=CrossingQueue::alongFace(p,v,goal_->p,car,t);
          if(slide && chord(slide->end)) step=slide;
        }
        if(step && CrossingQueue::conflict(tracks,p,step->end,t)==crossing_car){
          auto leg=planner_.crossingStep(p,step->end,goal_->p,tracks,t);
          if(leg.valid()){
            leg.bypassing=step->across;
            if(step->across) crossing_queue_.crossing(step->end,p,t);
            else if(final_error>1.45) crossing_queue_.shoulder(step->end);
            watch_=CrossingWatch{step->end,step->look,false,step->prepare};
            next=std::move(leg);
          }
        }
      }
    }
    // No single-car opening is available. A blocked destination can
    // still have a short waiting line on this side of the traffic.
    // Verify the entire straight segment with the real goal reserved,
    // then ask the ordinary planner for that same leg with all tracks.
    if(cfg_.field_grade && cfg_.sweep && cfg_.prefer_level && !cfg_.shortest &&
       watch_start_>=0. && next.error=="GOAL_OCCUPIED" && !crossing_car &&
       !plan_.parked && !near_walls_ && !transit_ && goalOffset()<.0001 &&
       !withdrawing && withdrawal.isZero() && g.raisedForView() && !g.spinning &&
       xy<.040 && roomToSpin() && planner_.spinSegment(p,p+.22*v)){
      if(auto stage=CrossingQueue::parallelWait(p,v,goal_->p,tracks,t)){
        const V2 delta=stage->end-p;
        const int start=w_.cell(p);
        bool level=start>=0 && planner_.spinSegment(p,stage->end) &&
                   scene.departureAge(delta,t)<.34;
        for(int i=0;level && i<=12;++i){
          const V2 q=p+(double(i)/12.)*delta;
          const int k=w_.cell(q);
          level=k>=0 && w_.terrain[k].slope<.045 &&
                std::abs(w_.terrain[k].z-w_.terrain[start].z)<.025 &&
                CrossingQueue::levelWheels(w_,q);
        }
        if(level){
          auto leg=planner_.plan(p,stage->end,tracks,t,excluded_gate,m.base.heading(),m.base.heading(),t-began_);
          if(leg.valid() && !leg.crossing && !leg.yielding && !leg.approach && !leg.departure &&
             leg.points.back().s<=delta.norm()+.001 && planner_.spinSegment(p,stage->end)){
            leg.yielding=true;
            leg.lane.reset();
            watch_=CrossingWatch{stage->end,stage->look,true};
            next=std::move(leg);
          }
        }
      }
    }
    plan_ms=elapsed(begin)*1000;
    ++replans;planned_=t;planned_scan_=scene.stamp;
    const auto level_brake=[&](){
      if(!cfg_.field_grade || tracks.empty() ||
         xy>.040 || !planner_.spinSegment(p,p+.25*v)) return false;
      for(int i=0;i<=10;++i){
        const int j=w_.cell(p+(.025*i)*v);
        if(w_.excluded(j) || !(w_.terrain[j].slope<.045 && w_.clearance[j]>kRadius+.075))
          return false;
      }
      return true;
    };
    if(lane && plan_.around_lane && phase_==Phase::drive && !limited_spin_ &&
       !withdrawing && withdrawal.isZero() && g.raisedForView() && !g.spinning &&
       level_brake() && !risk(m,V2::Zero(),tracks,t) &&
       route_hold_.checkLane(plan_,next,*lane,m,tracks,t)){
      detail_="CHECK_LANE";
      last_.setZero();
      return cmd;
    }
    if(cfg_.field_grade && cfg_.sweep && phase_==Phase::drive && !transit_ &&
       !near_walls_ && !cfg_.shortest && g.raisedForView() && view_wait_>=0. &&
       xy<.040 && last_.norm()<.20 && next.crossing && !risk(m,V2::Zero(),tracks,t) &&
       planner_.fixedHeading(p,p+.24*v,m.base.heading()) &&
       route_hold_.checkReversal(plan_,next,m,tracks,t,view_wait_)){
      detail_="CHECK_REVERSAL";
      last_.setZero();
      return cmd;
    }
    if(phase_==Phase::drive && transit_ && !near_walls_ && !cfg_.shortest &&
       g.raisedForView() && !g.spinning && !risk(m,V2::Zero(),tracks,t) &&
       route_hold_.wait(plan_,next,m,tracks,t,next.estimate-plan_.estimate>=4. && level_brake())){
      detail_="WAIT_ROUTE";
      view_wait_=-1.;last_.setZero();
      return cmd;
    }
    // At rest, one isolated blob just before a new goal can trigger
    // both an escape and an independent sweep. Hold for confirmation
    // while that tentative contact is still reserved. Never defer a
    // moving track, a second exposure, or an ongoing manoeuvre.
    if(cfg_.field_grade && phase_==Phase::plan && next.error=="START_OCCUPIED" &&
       !near_walls_ && !transit_ && !withdrawing && withdrawal.isZero() &&
       g.ready(true) && !g.spinning && xy<.045 && t>=began_ && t-began_<.26 &&
       last_.isZero() && v.norm()<.045 && std::abs(m.omega.z())<.08 && tracks.size()==1){
      const auto& o=tracks.front();
      if(o.id>0 && o.hits==1 && o.v.isZero() && !o.unseen && o.moving_stamp<0. &&
         o.brake_hint.isZero() && o.stamp<=began_ && t-o.stamp<.29 &&
         (p-o.p).norm()<kRadius+o.radius+.10 && scene.stamp-o.stamp>.05){
        detail_="VERIFY_START";
        return cmd;
      }
    }
    if(prior && next.valid() && !next.yielding &&
       prior->bearing(p,cursor_).dot(next.bearing(p))<-.45) route_memory_.turned(t);
    plan_=std::move(next);
    cursor_=0;
    if(!plan_.disconnected) island_={};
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
  // A rejected start on a safe shoulder is not a reason to reverse
  // into the lane. Keep watching through this exposure, then request
  // the complete plan again. The brake and spin checks remain live.
  if(cfg_.field_grade && cfg_.sweep && watch_start_>=0. && crossing_queue_.staged() &&
     !near_walls_ && !transit_ && !withdrawing && withdrawal.isZero() &&
     !plan_.parked && !plan_.bypassing && !plan_.approach && !plan_.departure &&
     final_error>1.45 && xy<.038 && g.raisedForView() && !g.spinning &&
     v.norm()<.34 && last_.norm()<.55 && roomToSpin() &&
     ((phase_==Phase::wait && (plan_.error=="GOAL_OCCUPIED" ||
                               plan_.error=="START_OCCUPIED" || detail_=="HOLD_CROSSING")) ||
      (phase_==Phase::drive && (!watch_ || !plan_.yielding))) &&
     w_.clear(p)>kRadius+.08 && w_.clear(p+.20*v)>kRadius+.08 &&
     planner_.spinClear(p+.20*v) && !risk(m,V2::Zero(),tracks,t)){
    if(auto look=crossing_queue_.stationaryView(p,v,tracks,t)){
      if(auto rate=CrossingWatch{p,*look}.rate(m)){
        cmd.yaw_rate=spin_command_=*rate;
        if(scene.stamp>planned_scan_) set(Phase::plan,t);
        else if(phase_==Phase::drive) set(Phase::wait,t);
        last_.setZero();
        detail_="HOLD_CROSSING";
        return cmd;
      }
    }
  }
  if(phase_==Phase::wait){
    // A standable cell beyond an unsupported lip can belong to an
    // isolated component. Confirm it from several independent replans
    // on a fixed survey. Keep ordinary waiting for moving obstacles,
    // gate blacklists, uncertain starts or a map still being revised.
    if(fixed_map_ && plan_.disconnected && !transit_ && tracks.empty() &&
       !near_walls_ && goalOffset()<.0001 && roomToSpin() && g.ready(true) &&
       xy<.045 && v.norm()<.06 && std::abs(m.omega.z())<.08 &&
       t>=scene.stamp && t-scene.stamp<.18){
      if((p-island_.start).norm()>.04 || scene.stamp-island_.last>.42) island_={};
      if(planned_scan_==scene.stamp && scene.stamp>island_.last){
        if(!island_.scans){island_.start=p;island_.first=scene.stamp;}
        island_.last=scene.stamp;
        ++island_.scans;
        if(island_.scans>=4 && island_.last-island_.first>=.8)
          return stop("NO_STATIC_ROUTE");
      }
      detail_="VERIFY_COMPONENT";last_.setZero();
      return cmd;
    }
    island_={};
    limited_spin_=!roomToSpin();
    if(g.want_upright && w_.clear(p)>kRadius+.035 && !(transit_ && left_<1.15)){
      // A single scanner needs a changing bearing even when the translation
      // planner has stopped. Never enable the sweep in a reserved passage.
      V2 clear_side=V2::Zero();
      if(cfg_.sweep && !limited_spin_){
        const bool side_blocked=cfg_.field_grade && plan_.error=="START_OCCUPIED";
        // A blocked start can still be beside the same stationary car.
        // If the joint is finishing a scan, compensate its measured
        // motion. A stale encoder or a lost face vetoes the side step.
        const bool turning=cfg_.field_grade && g.spinning && t>=g.joints.t &&
            t-g.joints.t<.035 && std::abs(g.joints.dyaw)<=1.90;
        if((!g.spinning || turning) && g.raisedForView() &&
           (plan_.error=="GOAL_OCCUPIED" || side_blocked) &&
           !transit_ && xy<.045 && v.norm()<.75 && final_error<.95)
          clear_side=departure_.waitingStep(p,tracks,t);
        const auto watch=g.spinning && clear_side.isZero()?std::nullopt:
            departure_.watchRate(m,t,!clear_side.isZero());
        if(watch) cmd.yaw_rate=std::clamp(*watch-(turning?g.joints.dyaw:0.),-2.35,2.35);
        else {clear_side.setZero();cmd.yaw_rate=spin_command_=spin_rate_;}
      }
      // A parked face can be clipped or get a new id during rollback.
      // While waiting for the next approach, use a fresh, complete face
      // to keep both the neighbour and our own side of its lane in view.
      // This is only an observation target and a candidate side-step.
      // Movement still requires a measured view and a swept stop.
      const auto leaving=cfg_.field_grade && cfg_.sweep && !near_walls_ && !transit_ &&
          !withdrawing && g.raisedForView() && t>=g.joints.t && t-g.joints.t<.040 &&
          std::abs(g.joints.dyaw)<=1.90 && xy<.04 && v.norm()<1.12 &&
          (plan_.error=="GOAL_OCCUPIED" || plan_.error=="START_OCCUPIED")?
          departure_.exit(p,goal_->p,tracks,t,last_):std::nullopt;
      if(leaving && !limited_spin_ && !leaving->diagonal() && withdrawal.isZero() &&
         planner_.spinSegment(p,p+.23*v)){
        const V2 look=p-leaving->outward+.64*leaving->side;
        if(auto rate=CrossingWatch{p,look}.rate(m)){
          cmd.yaw_rate=spin_command_=std::clamp(*rate-g.joints.dyaw,-2.35,2.35);
          if(v.norm()<.75 && clear_side.isZero())
            clear_side=.62*leaving->side;
        }
      }
      if(cfg_.field_grade && cfg_.sweep && !limited_spin_ && !near_walls_ && !transit_ &&
         !withdrawing && withdrawal.isZero() && clear_side.isZero() &&
         g.raisedForView() && t>=g.joints.t && t-g.joints.t<.040 &&
         std::abs(g.joints.dyaw)<=1.90 && tracks.size()==1 && v.norm()<.72 &&
         plan_.error=="GOAL_OCCUPIED" && final_error<.85 && xy<.040 &&
         planner_.spinSegment(p,p+.23*v)){
        if(auto refuge=ParkingRefuge::pick(p,goal_->p,tracks.front(),t)){
          if(const auto rate=CrossingWatch{p,refuge->look}.rate(m)){
            cmd.yaw_rate=spin_command_=std::clamp(*rate-.83*g.joints.dyaw,-2.35,2.35);
            clear_side=refuge->step;
          }
        }
      }
      // YIELD may still be the last manoeuvre when a fresh scan
      // interrupts it. Report the deepest check actually reached on
      // this tick without re-running or changing any of the rollouts.
      bool offered=false,on_side=false,observed=false;
      const auto allowed=[&](const V2& candidate){
        const double freshness=v.dot(candidate)>.23?.73:.45;
        offered=true;
        if(!(candidate.dot(withdrawal)>=-1.e-6)) return false;
        on_side=true;
        if(cfg_.sweep && !(scene.blindTime(candidate,t)<freshness)) return false;
        observed=true;
        return !risk(m,candidate,tracks,t);
      };
      // A clipped corner can swing the measured velocity towards us and
      // make a straight retreat look optimal. Prefer to clear the lane
      // inferred from the original broad face, subject to all live tracks.
      V2 yield=V2::Zero();
      // While a confirmed face can still reach the chassis, first
      // gain clearance along its normal as well as leaving its lane.
      // A purely lateral escape can clear the predicted disk one
      // second from now but still lose the gap during drive response.
      if(cfg_.field_grade && !near_walls_ && withdrawing && !withdrawal.isZero()){
        const auto& face=tracks.back();
        if(face.closing_face && face.v.squaredNorm()>.03 &&
           t>=face.stamp && t-face.stamp<.31 && (p-face.position(t)).norm()<.99){
          const V2 axis=face.v.normalized();
          yield=planner_.yieldVelocity(p,v,tracks,t,[&](const V2& u){
            return u.dot(axis)>=.68*u.norm() && u.dot(withdrawal)>=.50*u.norm() && allowed(u);
          });
        }
      }
      if(!near_walls_ && yield.isZero() && !withdrawal.isZero())
        yield=planner_.yieldVelocity(p,v,tracks,t,[&](const V2& u){
          return u.dot(withdrawal)>=.55*u.norm() && allowed(u);
        });
      if(!near_walls_ && yield.isZero()) yield=planner_.yieldVelocity(p,v,tracks,t,allowed);
      if(cfg_.field_grade && (withdrawing || !withdrawal.isZero()) && yield.isZero())
        withdrawal_veto_=observed?"BRAKING":on_side?"VIEW":offered?"SIDE":"NO_CANDIDATE";
      if(!yield.isZero()){
        detail_="YIELD";cmd.world=yield;
        if(cfg_.field_grade && cfg_.sweep && limited_spin_ && !g.spinning &&
           !near_walls_ && !plan_.parked && !leaving && !withdrawing && withdrawal.isZero() &&
           (!transit_ || (transit_->entry-p).norm()>3.10) && final_error>2.80 &&
           g.raisedForView() && std::abs(wrap(g.joints.yaw))<.05 &&
           std::abs(g.joints.dyaw)<.45 && t>=g.joints.t && t-g.joints.t<.040 &&
           scene.blindTime(yield,t)<.45 && TrafficView::holdYieldView(m,yield,tracks,t)){
          keep_bearing_=true;
          detail_="YIELD_IN_VIEW";
        }
        if(withdrawing || !withdrawal.isZero()) cmd.yaw_rate=spin_command_=0.;
        else if(cfg_.field_grade && cfg_.sweep && !limited_spin_ && !g.spinning &&
                g.raisedForView() && xy<.045){
          const bool turn_clear=planner_.spinSegment(p,p+.24*v);
          if(auto rate=TrafficView::retreat(m,yield,tracks,t,turn_clear,cmd.yaw_rate)){
            cmd.yaw_rate=spin_command_=*rate;
            if(!turn_clear) detail_="YIELD_BRAKE_YAW";
          }
        }
      } else if(!clear_side.isZero() && !(leaving && leaving->diagonal()) &&
                scene.blindTime(clear_side,t)<.30 &&
                planner_.spinSegment(p,p+.16*v+.30*clear_side) &&
                planner_.spinSegment(p,p+.16*v) && allowed(clear_side)){
        detail_=leaving?"CLEAR_PARKING":"CLEAR_SIDE";cmd.world=clear_side;
      } else if(plan_.error=="START_OCCUPIED" && v.norm()<((leaving && leaving->handoff)?.92:.50)){
        // A lateral pass can briefly inflate the start mask. Only
        // postpone a discretionary back-off after all emergency
        // withdrawals have been considered. No spin or translation.
        if(cfg_.field_grade && cfg_.sweep && watch_start_>=0. && !near_walls_ && !transit_ &&
           !withdrawing && withdrawal.isZero() && !leaving && clear_side.isZero() &&
           tracks.size()==1 && !g.spinning && g.raisedForView() && xy<.038 &&
           std::abs(m.omega.z())<.38 && last_.norm()<.12 && final_error>1.45 &&
           w_.clear(p)>kRadius+.08 && w_.clear(p+.20*v)>kRadius+.08 &&
           planner_.spinClear(p) && planner_.spinClear(p+.20*v) &&
           !risk(m,V2::Zero(),tracks,t) &&
           crossing_queue_.recheckShoulder(p,v,(m.sensor.q*V3::UnitZ()).head<2>(),tracks.front(),t)){
          keep_bearing_=true;
          spin_command_=0.;
          last_.setZero();
          detail_="RECHECK_SHOULDER";
          return {};
        }
        const V2 side=cfg_.field_grade && !near_walls_ && !transit_?
            recent_lane_.escapeSide(p,t):V2::Zero();
        const auto visible=[&](const V2& u){
          return u.dot(withdrawal)>=-1.e-6 && u.dot(side)>=-1.e-6 &&
                 (!cfg_.sweep || scene.blindTime(u,t)<.52)
                 && !risk(m,u,tracks,t);
        };
        // If the best withdrawal is behind the tilted scanner, keep
        // searching the observed side instead of rejecting the whole
        // escape. Preserve the original single-choice gate in driver.
        V2 retreat=V2::Zero();
        if(leaving){
          const auto checked=[&](const V2& u){
            return leaving->accepts(u) && scene.blindTime(u,t)<.45 && visible(u);
          };
          retreat=planner_.escape(p,goal_->p,tracks,t,checked,leaving->diagonal()?1.06:.72,v);
        }
        const bool handoff=leaving && leaving->handoff && !retreat.isZero();
        if(retreat.isZero() && v.norm()<.50){
          // Do not back into a pocket that requires a fixed yaw while
          // the chassis is still sweeping. Emergency withdrawals and
          // the guarded handoff above retain their own rollouts.
          const bool sweeping=cfg_.field_grade && cfg_.sweep && !limited_spin_ &&
              !near_walls_ && !transit_ && !leaving && !withdrawing && withdrawal.isZero() &&
              !risk(m,V2::Zero(),tracks,t);
          const auto checked=[&](const V2& u){
            return visible(u) && (!sweeping || planner_.backoffSweep(p,v,u));
          };
          retreat=cfg_.field_grade?planner_.escape(p,goal_->p,tracks,t,checked):
                                    planner_.escape(p,goal_->p,tracks,t);
        }
        if(!retreat.isZero() && visible(retreat)){
          detail_=handoff?"LEAVE_PARKING":"BACK_OFF";cmd.world=retreat;
          if(handoff) cmd.yaw_rate=spin_command_=0.;
        }
      }
      if(cfg_.field_grade && cfg_.sweep && !limited_spin_ && !near_walls_ && !transit_ &&
         !g.spinning && g.raisedForView() && xy<.045 && plan_.error=="START_OCCUPIED" &&
         cmd.world.isZero() && withdrawal.isZero() && clear_side.isZero() &&
         planner_.spinSegment(p,p+.25*v)){
        if(auto rate=ParkingView::interruptedStop(m,*goal_,tracks,t))
          cmd.yaw_rate=spin_command_=*rate;
      }
      if(cfg_.field_grade && cfg_.sweep && watch_start_>=0. && !near_goal &&
         !limited_spin_ && !near_walls_ && !transit_ && !plan_.parked && !g.spinning &&
         g.raisedForView() && xy<.04 && plan_.error=="GOAL_OCCUPIED" &&
         final_error>.10 && final_error<1.48 && tracks.size()>1 &&
         v.norm()<.20 && last_.norm()<.25 && cmd.world.isZero() &&
         withdrawal.isZero() && !withdrawing && roomToSpin() &&
         planner_.spinSegment(p,p+.20*v)){
        if(auto group=CrossingQueue::groupView(tracks,p,goal_->p,t)){
          if(auto rate=CrossingWatch{p,*group}.rate(m)) cmd.yaw_rate=spin_command_=*rate;
        } else for(const auto& o:tracks){
          if(auto look=CrossingQueue::sharedView(tracks,p,o,t)){
            if(auto rate=CrossingWatch{p,*look}.rate(m)) cmd.yaw_rate=spin_command_=*rate;
            break;
          }
        }
      }
      if(near_goal && cfg_.sweep && !limited_spin_ && !near_walls_ && !transit_ &&
         !plan_.parked && plan_.error=="GOAL_OCCUPIED" && !g.spinning &&
         g.raisedForView() && xy<.035 && cmd.world.isZero() && cmd.yaw_rate==spin_rate_ &&
         !withdrawing && withdrawal.isZero() && clear_side.isZero() && !leaving){
        if(auto rate=TrafficView::brakingAtGoal(m,goal_->p,*near_goal,t,spin_rate_);
           rate && roomToSpin() && planner_.spinSegment(p,p+.25*v) &&
           !risk(m,V2::Zero(),tracks,t)){
          cmd.yaw_rate=spin_command_=*rate;
        }
      }
      // A vehicle can be stopped at the far side of the crossing,
      // keeping the last part of the route occupied. Point the low
      // sector into that opening instead of requesting another sweep.
      if(cfg_.field_grade && watch_start_>=0. && plan_.error=="GOAL_OCCUPIED" &&
         !limited_spin_ && !near_walls_ && !transit_ && (tracks.size()==1 || near_goal) &&
         !plan_.parked && v.norm()<.52 && xy<.04 && g.raisedForView() && !g.spinning &&
         last_.norm()<.25 && cmd.world.isZero() && planner_.spinSegment(p,p+.20*v) &&
         final_error<1.55 && final_error>(near_goal?.10:.24) && roomToSpin()){
        const auto& car=near_goal?*near_goal:tracks.front();
        const V2 move=goal_->p-p,face=car.p-p;
        if(car.id>0 && car.hits>=6 && !car.unseen && car.radius>=.32 &&
           t>=car.stamp && t-car.stamp<=.55 && face.dot(move)>.12*face.norm()*final_error){
          const V2 middle=p+move.normalized()+face.normalized();
          const V2 look=near_goal && final_error>.55?
              CrossingQueue::departureView(p,move,car,t).value_or(middle):middle;
          if(auto rate=CrossingWatch{p,look}.rate(m)) cmd.yaw_rate=spin_command_=*rate;
        }
      }
    }
    if(!cmd.world.isZero()) withdrawal_veto_=nullptr;
    if(cfg_.field_grade && cfg_.sweep && !near_walls_ && !transit_ && plan_.parked &&
       tracks.size()==1 && g.raisedForView() && cmd.world.isZero() &&
       (detail_=="PARKED_CLEARANCE" || detail_=="PARKED_MOVED") &&
       ParkingView::holdAlignment(*plan_.parked,tracks.front(),m,entered_,t)){
      cmd.yaw_rate=spin_command_=0.;
      keep_bearing_=true;
    }
    if(cfg_.field_grade && limited_spin_ && watch_start_>=0. && !near_walls_ &&
       !transit_ && plan_.error=="START_OCCUPIED" && tracks.size()==1 &&
       !g.spinning && g.raisedForView() && cmd.world.isZero() && v.norm()<.35 &&
       std::abs(m.omega.z())<1.60 && !withdrawing && withdrawal.isZero()){
      keep_bearing_=crossing_queue_.keepBearing(p,(m.sensor.q*V3::UnitZ()).head<2>(),
                                                tracks.front(),t);
      if(keep_bearing_) detail_="CHECK_CROSSING";
    }
    last_=cmd.world;
    return cmd;
  }
  std::optional<ParkingView::Watch> pivot_view;
  if(detail_=="PIVOT_PARALLEL") detail_.clear();
  if(phase_==Phase::dock){
    // The short, level pocket behind a diagonal gap may have just one
    // place to rotate. Approach it at the arrival yaw, rotate there,
    // then slide into the requested pose. On departure stop at the same
    // pivot and let the independent ORIENT interlock handle the gap.
    if(t-entered_>8.) return stop("DOCK_BLOCKED");
    if(!g.want_upright) request(true);
    if(cfg_.field_grade && dock_sweep_ && dock_==Dock::rotate && plan_.parked &&
       g.spinning && g.raisedForView() && v.norm()<.055 && roomToSpin()){
      const auto& face=*plan_.parked;
      if(std::any_of(tracks.begin(),tracks.end(),[&](const auto& o){
        return ParkingView::returnAcrossSide(face,o,m,goal_->yaw,g.joints.yaw,g.joints.dyaw,t);
      })){
        // Use only the existing homing service. Keep the pivot still
        // until the controller acknowledges cancellation of the sweep.
        dock_sweep_=false;
        scan_arc_={t,false};
        detail_="WATCH_ESCAPE";
      }
    }
    if(!g.spinning && detail_=="WATCH_ESCAPE") detail_.clear();
    if(!g.raisedForView() || (g.spinning && !dock_sweep_ &&
       (!scan_arc_.active() || detail_=="WATCH_ESCAPE"))){last_.setZero();return cmd;}
    if(plan_.parked && dock_==Dock::approach){
      // A reversal reservation can clear just after entering DOCK.
      // Re-evaluate the frontal view while braking on the last chord.
      // A narrow bay still requires the original fixed approach yaw.
      const bool frontal=cfg_.field_grade && cfg_.sweep && !near_walls_ && !transit_ &&
          !g.spinning && std::abs(g.joints.yaw)<.06 && xy<.04 && v.norm()<.66 &&
          (turn_point_-p).norm()<.26 && roomToSpin() &&
          planner_.spinSegment(p,turn_point_) && planner_.spinSegment(p,p+.25*v);
      const auto watch=ParkingView::approach(m,*plan_.parked,tracks,t,
                                             frontal?std::optional{goal_->yaw}:std::nullopt);
      if(!watch || watch->speed<=0.){
        set(Phase::wait,t);last_.setZero();detail_="PARKED_CLEARANCE";return {};
      }
      if(watch->aligning) pivot_view=watch;
    }
    const V2 destination=dock_==Dock::finish?goal_->p:turn_point_;
    const double distance=(destination-p).norm();
    left_=distance+(!transit_ && dock_!=Dock::finish?(turn_point_-goal_->p).norm():0.);
    limited_spin_=dock_!=Dock::rotate && dock_!=Dock::observe;
    if(dock_==Dock::rotate || dock_==Dock::observe){
      if(!roomToSpin() || distance>.028){
        set(Phase::plan,t);last_.setZero();return {};
      }
      cmd.world=regulate(m,turn_point_,.09);
      if(plan_.parked && !fresh_parked()) cmd.world.setZero();
      if(dock_==Dock::observe){
        // If the final heading looks away from the car, take a fresh
        // exposure here while the entire turning disk is still free.
        const auto it=std::find_if(tracks.begin(),tracks.end(),[&](const auto& o){
          return o.id==plan_.parked->id && !o.unseen;
        });
        if(it==tracks.end() || !it->parked() || it->departing || !it->v.isZero()){
          set(Phase::wait,t);last_.setZero();detail_="PARKED_MOVED";return {};
        }
        const V2 look=it->p-p;
        const double facing=wrap(std::atan2(look.y(),look.x())-kPi/2-g.joints.yaw);
        const auto pivot=ParkingView::pivotLook(m.base.heading(),goal_->yaw,facing);
        const bool release=dock_sweep_?
            (g.spinning && ParkingView::releaseTurn(goal_->yaw,facing,g.joints.dyaw)):!pivot;
        if(t-it->stamp<=.16 && release &&
           plan_.parked->goalMargin(*it,dockingAim(),t)>=ParkedApproach::stopped){
          heading_=goal_->yaw;dock_=Dock::rotate;still_=-1.;
          detail_.clear();
        } else {
          heading_=dock_sweep_?ParkingView::counterTurn(facing,g.joints.dyaw):pivot.value_or(facing);
          detail_="PARKED_VIEW";
        }
      } else if(stable(std::abs(yaw_error)<.024 && std::abs(m.omega.z())<.08 && v.norm()<.04 &&
                planner_.dockingPose(goal_->p,m.base.heading()),.06)){
        if(plan_.parked && (!ParkedApproach::aligned(m.base.heading(),m.omega.z()) ||
           !planner_.besideClear(*plan_.parked,p,goal_->p,tracks,t))){
          set(Phase::wait,t);last_.setZero();detail_="PARKED_CLEARANCE";return {};
        }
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
        dock_=plan_.parked?Dock::observe:Dock::rotate;
        // A previous yaw sweep may still be returning home. Arm now and
        // wait for actual encoder motion rather than silently committing
        // to a blind turn when the joint is a few degrees off centre.
        if(plan_.parked && cfg_.sweep && !near_walls_ && !transit_){
          const auto& face=*plan_.parked;
          const V2 low(-std::sin(goal_->yaw),std::cos(goal_->yaw));
          if(face.sign*low[face.axis]>.60){
            dock_sweep_=true;
            heading_=m.base.heading();
          }
        }
      }
    } else if(plan_.parked && dock_==Dock::finish){
      // No bend or turn is allowed along this continuously rechecked chord.
      cmd.world=regulate(m,dockingAim(),.32,5.);
      if(distance<.050) set(Phase::settle,t);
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
    if(watch_ && watch_->prepare && plan_.yielding && !plan_.bypassing){
      // A shoulder adjustment is never a crossing authorization.
      // Issue only a slow, observed stop with room for brake drift.
      const V2 move=watch_->stop-p;
      if(!crossing_car || t-crossing_car->stamp>.16 || cmd.world.dot(move)<=0. ||
         scene.departureAge(move,t)>=.30 || !g.raisedForView() || g.spinning ||
         !planner_.spinSegment(p,p+.20*v) || !roomToSpin()){
        cmd.world.setZero();
      } else {
        cmd.world=bounded(cmd.world,std::min(.42,3.4*move.norm()));
        detail_="PREPARE_CROSSING";
      }
    }
    if(watch_ && watch_->parallel && plan_.yielding){
      // Stay below the speed used by the next exposure's braking
      // check. A missing or changed lane cannot renew the side step.
      const V2 move=watch_->stop-p;
      const auto fresh=CrossingQueue::parallelWait(p,v,goal_->p,tracks,t);
      if(!fresh || cmd.world.dot(move)<=0. || scene.departureAge(move,t)>=.34 ||
         (fresh->end-p).dot(move)<.98*(fresh->end-p).norm()*move.norm()){
        cmd.world.setZero();
      } else {
        cmd.world=bounded(cmd.world,std::min(.54,2.4*move.norm()));
        detail_="ALONG_CROSSING";
      }
    }
    if(cfg_.field_grade && watch_ && plan_.yielding && !plan_.bypassing && !near_walls_ &&
       !transit_ && crossing_car && !g.spinning && g.raisedForView() && xy<.043 &&
       v.norm()<.35 && roomToSpin() && planner_.spinSegment(p,p+.23*v)){
      // The measured end of a lane can move a few centimetres when a
      // broad return becomes an edge. Do not initiate a full departure
      // sweep for that correction from a valid stationary shoulder.
      // A real launch must still pass the ordinary visibility interlock.
      const double error=(watch_->stop-p).norm();
      if(error<.050 || (error<.095 && v.norm()<.19 && cmd.world.norm()>.20 &&
          scene.departureAge(cmd.world,t)>.38)){
        cmd.world.setZero();
        view_wait_=-1.;
      }
    }
    if(!near_walls_ && !plan_.yielding && !plan_.approach && tracks.empty() &&
       !limited_spin_ && view_wait_<0. && left_<=1.48 && xy<.040 &&
       g.raisedForView() && !g.spinning && (!transit_ || !transit_->upright()))
      cmd.world=straightStop(m,cmd.world);
    // Closing on a just-confirmed near face at full speed can shed
    // that observation in one exposure. Keep the drive within the
    // range of the stationary edge monitor through the last metre.
    if(near_goal && near_goal->confirmedFace(t) && !near_goal->shapeKnown() &&
       near_goal->face.last==near_goal->stamp && t-near_goal->stamp<=.16 &&
       !transit_ && !plan_.parked && !plan_.yielding && !plan_.bypassing &&
       !plan_.approach && !plan_.departure && !near_walls_ && !limited_spin_ &&
       xy<.040 && final_error<.94 && (goal_->p-p).dot(cmd.world)>0. &&
       near_goal->faceSeparation(goal_->p)<kRadius+.19 &&
       near_goal->faceSeparation(p)>near_goal->faceSeparation(goal_->p))
      cmd.world=bounded(cmd.world,.85);
    // On the last metre of a steep landing both axles must settle on
    // their new support before the stop controller can estimate load.
    // Finish the last turn early and bound downhill approach energy.
    const bool landing=steep && !transit_ && !plan_.yielding && left_<1.65;
    if(landing) cmd.world=bounded(cmd.world,.36+1.18*left_);
    if(plan_.yielding){
      const V2 destination=transit_?transit_->entry:goal_->p;
      left_+=(destination-plan_.points.back().p).norm();
      if(detail_.empty()) detail_=plan_.bypassing?"BYPASS_CROSSING":"YIELD_CROSSING";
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
    // On a straight, shallow climb the low sector can already cover
    // the entire approach. Keep it pointed uphill until there is just
    // enough time for the final turn. Otherwise a full sweep here can
    // leave the crest unseen throughout the main deceleration.
    if(cfg_.field_grade && cfg_.sweep && !transit_ && !plan_.approach &&
       !plan_.yielding && !plan_.lane && !limited_spin_ && !looking &&
       !near_walls_ && !grade_approach && tracks.empty() && g.raisedForView() &&
       !g.spinning && std::abs(wrap(g.joints.yaw))<.06 && xy<.23 &&
       left_>1.20 && left_<5.30 && std::abs(left_-final_error)<.075 &&
       cmd.world.norm()>.40 && scene.blindTime(cmd.world,t)<.32 &&
       destination>=0 && w_.terrain[destination].slope<.045){
      const V2 dir=(goal_->p-p)/final_error;
      const double bearing=std::atan2(-dir.x(),dir.y());
      const double sweep=std::abs(wrap(goal_->yaw-bearing));
      const double error=wrap(bearing-m.base.heading());
      const int at=w_.cell(p);
      const double reserve=std::clamp(.38+(sweep/3.3+.24)*v.norm(),1.30,1.85);
      const bool turning=left_<=reserve;
      // A narrow level shoulder may admit the full disk but lack the
      // extra turn buffer. If the scanner is already square to the
      // climb, hold that heading across the shoulder. A final turn
      // still requires the larger buffer over the remaining path.
      const bool square=!turning && std::abs(error)<.12 && std::abs(m.omega.z())<.52;
      if(sweep<1.53 && at>=0 && w_.terrain[destination].z>w_.terrain[at].z+.025 &&
         std::abs(wrap(error-.11*m.omega.z()))<(turning?1.38:.50) &&
         dir.dot(cmd.world)>.98*cmd.world.norm() && planner_.spinSegment(p,goal_->p) &&
         std::all_of(plan_.points.begin()+cursor_,plan_.points.end(),[&](const auto& wp){
           const int j=w_.cell(wp.p);
           if(w_.excluded(j) || w_.terrain[j].slope>=.24) return false;
           const double pad=square && w_.terrain[j].slope<.045?.045:.075;
           return w_.clearance[j]>kRadius+pad && planner_.spinClear(wp.p);
         })){
        const double aim=turning?yaw_error:error;
        cmd.yaw_rate=std::clamp(8.4*aim-.80*m.omega.z(),-3.35,3.35);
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
    // The low sector faces across the chassis. On a short transfer the
    // passage heading can therefore serve as the travel heading too.
    // A saturated reversal here loads the wheels while they are trying
    // to accelerate sideways. Approach the gyro stop angle continuously
    // while the full chord and next steering interval remain clear.
    const bool transverse=cfg_.field_grade && transit_ && !transit_->upright() &&
        left_<3.50 && !near_walls_ && !limited_spin_ && !plan_.yielding && !looking &&
        g.raisedForView() && !g.spinning && tracks.empty() && xy<.045 &&
        cmd.world.norm()>.20 && scene.departureAge(cmd.world,t)<.36 &&
        V2(-std::sin(heading_),std::cos(heading_)).dot(cmd.world)>.93*cmd.world.norm() &&
        std::abs(wrap(lateral_yaw-.115*m.omega.z()))<.69 &&
        current_room && planner_.spinSegment(p,transit_->entry);
    if(transverse){
      cmd.yaw_rate=std::clamp(8.4*lateral_yaw-.80*m.omega.z(),-4.2,4.2);
      capture_view=true;
    } else if(lateral_link && !looking && scene.departureAge(cmd.world,t)<.36 &&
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
      const bool capture=cfg_.field_grade && plan_.points[cursor_].s<.18 && std::abs(error)<.024 &&
          std::abs(angle)<.29 && std::abs(n.dot(v))<.10;
      if(clear && v.norm()<.19 && (current_room || aligned) && std::abs(angle)<.64 &&
         (plan_.points[cursor_].s<.025 || capture) && scene.departureAge(cmd.world,t)>.45){
        // The first glimpse can expire after a few centimetres, before
        // the servo has reached departure speed. Recheck the centre and
        // both adjacent bearings, preferring the one back into the lane.
        const double side=capture?-std::copysign(1.,error):-1.;
        for(double sign:{0.,side,-side}){
          if(sign==0. && !capture) continue;
          const V2 probe=Eigen::Rotation2Dd(sign*.055)*lane->axis;
          if(scene.departureAge(probe,t)<.31 &&
             planner_.laneCapture(p,p+.19*v+.12*probe,angle,m.omega.z()) &&
             planner_.fixedHeading(p,p+.22*probe,lane->bearing()) &&
             (!capture || planner_.fixedHeading(p,p+.22*probe,m.base.heading()))){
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
        // On a short, blind exit a marginal shoulder can appear when
        // the independent sweep is only a quarter turn through. Starting
        // a side step cancels that sweep. If the next exposure rejects
        // the shift, repeated homing can hide the exit indefinitely.
        // Let an ongoing inspection reach the requested bearing first.
        // Keep the departure evidence and original view deadline.
        const bool finish_sweep=cfg_.field_grade && g.spinning && !transit_ &&
            !plan_.yielding && left_<1.70 && tracks.empty() && view_wait_>=0. &&
            t-view_wait_<3.55;
        if(!finish_sweep && !current_room && !planner_.spinClear(p) && !near_walls_ && g.raisedForView() &&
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
            cmd.yaw_rate=cfg_.field_grade?
                std::clamp(8.4*lateral_yaw-.80*m.omega.z(),-4.2,4.2):
                ArrivalTurn::rate(lateral_yaw,m.omega.z(),cmd.yaw_rate);
        }
        // Brake the sweep just before the low sector reaches the aisle.
        // If no fresh observation arrives, continue the stationary sweep.
        if(lane && !lane->incoming && !limited_spin_ && t-view_wait_<.68 && current_room &&
           tracks.empty() && g.raisedForView() && !g.spinning && xy<.032){
          const double aim=wrap(lane->bearing()-m.base.heading());
          const bool settling=cfg_.field_grade && std::abs(aim)<.30 && v.norm()<.19 &&
              t-view_wait_<.28 && planner_.spinSegment(p,p+.22*v);
          if((std::abs(aim)<.78 && aim*m.omega.z()>0.) || settling)
            cmd.yaw_rate=std::clamp(8.4*aim-.80*m.omega.z(),-3.4,3.4);
        }
        // On the visible shoulder a complete stationary revolution
        // can lose the reversing car. Aim the low sector at the actual
        // command while keeping this crossing in the same field of view.
        // A stale view never releases the departure interlock.
        if(cfg_.field_grade && watch_ && plan_.yielding && current_room &&
           !transit_ && !near_walls_ && !limited_spin_ && crossing_car &&
           t-view_wait_<.68 && v.norm()<.28 && xy<.040 &&
           g.raisedForView() && !g.spinning && planner_.spinSegment(p,p+.24*v)){
          const V2 toward=crossing_car->p-p;
          const V2 drive=cmd.world.normalized();
          const V2 look=drive+.36*toward.normalized();
          if(toward.dot(drive)>-.48*toward.norm()){
            if(auto rate=CrossingWatch{p,p+look}.rate(m)) cmd.yaw_rate=*rate;
          }
        }
        // A normal route can replace a bypass while one flank of its
        // final chord is still blind. Keep the same car in view for a
        // few exposures, then fall back to the unmodified sweep. Both
        // flanks and the centre still require real returns.
        if(near_goal && !transit_ && !near_walls_ && (!plan_.approach || plan_.parked) &&
           !plan_.departure && !plan_.yielding && !plan_.bypassing && !limited_spin_ &&
           current_room && !centred_view && g.raisedForView() && !g.spinning &&
           xy<.040 && final_error<1.48 && t-view_wait_<.68 && v.norm()<.18 &&
           roomToSpin() && planner_.spinSegment(p,p+.24*v)){
          if(auto look=CrossingQueue::departureView(p,cmd.world,*near_goal,t,
                                                    plan_.parked?&*plan_.parked:nullptr))
            if(auto rate=CrossingWatch{p,*look}.rate(m)) cmd.yaw_rate=*rate;
        }
        cmd.world=regulate(m,centred_view?turn_point_:hold_point_,.18);
        if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
        last_=cmd.world;spin_command_=cmd.yaw_rate;return cmd;
      }
      view_wait_=-1;
      if(blind>.72) cmd.world=bounded(cmd.world,std::max(.48,1.65-1.1*(blind-.72)));
      if(detail_=="WAIT_VIEW") detail_.clear();
    }
    if(detail_=="PIVOT_VIEW") detail_.clear();
    if(plan_.parked && !transit_ && !plan_.yielding && left_<2.65){
      const bool frontal=cfg_.field_grade && cfg_.sweep && !near_walls_ && !limited_spin_ &&
          plan_.approach && left_<1. && g.raisedForView() && !g.spinning &&
          std::abs(g.joints.yaw)<.06 && xy<.04 && v.norm()<1.20 && roomToSpin() &&
          planner_.spinSegment(p,*plan_.approach) && planner_.spinSegment(p,p+.25*v);
      const bool returning=cfg_.field_grade && cfg_.sweep && !near_walls_ && !limited_spin_ &&
          !g.spinning && g.raisedForView() && xy<.04 && std::abs(g.joints.dyaw)>.32 &&
          roomToSpin() && planner_.spinSegment(p,p+.25*v);
      const auto watch=ParkingView::approach(m,*plan_.parked,tracks,t,
                                             frontal?std::optional{goal_->yaw}:std::nullopt,
                                             returning?&g.joints:nullptr);
      if(!watch){
        set(Phase::wait,t);last_.setZero();detail_="PARKED_MOVED";return {};
      }
      if(!limited_spin_ && g.raisedForView() && !g.spinning){
        cmd.yaw_rate=watch->rate;
        capture_view=true;
        if(watch->aligning && detail_.empty())
          detail_=watch->parallel?"PIVOT_PARALLEL":"PIVOT_VIEW";
      }
      cmd.world=bounded(cmd.world,watch->speed);
      if(watch->speed<=0.){
        detail_="PARKED_VIEW";last_.setZero();
        if(limited_spin_ || !roomToSpin()) set(Phase::wait,t);
        else spin_command_=cmd.yaw_rate;
        return phase_==Phase::wait?Command{}:cmd;
      }
      if(detail_=="PARKED_VIEW") detail_.clear();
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
    const double direction=transit_->dir().dot(gate.axis);
    const double progress=(p-gate.center).dot(transit_->dir());
    if(after_hold && progress<gate.extent(direction)+kRadius+.105) wall_resume_=t;
    if(wall_resume_>=0.){
      if(!recoveryWall(obs,m.t,v.norm(),m.omega.z()) || !tracks.empty()){
        if(t-wall_resume_>2.) return stop("NO_RECOVERY_WALL");
        last_.setZero();still_=-1.;detail_="VERIFY_RECOVERY_WALL";
        return cmd;
      }
      // No integration over the blind interval. Reinitialise from this
      // measured face only, then require a centred, stable folded pose
      // before releasing any longitudinal command.
      last_wall_=wall_resume_=-1.;
      resuming_cross_=true;
      correcting_=false;
      still_=-1.;
    }
    centre(m,obs,gate,dt);
    const double angle=wrap(heading_-m.base.heading());
    const V2 staging=transit_->entry+n*offset_;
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
      const bool braking=walls && outside && !low && xy<.045 &&
                         std::abs(angle)<.08 && t-entered_<.78 &&
                         g.raisedForView() && !g.spinning &&
                         distantOnly(staging);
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
      if(cfg_.field_grade && braking && t-entered_<.36 && xy<.035 &&
         std::abs(angle)<.036 && std::abs(m.omega.z())<.23 &&
         std::abs(v.dot(gate.axis))<.13 && std::abs(rate)>.14 && std::abs(rate)<1.9 &&
         lateral_*rate<=0. && error<.205 && last_wall_>m.t-.16 &&
         release_until_<0. && aligned_rest_until_<0. &&
         up.head<2>().norm()<.026 && -progress>gate.extent(-direction)+kRadius+.125){
        const double residual=stop_load_.age>=.08?transverse:0.;
        const double side=brakeAcross(lateral_,rate,last_.dot(n),cfg_.drive_delay,
                                      residual,cmd.world.dot(n));
        cmd.world=bounded(cmd.world+(side-cmd.world.dot(n))*n,.45);
      }
      // After a diagonal approach each axis sheds speed at a different
      // time. Do not let the brake load estimate drive us back across a
      // centred jamb while the other axis is still coasting. A small
      // longitudinal shortfall is on the open side of the staging pad.
      const V2 inward=transit_->dir();
      const double toward=v.dot(inward);
      // A long descending passage is entered from a flat apron. While
      // still outside, brake for the measured stopping distance instead
      // of crossing the pad and pulling back under integral load. Leave
      // the full lateral correction and the fold interlocks untouched.
      if(cfg_.field_grade && braking && t-entered_<.36 && !centring &&
         release_until_<0. && aligned_rest_until_<0. && last_wall_>m.t-.18 &&
         toward>.19 && toward<1.85 && std::abs(rate)<.065 && error<.015 &&
         std::abs(angle)<.028 && std::abs(m.omega.z())<.23 && xy<.026 &&
         up.head<2>().norm()<.026 && (staging-p).norm()<.21 &&
         transit_->grade_cost>.05 && gate.extent(-direction)>1.15 &&
         -direction*gate.along(coast)>gate.extent(-direction)+kRadius+.090){
        const int pad=w_.cell(staging),end=w_.cell(transit_->exit);
        const double distance=(staging-p).dot(inward);
        if(distance>0. && !w_.excluded(pad) && !w_.excluded(end) &&
           w_.terrain[pad].slope<.060 && w_.terrain[pad].z>w_.terrain[end].z+.10 &&
           planner_.fixedHeading(p,coast,m.base.heading())){
          const double nominal=cmd.world.dot(inward);
          const double target=brakeAcross(-distance,toward,last_.dot(inward),
                                        cfg_.drive_delay,load.dot(inward),nominal);
          const double room=std::sqrt(std::max(0.,.45*.45-std::pow(cmd.world.dot(n),2)));
          cmd.world+=(std::clamp(std::min(nominal,target),-room,room)-nominal)*inward;
        }
      }
      if(cfg_.field_grade && braking && t-entered_>.10 && t-entered_<.45 &&
         std::abs(angle)<.028 && std::abs(m.omega.z())<.12 && xy<.026 &&
         last_wall_>m.t-.18 && release_until_<0. && aligned_rest_until_<0. &&
         toward>.030 && toward<.36 && error<.021 && std::abs(rate)<.21 &&
         (staging-p).norm()<.056 && -progress>gate.extent(-direction)+kRadius+.125 &&
         planner_.fixedHeading(p,p+.18*v,m.base.heading())){
        const double projected=lateral_+.13*rate;
        if(std::abs(projected)<.011 && std::abs(lateral_)<.012){
          const double side=std::clamp(-6.8*projected,-.08,.08);
          const double distance=(staging-p).dot(inward);
          const double approach=std::min(cmd.world.dot(inward),
              std::max(-.40*toward,8.*(distance-.012)-.96*toward));
          cmd.world=bounded(approach*inward+side*n,.45);
        }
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
      if(resuming_cross_ && !correcting_){
        correcting_=true;
        correction_start_=t;
      }
      if(correcting_){
        if(t-correction_start_>3.5) return stop("PASSAGE_INTERLOCK");
        if(!g.locked() || low || std::abs(angle)>.32) {
          static_effort_s_=0.;
          // Never move without a confirmed fold or into an unknown envelope.
          if(g.want_upright || g.spinning) request(false);
          last_.setZero();still_=-1;detail_="PASSAGE_INTERLOCK";
          return cmd;
        }
        if(resuming_cross_ && (!walls || !tracks.empty())){
          last_.setZero();still_=-1.;detail_="VERIFY_RECOVERY_WALL";
          return cmd;
        }
        const bool centred=!resuming_cross_ || (std::abs(lateral_)<.010 &&
            std::abs(v.dot(n))<.045 && m.t-last_wall_<.18);
        if(!stable(centred && std::abs(angle)<.025 && std::abs(m.omega.z())<.11 && slack_>.014,.08)){
          // The projected half-width decreases monotonically towards zero
          // error on this interval. No forward progress and no sweep allowed.
          const bool stalled=v.norm()<.10 && std::abs(m.omega.z())<.045 &&
                             std::abs(angle)>.022 && t-correction_start_>.28;
          const bool stationary=stalled && v.norm()<.035 && std::abs(m.omega.z())<.030 &&
              std::abs(lateral_)<.008 && tracks.empty() && slack_>.018;
          static_effort_s_=stationary?std::min(.60,static_effort_s_+dt):0.;
          const double toward=std::clamp((stalled?43.:24.)*angle-1.25*m.omega.z(),-1.95,1.95);
          if(toward*angle>0 && std::abs(angle)>.004)
            cmd.yaw_rate=g.foldedYaw(toward,m.omega.z(),t,static_effort_s_);
          if(std::abs(lateral_)>.008){
            double centre=std::clamp(-5.0*lateral_-.50*v.dot(n),-.15,.15);
            if(centre*lateral_<0) cmd.world=centre*n;
          }
          if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
          last_=cmd.world;detail_=resuming_cross_?"RECENTRE_AFTER_HOLD":"CORRECT_ALIGNMENT";
          return cmd;
        }
        resuming_cross_=false;
        correcting_=false;still_=-1;static_effort_s_=0.;
      }
      detail_.clear();
      const V2 dir=transit_->dir();
      const double remaining=(transit_->exit-p).dot(dir);
      left_=remaining;
      double speed=transit_->command(remaining,v.dot(dir),cfg_.gate_profile);
      if(cfg_.field_grade && cfg_.gate_profile && remaining<=transit_->level_runout &&
         tracks.empty() && walls && xy<.021 && m.omega.norm()<.24 &&
         std::abs(lateral_)<.008 && std::abs(forecast)<.020 && std::abs(v.dot(n))<.045 &&
         std::min(slack_,predicted_slack)>.030 && fold_bias_<.004 &&
         std::abs(wrap(g.joints.yaw))<.008 && std::abs(g.joints.roll)<.004 &&
         std::abs(g.joints.droll)<.16)
        speed=std::min(cfg_.gate_speed,transit_->recover(remaining,forward,speed,cfg_.drive_delay));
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
      const double onward=(goal_->p-p).norm();
      const bool marginal=cfg_.field_grade && onward<1.65 && std::abs(remaining)<.055 &&
          std::abs(forward)<.50 && xy<.030 && w_.clear(nominal)<kRadius+.115 &&
          (!planner_.tightPivot(nominal,.032) || !planner_.tightPivot(p+.16*v,.025));
      if(outside_rail && exit_shift_<0. && cfg_.sweep && !axis_ && tracks.empty() &&
         std::abs(remaining)<.112 && std::abs(angle)<.024 && std::abs(lateral_)<.012 &&
         onward>.50 && xy<.035 && (!planner_.pivotClear(nominal) || marginal)){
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
        const bool landing=cfg_.field_grade && xy<.032 && std::abs(angle)<.032 &&
            std::abs(m.omega.z())<.20 && std::abs(v.dot(n))<.32 &&
            rear+.16*std::min(0.,forward)>.105 && t-exit_shift_<.65 &&
            cfg_.drive_delay<=.020;
        if(landing){
          // Once clear of the complete rail, brake the lateral step
          // against the velocity expected when the new command arrives.
          // For a first-order velocity response, choose the gains of a
          // nearly critically damped position loop. Bound the whole
          // command as before, including any fore/aft correction.
          constexpr double response=10.2/80.;
          const double delay=cfg_.drive_delay+.006;
          const double rate=v.dot(n),held=last_.dot(n);
          const double predicted=held+(rate-held)*std::exp(-delay/response);
          const double coast=held*delay+response*(rate-predicted);
          const double side=std::clamp(18.*(lateral-coast)-1.65*predicted,-.22,.22);
          const double along=5.8*remaining-.62*forward;
          cmd.world=bounded(along*dir+side*n,.22);
        }else{
          cmd.world=bounded((5.8*remaining-.62*forward)*dir+
                            (8.*lateral-.50*v.dot(n))*n,.22);
        }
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
    V2 exit=exit_pivot_.value_or(transit_->exit+offset_*normal(w_.gates[transit_->gate].axis));
    cmd.rest=(exit-p).norm()<(exit_pivot_?.008:.029) && v.norm()<.055;
    if(!cmd.rest){
      cmd.world=regulate(m,exit,.23);
      if(risk(m,cmd.world,tracks,t)) cmd.world.setZero();
    }
    const bool acknowledged=g.ack_t>=entered_ && g.ack_up && g.want_upright;
    if(!acknowledged) request(true);
    // Any yaw transient can interrupt the low-level homing routine.
    // Keep the chassis still until the lift handshake is complete.
    cmd.yaw_rate=0.;
    if(t-entered_>6.){
      // Do not extend the 6 s actuator deadline. If qualified encoders
      // proved the lift on time while the pose was unavailable, use the
      // newly verified pose to finish the separate exit-position check.
      const auto& gate=w_.gates[transit_->gate];
      const double sign=std::copysign(1.,gate.along(exit));
      if(!lost_during_raise_) return stop("RAISE_TIMEOUT");
      if(!lift_.current(g,entered_,t)) interlock_="LIFT_RECEIPT";
      else if((exit-p).norm()>.18) interlock_="EXIT_DISTANCE";
      else if(v.norm()>.30) interlock_="EXIT_SPEED";
      else if(sign*gate.along(p)<gate.extent(sign)+kRadius+.085) interlock_="EXIT_OVERLAP";
      else if(!tracks.empty()) interlock_="EXIT_OCCUPIED";
      else if(!planner_.spinSegment(p,exit)){
        // The pre-loss wall displacement was expressed in the old
        // registration. After a fresh global fix it may point into a
        // side rail. Do not drive to that point or attempt a turn. An
        // already completed lift can be verified in place at the mapped
        // landing. If the chassis coasted out of that tolerance, allow
        // only a short, independently checked fixed-heading correction.
        // Any subsequent turn still requires the full swept disk.
        cmd.world.setZero();cmd.yaw_rate=0.;cmd.rest=true;
        exit=transit_->exit;
        const double angle=wrap(heading_-m.base.heading());
        if(exit_pivot_ || near_walls_ || (p-exit).norm()>=.11 ||
           std::abs(angle)>.025 || !planner_.fixedHeading(p,p,m.base.heading())){
          interlock_="EXIT_CLEARANCE";
          return stop("RAISE_TIMEOUT");
        }
        if(lift_.resumed<0.) lift_.resumed=t;
        if(t-lift_.resumed>1.5) return stop("EXIT_POSITION_TIMEOUT");
        if((exit-p).norm()>=.06){
          const V2 aim=exit+.020*(p-exit).normalized();
          const V2 toward=.085*(aim-p).normalized();
          if(xy<.05 && scene.stamp>=t-.20 &&
             planner_.liftChord(p,aim,m.base.heading(),m.omega.z(),v) &&
             !risk(m,toward,tracks,t)){
            cmd.world=toward;cmd.rest=false;
          }
          last_=cmd.world;still_=-1.;detail_="VERIFY_EXIT_CHORD";return cmd;
        }
        if(v.norm()>=.030 || std::abs(m.omega.z())>=.055 ||
           !planner_.brakeClear(p,.16*v,m.base.heading(),angle,m.omega.z())){
          still_=-1.;last_.setZero();detail_="VERIFY_EXIT_STOP";return cmd;
        }
        interlock_.clear();
      }
      else interlock_.clear();
      if(!interlock_.empty()) return stop("RAISE_TIMEOUT");
      if(lift_.resumed<0.) lift_.resumed=t;
      if(t-lift_.resumed>1.5) return stop("EXIT_POSITION_TIMEOUT");
      detail_="VERIFY_EXIT";
    }
    if(stable(acknowledged && g.ready(true) && (exit-p).norm()<.06,.08)) {
      if(exit_pivot_ && roomToSpin()){
        turn_point_=*exit_pivot_;last_look_=t;
      } else if(cfg_.field_grade && !exit_pivot_ && !lost_during_raise_ && cfg_.sweep &&
                !axis_ && roomToSpin() && tracks.empty() && xy<.032 && v.norm()<.035 &&
                std::abs(m.omega.z())<.08 && (exit-p).norm()<.025 &&
                planner_.tightPivot(p) && planner_.spinSegment(p,p+.22*v)){
        // An already centred landing can be as good as the one reached
        // by a last lateral shift. Recheck it after the raise handshake
        // and again before each turn. Avoid a complete turret revolution
        // and a long return to the yaw stop at the following gate.
        turn_point_=p;last_look_=t;
      }
      recent_exit_.remember(*transit_,t);
      route_memory_.crossed(*transit_,t);
      transit_.reset(); set(Phase::plan,t);
      cmd.world.setZero();cmd.yaw_rate=0.;
    }
  }
  if(phase_==Phase::settle){
    cmd.world=regulate(m,dockingAim(),.58,5.);
    // Send one explicit stop, then let the frozen velocity servo release its
    // residual integral. Check measured speed over a continuous interval.
    const double heading_error=std::abs(wrap(goal_->yaw-m.base.heading()));
    const bool heading_ok=heading_error<.055;
    if(!heading_ok && t-entered_>3.5 && spin_.state()==SpinMonitor::State::no_response)
      return stop("HEADING_UNREACHABLE");
    const double requested_error=(requested_-p).norm();
    const bool mapped=goalOffset()>.0001;
    // On a projected, level endpoint the centre can remain in a
    // standable cell even when the last few mm of coast carry a corner
    // outside the continuous clearance envelope. Check the measured
    // heading and the whole coast throughout the stationary dwell.
    const bool level_edge=mapped && !plan_.approach && destination>=0 &&
        w_.terrain[destination].slope<.045 && w_.clear(goal_->p)<kRadius+.035;
    const bool safe_cell=!mapped || (plan_.approach?planner_.dockingPose(p,m.base.heading()):
        (planner_.standable(p) && (!near_walls_ || planner_.poseClear(p,m.base.heading())) &&
         (!level_edge || planner_.fixedHeading(p,p+.14*v,m.base.heading()))));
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
    // A recently moving car can preclude a sustained support effort.
    // Estimate the residual only during the final approach, on a clear
    // flat chord. Never modify the goal, stop dwell or post-action hold.
    const bool coast=cfg_.field_grade && !flat && parked_<0. && !mapped && !uphill &&
        !step && !near_walls_ && !transit_ && !plan_.parked && !plan_.approach &&
        !tracks.empty() && destination>=0 && w_.terrain[destination].slope<.045 &&
        final_error<.19 && t-entered_<.84 && xy<.032 && heading_error<.43 &&
        w_.clear(p)>kRadius+.12 && w_.clear(goal_->p)>kRadius+.12 &&
        g.raisedForView() && !g.spinning && unrestricted &&
        planner_.spinSegment(p,p+.19*v) && planner_.spinSegment(p,goal_->p);
    const V2 observed=stop_load_.update(dt,v,last_,flat || coast,!tracks.empty(),
        cfg_.field_grade && cfg_.drive_delay<=.020?cfg_.drive_delay:0.);
    const V2 load=flat?observed:V2::Zero();
    bool hold_drift=false;
    if(cfg_.field_grade && level_edge && parked_<0. && !near_walls_ && !transit_ &&
       !plan_.parked && !step && !incline && xy<.030 && heading_error<.040 &&
       std::abs(m.omega.z())<.16 && t-entered_<1.85){
      const bool brake_only=!distantOnly(goal_->p);
      const auto adjust=ArrivalDrift::edge(goal_->p-requested_,goal_->p-p,v,
                                            last_,cmd.world,cfg_.drive_delay,brake_only);
      if(adjust && planner_.fixedHeading(p,goal_->p,m.base.heading()) &&
         planner_.fixedHeading(p,p+.14*adjust->request,m.base.heading()) &&
         !risk(m,adjust->request,tracks,t)){
        cmd.world=adjust->request;
        hold_drift=adjust->hold;
        if(brake_only && detail_.empty()) detail_="EDGE_BRAKE";
      }
    }
    if(coast && heading_error<.16){
      const auto adjust=ArrivalDrift::pick(goal_->p-p,v,last_,cmd.world,observed,
                                           stop_load_.age,cfg_.drive_delay);
      if(adjust && planner_.spinSegment(p,p+adjust->aim) &&
         planner_.spinSegment(p,p+adjust->coast) && !risk(m,adjust->request,tracks,t)){
        cmd.world=adjust->request;
        hold_drift=adjust->hold;
      }
    }
    const bool braking=!load.isZero();
    if(braking){
      // Compensation above the static hold limit must taper during
      // hand-off. Reserve at most 18 mm for the resulting coast and
      // check the predicted stop as well as the instantaneous position.
      // A hard arrival can briefly saturate the wheel servo. Its
      // estimated load can then reverse faster than the filtered value.
      // Do not restart an already centred, nearly stationary chassis
      // with more effort than the level hold can actually maintain.
      const bool centred=cfg_.field_grade && tracks.empty() && !near_walls_ &&
          xy<.028 && t-entered_<.46 && heading_error<.036 && std::abs(m.omega.z())<.14 &&
          final_error<.012 && v.norm()<.13 && (p+.10*v-goal_->p).norm()<.014;
      const V2 offset=centred?V2::Zero():bounded(.35*(load-bounded(load,.079)),.018);
      cmd.world=bounded(10.*(goal_->p-p-offset)-.90*v-load,centred?.079:.58);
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
    const bool beside_brake=plan_.parked && !mapped && tracks.size()==1 &&
        tracks.front().shapeKnown() && tracks.front().id==plan_.parked->id &&
        t-tracks.front().stamp<=.23 && ParkingView::coastToStop(goal_->p-p,v);
    if(!braking && !uphill && !hold_drift && parked_<0 && stable_heading &&
       (final_error<(mapped?.014:.024) || beside_brake) && requested_error<.032 &&
       v.norm()<.13 && heading_error<.030 && std::abs(m.omega.z())<.23 && safe_cell) parked_=t;
    if(parked_>=0 && (heading_error>.15 || !safe_cell || requested_error>.075 ||
                    ((!heading_ok || requested_error>.031) && t-parked_>.63))) parked_=-1;
    if(parked_>=0 && !level_stop_) {cmd.world.setZero();cmd.rest=true;}
    if(stopComplete(heading_ok && requested_error<.032,tilted)){
      cmd.world.setZero(); cmd.success=true;cmd.rest=true; release();return cmd;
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
      const bool parked_turn=phase_==Phase::dock && plan_.parked &&
          (dock_==Dock::observe || dock_==Dock::rotate);
      const bool open_turn=!transit_ && !limited_spin_ &&
          (phase_==Phase::settle || parked_turn || (phase_==Phase::drive && left_<1.35)) && roomToSpin();
      const double limit=crossing?1.95:(open_turn && std::abs(error)>.52?3.8:2.6);
      const double hold=gain*error-damping*m.omega.z()+turn_bias_;
      cmd.yaw_rate=std::clamp(hold,-limit,limit);
      if(crossing){
        const bool advancing=transit_ && cmd.world.dot(transit_->dir())>.28 &&
            v.dot(transit_->dir())>.18 && slack_>.018 && (tracks.empty() ||
            (cfg_.field_grade && transit_->grade_cost>0. &&
             TrafficView::dampingClear(m,cmd.world,tracks,t)));
        // At the first tyre impact the body can already have lost half
        // its speed while the yaw error is still a few milliradians.
        // Damp a measured turn away from the centreline before the
        // second tyre reaches the lip. Keep the lock and yaw budgets.
        if(cfg_.field_grade && advancing && transit_->grade_cost>0. &&
           cmd.world.dot(transit_->dir())-v.dot(transit_->dir())>.105 &&
           error*m.omega.z()<0. && std::abs(m.omega.z())>.18 &&
           -up.head<2>().dot(transit_->dir())<.105 && std::abs(error)<.055 &&
           w_.cell(transit_->exit)>=0 && w_.cell(transit_->entry)>=0 &&
           w_.terrain[w_.cell(transit_->exit)].z>w_.terrain[w_.cell(transit_->entry)].z+.10){
          cmd.yaw_rate=std::clamp(hold-1.85*m.omega.z(),-limit,limit);
        }
        if(cfg_.field_grade && advancing && v.dot(transit_->dir())>.38){
          const V2 dir=transit_->dir();
          const V3 rising=m.base.q*(m.omega.cross(V3::UnitZ()));
          cmd.yaw_rate=gradeYaw(cmd.yaw_rate,error,m.omega.z(),
              -up.head<2>().dot(dir),-rising.head<2>().dot(dir),transit_->climb_sine);
        }
        cmd.yaw_rate=g.foldedYaw(cmd.yaw_rate,m.omega.z(),t,0.,advancing);
      }
      if(open_turn && xy<.045 && g.raisedForView() && !g.spinning &&
         (parked_turn || distantOnly(goal_->p)))
        cmd.yaw_rate=ArrivalTurn::rate(error,m.omega.z(),cmd.yaw_rate);
      // Brake the last sweep on the way to the staging point. Only
      // allow a faster turn if the entire remaining approach can fit
      // the swept disk. Alignment and the fold dwell keep their own
      // slower servo and require measured rest outside the passage.
      if(phase_==Phase::drive && transit_ && !transit_->upright() && !plan_.yielding &&
         !limited_spin_ && left_<=1.15 && xy<.045 && std::abs(error)<2.5 &&
         v.norm()>.38 && g.raisedForView() && !g.spinning &&
         distantOnly(transit_->entry) && roomToSpin() && planner_.spinSegment(p,transit_->entry))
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
    if(detail_=="TRAFFIC_VIEW" || detail_=="LANE_VIEW" || detail_=="RETREAT_VIEW" ||
       detail_=="CHECK_AHEAD")
      detail_.clear();
    // A ground bypass can put a stopped car beside the new bearing.
    // Keep the low lidar sector on both while the car can restart.
    // Change only yaw within the existing full-turn and coasting envelope.
    if(!cfg_.field_grade && cfg_.sweep && w_.mode=="adapted" && phase_==Phase::drive &&
       !transit_ && !watch_ && !limited_spin_ && !near_walls_ && !grade_turn_ &&
       !capture_view && !hold_travel_heading && !plan_.parked && !plan_.approach &&
       !plan_.departure && !plan_.yielding && !cmd.rest && view_wait_<0. &&
       xy<.045 && g.raisedForView() && !g.spinning && left_>1.25 && cmd.world.norm()>.25 &&
       std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
         return o.id>0 && !o.unseen && o.hits>=5 && o.radius>=.32 &&
                t>=o.stamp && t-o.stamp<.40 && (p-o.p).squaredNorm()<2.30*2.30;
       }) && roomToSpin() && planner_.spinSegment(p,p+.30*v)){
      if(auto rate=TrafficView::rate(m,cmd.world,tracks,t)) cmd.yaw_rate=*rate;
    }
    if(cfg_.field_grade && phase_==Phase::drive && !plan_.parked &&
       !cmd.rest && cmd.world.norm()>.12){
      const double latency=cfg_.drive_delay+std::clamp(t-m.t,0.,.06);
      const bool check_lane=cfg_.sweep && !near_walls_ && (!transit_ || far_gate) && !watch_ &&
          !plan_.bypassing && !plan_.approach && !plan_.departure && !plan_.yielding &&
          !grade_turn_ && xy<.042 && final_error>2.80;
      bool ahead=false;
      const auto blind_lane=check_lane?
          recent_lane_.blindApproach(p,v,cmd.world,tracks,t,latency,&ahead):std::nullopt;
      const auto enters=[&](const Track& o,const V2& step){
        return (!transit_ || far_gate) && !plan_.bypassing && !watch_ && final_error>2.80 &&
               recent_lane_.entering(o,p,v,step,t,latency);
      };
      // On a fast change of route a second brake can be needed one
      // scan later. Reserve a level stopping disk before a close pass.
      // A stale track can veto an approach here, never enable one.
      const bool pocket=cfg_.sweep && !near_walls_ && !transit_ && !watch_ &&
          !plan_.bypassing && !plan_.approach && !plan_.departure && !plan_.yielding &&
          final_error>2.80 && v.norm()>.44 && xy<.042 &&
          w_.clear(p)>kRadius+.060 && w_.clear(p)<kRadius+.48 && planner_.spinClear(p) &&
          std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
            const double age=t-o.stamp;
            return o.id>0 && o.hits>=6 && o.moving_stamp>=0. && t-o.moving_stamp<1.42 &&
                age>=0. && age<=.69 && !o.unseen && o.radius>=.29 &&
                (o.p-p).norm()<2.24 && (o.position(t)-p).norm()>kRadius+o.radius+.24;
          });
      const auto pocketBrake=[&](const V2& step){
        if(!pocket) return false;
        const V2 coast=p+(.14+cfg_.drive_delay+std::clamp(t-m.t,0.,.06))*v;
        const V2 q=coast+.16*step;
        return w_.clear(q)<kRadius+.095 && w_.clear(q)+.028<w_.clear(p) &&
               w_.clear(q)<w_.clear(coast)+.001 &&
               (!planner_.spinSegment(p,q) || !planner_.tightPivot(q,.035));
      };
      const auto blind=[&](const V2& step){
        if(pocketBrake(step)) return true;
        return std::any_of(tracks.begin(),tracks.end(),[&](const auto& o){
          return enters(o,step) || TrafficView::closingBlind(m,o,step,t,latency) ||
                 TrafficView::reversal(m,o,step,t,latency);
        });
      };
      const bool slowing=blind_lane || blind(cmd.world);
      const bool close=std::any_of(tracks.begin(),tracks.end(),[&](const Track& o){
        return o.id>0 && !o.unseen && o.hits>=5 && t-o.stamp<.25 &&
               o.radius>=.32 && (p-o.p).squaredNorm()<2.30*2.30;
      });
      const auto outward=check_lane && !slowing && scene.blindTime(cmd.world,t)<.30?
          TrafficView::outwardBrake(m,cmd.world,tracks,t):std::nullopt;
      if(cfg_.sweep && (slowing || close || outward || v.norm()>.60) && !limited_spin_ && !near_walls_ &&
         !grade_turn_ && !plan_.yielding && !plan_.approach && xy<.045 &&
         g.raisedForView() && !g.spinning && left_>(transit_?2.35:1.25) &&
         roomToSpin() && planner_.spinSegment(p,p+.30*v)){
        // Before the gate a bend can momentarily turn the velocity
        // away from the observed lane. Retain the low view of a car
        // whose own measured trail vetoed the crossing.
        std::optional<V2> look=blind_lane;
        if(far_gate && slowing && !look){
          const auto id=std::find_if(tracks.begin(),tracks.end(),[&](const Track& o){
            return enters(o,cmd.world);
          });
          if(id!=tracks.end()) look=id->p;
        }
        auto rate=look?CrossingWatch{p,*look}.rate(m):TrafficView::rate(m,cmd.world,tracks,t);
        if(!rate && !look && outward) rate=outward;
        if(!rate && !look && far_gate && slowing && tracks.size()>1 && v.norm()<.95){
          if(auto both=CrossingQueue::brakingView(tracks,p,cmd.world,t))
            rate=CrossingWatch{p,*both}.rate(m);
        }
        if(!rate && !look && plan_.around_lane && !transit_ && !watch_ && tracks.size()==1){
          const auto* lane=reversal_.lane(t);
          if(lane && lane->separates(p,goal_->p,t)){
            if(auto both=CrossingQueue::detourView(*lane,tracks.front(),p,cmd.world,t))
              rate=CrossingWatch{p,*both}.rate(m);
          }
        }
        if(rate) cmd.yaw_rate=*rate;
      }
      if(slowing){
        const V2 initial=cmd.world;
        cmd.world.setZero();
        for(double f:{.75,.5,.25}) if(!blind(f*initial) &&
            (!blind_lane || !recent_lane_.blindApproach(p,v,f*initial,tracks,t,latency))){
          cmd.world=f*initial;
          break;
        }
        detail_=ahead?"CHECK_AHEAD":blind_lane?"LANE_VIEW":"TRAFFIC_VIEW";
      }
    }
    if(phase_==Phase::drive && watch_ && plan_.yielding && view_wait_<0. && !cmd.rest &&
       !limited_spin_ && !near_walls_ && xy<.045 && g.raisedForView() && !g.spinning &&
       roomToSpin() && planner_.spinSegment(p,p+.25*v)){
      if(auto rate=watch_->rate(m)){
        cmd.yaw_rate=*rate;
        if(detail_=="YIELD_CROSSING") detail_="WATCH_CROSSING";
      }
    }
    // A new path can invalidate the exit command without putting the
    // chassis outside the lane. Preserve observation while braking or
    // following that new path. Never override a turn, a sweep, or the
    // sensor and obstacle checks on the chosen velocity.
    if(cfg_.field_grade && cfg_.sweep && phase_==Phase::drive && !transit_ &&
       crossing_queue_.observingExit(t) && crossing_car && !capture_view &&
       !limited_spin_ && !near_walls_ && !hold_travel_heading && !grade_turn_ &&
       !plan_.parked && !plan_.approach && !plan_.departure && !cmd.rest &&
       view_wait_<0. && xy<.040 && g.raisedForView() && !g.spinning &&
       roomToSpin() && planner_.spinSegment(p,p+.23*v)){
      if(auto look=crossing_queue_.retreatView(p,v,cmd.world,*crossing_car,t)){
        if(auto rate=CrossingWatch{p,*look}.rate(m)){
          cmd.yaw_rate=*rate;
          if(detail_.empty() || detail_=="TRAFFIC_VIEW") detail_="RETREAT_VIEW";
        }
      } else if(auto forward=crossing_queue_.exitView(p,v,cmd.world,*crossing_car,t)){
        if(auto rate=CrossingWatch{p,*forward}.rate(m)) cmd.yaw_rate=*rate;
      }
    }
    if(pivot_view && phase_==Phase::dock && dock_==Dock::approach &&
       bend_ && *bend_==turn_point_ && !cmd.rest){
      // Keep no turn target when sight of the face is lost. The full
      // stop, pivot observation and rotation checks remain mandatory.
      heading_=m.base.heading();
      cmd.yaw_rate=pivot_view->rate;
      detail_=pivot_view->parallel?"PIVOT_PARALLEL":"PIVOT_BRAKE";
    }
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
                      (plan_.parked && (phase_==Phase::dock || phase_==Phase::settle)) ||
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
