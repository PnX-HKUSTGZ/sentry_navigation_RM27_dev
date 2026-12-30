#include "sentry/crossing_queue.hpp"

namespace sentry {
void RecentLane::observe(const Track& car,double t){
  if(car.id<=0 || car.unseen || car.hits<4 || car.split_axis>=0 ||
     t<car.stamp || t-car.stamp>.18 || car.moving_stamp!=car.stamp ||
     car.v.norm()<.40 || car.v.norm()>1.65 || car.radius<.30 || car.radius>.61 ||
     !car.p.allFinite() || !car.v.allFinite()) return;
  // Several control ticks can refer to the same lidar exposure.
  for(const auto& hit:marks_)
    if(hit.id==car.id && car.stamp-hit.t<.060) return;
  marks_[next_]={car.p,car.stamp,car.radius,car.id};
  next_=(next_+1)%marks_.size();
}

bool RecentLane::entering(const Track& car,const V2& p,const V2& v,const V2& command,
                          double t,double delay) const {
  if(car.id<=0 || car.unseen || car.hits<7 || car.radius<.30 ||
     t<car.stamp || t-car.stamp>.42 || car.moving_stamp<0. ||
     t-car.moving_stamp>1.25 || (p-car.p).squaredNorm()>2.75*2.75 ||
     command.squaredNorm()<.01 || v.squaredNorm()>2.6*2.6) return false;
  const V2 coast=p+(.15+std::clamp(delay,0.,.10))*v;
  const V2 step=.27*command;
  int samples=0;
  double far=0.;
  bool closer=false;
  for(const auto& hit:marks_){
    if(car.id!=hit.id || hit.t>t || t-hit.t>Track::return_time) continue;
    const double separation=(car.p-hit.p).norm();
    if(separation>1.78) continue;
    ++samples;
    far=std::max(far,separation);
    // Never stop a withdrawal or a car that has already entered
    // the lane. The normal closing and emergency checks still apply.
    const double radius=kRadius+std::max(.45,hit.radius);
    const V2 delta=coast-hit.p;
    if(delta.squaredNorm()<(radius+.045)*(radius+.045)) return false;
    const double along=std::clamp(-delta.dot(step)/step.squaredNorm(),0.,1.);
    const double guard=std::min(radius+.17,delta.norm()-.006);
    if((delta+along*step).squaredNorm()<guard*guard) closer=true;
  }
  return closer && samples>=5 && far>.40;
}

// The target for lane observation must be unique *along this chord*.
// An unrelated car visible through a gap can be several metres away.
// Bound the distance every other body could travel since its scan up
// to the end of the clearing rollout. No obstacle is removed from the
// planner, the spin check, or the live brake prediction.
const Track* CrossingQueue::conflict(const std::vector<Track>& tracks,
                                     const V2& p,const V2& end,double t){
  if(tracks.size()==1) return &tracks.front();
  if(!p.allFinite() || !end.allFinite() || !std::isfinite(t)) return nullptr;
  const V2 span=end-p;
  const double length2=std::max(1.e-10,span.squaredNorm());
  const Track* selected=nullptr;
  for(const auto& car:tracks){
    if(!car.p.allFinite() || !car.v.allFinite() || !car.brake_hint.allFinite() ||
       !car.inbound.allFinite() || !std::isfinite(car.stamp+car.radius) ||
       car.stamp>t || car.radius<=0.) return nullptr;
    const double speed=std::max({2.35,car.v.norm()+.70,car.inbound.norm()+.70,
                                car.brake_hint.norm()+.70});
    const double reach=kRadius+std::max(.55,car.radius)+.32+speed*(t-car.stamp+1.03);
    const V2 delta=car.p-p;
    const double u=std::clamp(delta.dot(span)/length2,0.,1.);
    if((delta-u*span).squaredNorm()>reach*reach) continue;
    if(selected) return nullptr;
    selected=&car;
  }
  return selected;
}

void CrossingQueue::observe(const Track& o,double t){
  if(id_ && (t<last_ || t-last_>.48 || o.id!=id_)) *this={};
  if(o.id<=0 || o.hits<6 || o.unseen || !o.p.allFinite() || !o.v.allFinite() ||
     o.stamp<=last_ || t<o.stamp || t-o.stamp>.22 || o.moving_stamp<0. ||
     o.stamp-o.moving_stamp>2.3 || !(o.radius>=.30 && o.radius<=.61)) return;
  if(!id_){
    id_=o.id;origin_=a_=b_=o.p;begin_=last_=o.stamp;return;
  }
  const V2 delta=o.p-origin_;
  if(!axis_.isZero() && turns_ &&
     (o.radius<.36 || std::abs(o.v.dot(normal(axis_)))>.24)) return;
  last_=o.stamp;
  if(axis_.isZero()){
    if(delta.norm()<.48) return;
    axis_=delta.normalized();
    direction_=1;
    extreme_=delta.norm();
  }
  const double s=delta.dot(axis_);
  if(std::abs(delta.dot(normal(axis_)))>.24){*this={};return;}
  if((o.p-a_).dot(axis_)<0.) a_=o.p;
  if((o.p-b_).dot(axis_)>0.) b_=o.p;
  if(direction_*(s-extreme_)>=0.) extreme_=s;
  else if(direction_*(s-extreme_)<-.30 && direction_*o.v.dot(axis_)<-.28){
    ++turns_;
    direction_=-direction_;
    extreme_=s;
  }
}

bool CrossingQueue::opening(const V2& p,const V2& v,const V2& end,const V2& lane,
                    const Track& o,double t,double cap,double delay){
  const double age=t-o.stamp,travel=(end-p).norm(),speed=o.v.dot(lane);
  if(age<0. || age>.16 || speed<.48 || speed>1.45 || travel<1.60 || travel>3.1 ||
     cap<2.4 || o.inbound.dot(lane)<.44 || std::abs(o.v.dot(normal(lane)))>.16 ||
     t-o.moving_stamp>.18 || !o.returnSweep(t).isZero()) return false;
  const V2 unit=(end-p)/travel;
  const double reverse=std::clamp(1.5*speed,1.15,1.65);
  const double guard=kRadius+std::max(.45,o.radius)+.115;
  V2 pos=p,vel=v,command=v;
  const double lag=.035+std::clamp(delay,0.,.10);
  for(int k=1;k<=54;++k){
    const double h=.02*k;
    const double left=std::max(0.,(end-pos).dot(unit));
    const double desired=std::min({cap,5.6*left,std::sqrt(8.*left)});
    if(h>lag) command+=bounded(desired*unit-command,.16);
    vel+=.145*(command-vel);
    pos+=.02*vel;
    const double u=std::min(h+age,(speed+reverse)/3.);
    const double reach=std::max(0.,-speed*u+1.5*u*u+(h+age-u)*reverse);
    const double along=std::clamp((o.p-pos).dot(lane),0.,reach);
    if((pos-o.p+along*lane).squaredNorm()<guard*guard) return false;
  }
  return true;
}

// Looking straight down the shoulder until the last half metre can
// sweep the low sector completely past a crossing vehicle. Lead the
// measured car by one scan and share that sector with the direction of
// travel. This changes only the look point, never the permitted chord.
static V2 shoulderLook(const V2& p,const V2& stop,const Track& car,double t){
  const V2 step=stop-p,face=car.position(t+.10)-p;
  const double distance=step.norm();
  if(face.norm()<.55 || distance<.60) return car.p;
  const double weight=std::clamp((distance-.60)*.42,0.,.43);
  return p+(1.-weight)*face+weight*face.norm()*step/distance;
}

std::optional<CrossingQueue::Step> CrossingQueue::choose(const V2& p,const V2& v,const V2& goal,const Track& o,
                          double t,double cap,double delay,const std::function<bool(const V2&)>& clear){
  // A proposed departure can still be vetoed by visibility or braking.
  // If we did not leave the shoulder the old forecast no longer applies.
  // Wait for a new scan and a fresh opening before trying again.
  if(passing_>=0. && have_shoulder_ && t-passing_>.35 &&
     (p-shoulder_).norm()<.28 && v.norm()<.35 && clear(p)){
    auto waiting=*this;
    waiting.passing_=-1.;
    if(auto rest=waiting.shelter(p,v,o,t)){
      passing_=-1.;
      return rest;
    }
  }
  if(passing_>=0.){
    if(t>=passing_ && t-passing_<1.4 && (p-end_).dot(out_)>.52 &&
       (p-end_).norm()>.70 && clear(end_))
      return Step{end_,p+1.2*((end_-p).normalized()+(o.p-p).normalized()),true};
    return {};
  }
  if(id_<=0 || o.id!=id_ || o.unseen || t<last_ || t<o.stamp ||
     (b_-a_).norm()>2.30 || t-o.moving_stamp>(have_shoulder_?1.44:.78)) return {};
  // During a first, sustained approach toward the end of a crossing,
  // move *along our own shoulder*, never into the lane. Stage against
  // the destination's projection. The extremum moves on every exposure
  // until the car first turns, and is a poor stopping reference here.
  if(!turns_){
    if(o.stamp!=last_ || t-last_>.17 || last_-begin_<1.02 ||
       (b_-a_).norm()<.75 || o.radius<.35 || o.radius>.55 ||
       (!have_shoulder_ && (o.v.norm()<.39 || o.v.norm()>1.25))) return {};
    const V2 line=(b_-a_).normalized();
    const V2 toward=std::copysign(1.,(goal-o.p).dot(normal(line)))*normal(line);
    const double after=(goal-o.p).dot(toward),before=(o.p-p).dot(toward);
    const double along=(o.p-goal).dot(line),side=(p-goal).dot(line);
    if(after<.70 || after>1.14 || before<1.12 || before>2.05 ||
       side<-2.52 || side>(have_shoulder_?-.12:-1.22) ||
       along<-.53 || along>.25 || std::abs(o.v.dot(toward))>.14 ||
       o.inbound.dot(line)<.46 || t-o.moving_stamp>.83) return {};
    for(double offset:{.32,.38,.44,.50,.56,.62,.68}){
      const V2 stop=goal-(after+1.12)*toward-offset*line;
      if((stop-p).norm()>2.48 || !clear(stop) ||
         !clear(stop+.078*line-.038*toward)) continue;
      if((p-stop).norm()>.60) return Step{stop,shoulderLook(p,stop,o,t),false};
      if((p-stop).norm()<.09 && v.norm()<.23 && clear(p)) return Step{p,o.p,false};
      return Step{stop,o.p,false};
    }
    return {};
  }
  if(last_-begin_<1.50 || (b_-a_).norm()<.82) return {};
  if(o.stamp!=last_ || t-last_>.17){
    // A clipped track may exaggerate lateral motion. Do not use it
    // to enter the lane, nor to start a new detour. Only the current
    // shoulder can be held briefly while checking the next scan.
    if(t-last_<.46 && t-o.stamp<.39 && v.norm()<.85 &&
       (p-shoulder_).norm()<.26 && have_shoulder_ && clear(p))
      return Step{p,o.p,false};
    return {};
  }
  // Use the endpoint nearest the requested destination, independently
  // of the orientation of the vehicle and which way it first passed.
  const bool first=(goal-a_).squaredNorm()<(goal-b_).squaredNorm();
  const V2 base=first?a_:b_;
  const V2 axis=(first?b_-a_:a_-b_).normalized();
  const V2 outward=std::copysign(1.,(p-base).dot(normal(axis)))*normal(axis);
  const double after=(base-goal).dot(outward),before=(p-base).dot(outward);
  const double shift=(o.p-base).dot(axis);
  const double side=(p-base).dot(axis);
  if(std::abs((goal-base).dot(axis))>.34 || after<.62 || after>1.45 ||
     before<.91 || before>1.75 || side<.02 || side>2.45 ||
     std::abs(o.v.dot(outward))>.21) return {};
  const double width=kRadius+std::max(.45,o.radius);
  const double away=o.v.dot(axis);
  if(side<.79 && shift>.78 && shift-side>.45 && away>.48){
    // The exit is beyond the near end, not between the two observed
    // turns. Require the entire chord to fit on the same floor.
    for(double room:{1.02,.96,.90,.84,.78,.72,.66}){
      const V2 exit=base-room*axis-std::max(1.18,after+.22)*outward;
      if(clear(exit) && opening(p,v,exit,axis,o,t,cap,delay))
        return Step{exit,p+1.2*((exit-p).normalized()+(o.p-p).normalized()),true};
    }
  }
  // Remain on the original side. Both the present stop and the new
  // stop must clear the entire observed lane, not just the current car.
  if(before<width+.12 || shift>1.46) return {};
  // Start rolling along the shoulder while the car opens a gap. Until
  // the rollout accepts the whole crossing the stopping point remains
  // outside every position on the measured lane, even on a reversal.
  const bool advancing=have_shoulder_ && away>.45 && shift>.47 && side<.84 &&
      o.inbound.dot(axis)>.43 && t-o.moving_stamp<.19 && o.returnSweep(t).isZero();
  for(double along:{.20,.26,.32,.38,.44,.50,.56,.62,.68}){
    if(!advancing && along<.32) continue;
    const V2 stop=base+along*axis+std::max(width+.21,advancing?1.06:1.12)*outward;
    if((p-stop).norm()>2.25 || !clear(stop) || !clear(stop-.084*axis+.035*outward)) continue;
    const auto range=(p-stop).norm();
    if(range>.62) return Step{stop,shoulderLook(p,stop,o,t),false};
    // Keep the opening and the turning vehicle in the same low sector.
    // Do not provoke a fresh blind launch in response to centimetric
    // changes of the measured end of the lane.
    const V2 look=base+std::clamp(.36*shift,.08,.26)*axis;
    if(range<(advancing?.072:.115) && v.norm()<.21 && clear(p)) return Step{p,look,false};
    return Step{stop,look,false};
  }
  return {};
}

std::optional<CrossingQueue::Step> CrossingQueue::shelter(const V2& p,const V2& v,
                                                            const Track& o,double t) const {
  if(!staged() || id_<=0 || o.id!=id_ || o.unseen || t<last_ || t-last_>.53 ||
     t<o.stamp || t-o.stamp>.46 || t-o.moving_stamp>1.98 ||
     (p-shoulder_).norm()>.52 || v.norm()>1.22 || axis_.isZero()) return {};
  const V2 n=normal(axis_);
  const double width=kRadius+std::max(o.radius,.46);
  // This is a veto on rolling into a measured corridor, not an
  // alternative to an escape from inside that corridor.
  if(std::abs((p+.19*v-a_).dot(n))<width+.035 || (p-o.p).norm()<width+.09) return {};
  const V2 face=.65*o.p+.35*(a_+axis_*(p-a_).dot(axis_));
  return Step{p,face,false};
}

// A cell may be temporarily unavailable to the planner due to the
// swept cost of a crossing. Only remain here if the whole stopping
// segment clears that car, its measured lane, and every other track.
// This check may request zero translation only, never a side step.
std::optional<V2> CrossingQueue::stationaryView(const V2& p,const V2& v,
    const std::vector<Track>& tracks,double t) const {
  if(!staged() || !turns_ || t<last_ || t-last_>.44 ||
     (p-shoulder_).norm()>.32 || v.norm()>.34 || (b_-a_).norm()<.79) return {};
  const V2 lane=(b_-a_).normalized();
  const V2 side=normal(lane);
  const V2 brake=p+.20*v;
  const auto pos=[&](const V2& q){
    return std::abs((q-a_).dot(side));
  };
  std::optional<V2> look;
  for(const auto& o:tracks){
    if(t<o.stamp || !o.p.allFinite() || !o.v.allFinite() || !std::isfinite(o.radius)) return {};
    const double margin=kRadius+o.radius+.101;
    const V2 r=o.position(t)-brake;
    const double h=std::clamp(-r.dot(o.v)/std::max(1.e-9,o.v.squaredNorm()),0.,.63);
    if((r+h*o.v).norm()<margin || (p-o.position(t)).norm()<margin) return {};
    if(o.id==id_){
      if(o.unseen || t-o.stamp>.31 || t-o.moving_stamp>1.85 ||
         std::min(pos(p),pos(brake))<kRadius+std::max(o.radius,.47)+.108 ||
         std::abs((o.p-a_).dot(side))>.15 || std::abs(o.v.dot(side))>.21 ||
         o.brake_hint.dot(side)*r.dot(side)<-.16) return {};
      look=.70*o.p+.30*(a_+(p-a_).dot(lane)*lane);
    } else if(t-o.stamp>.32 || r.norm()<margin+.34 || o.v.norm()>.15) return {};
  }
  return look;
}

std::optional<CrossingQueue::Exit> CrossingQueue::clearing(const V2& p,const V2& v,
    const V2& previous,const Track& o,double t,double cap,double delay,double dt,
    const char** veto) const {
  const auto reject=[&](const char* reason)->std::optional<Exit>{
    if(veto) *veto=reason;
    return {};
  };
  const double age=t-o.stamp;
  if(!crossingAt(t) || id_<=0 || o.id!=id_ ||
     o.hits<8 || o.unseen || !(age>=0. && age<=.16) || o.split_axis>=0 ||
     !(o.radius>=.32 && o.radius<=.60) || !(cap>=2.40 && cap<=4.) || delay<0. || delay>.09 ||
     !p.allFinite() || !v.allFinite() || !previous.allFinite() || !(dt>0. && dt<=.055) ||
     !o.p.allFinite() || !o.v.allFinite() || o.v.norm()>1.35 || axis_.isZero()) return reject("measurement");
  const V2 rel=end_-p;
  const double left=rel.norm(),forward=-v.dot(out_);
  if(forward<.80 || -previous.dot(out_)<1.18 || left<.47 || left>3.1 ||
     -rel.dot(out_)<.99*left || std::abs(normal(out_).dot(v))>.45 ||
     std::abs(normal(axis_).dot(o.p-a_))>.14 || std::abs(o.v.dot(normal(axis_)))>.25)
    return reject("alignment");
  const V2 unit=rel/left;
  const double speed=std::min({cap,8.*dt+previous.norm(),std::sqrt(7.0*std::max(.0,left-.18))});
  const V2 cmd=speed*unit;
  if((cmd-previous).norm()>.58) return reject("slew");

  // A stationary, just-braking or reversing car may already have
  // begun its return. Cover both directions, even if the observed
  // speed is zero, with a speed floor above the measured crossings.
  // Transverse uncertainty grows over the approach. The live lidar,
  // braking and floor checks still apply on every controller tick.
  const V2 lane=(b_-a_).normalized(),side=normal(lane);
  const double bound=std::clamp(1.35*o.inbound.norm(),1.15,1.62);
  const double transverse=std::max(.09,std::abs(o.v.dot(side)));
  const double width=kRadius+std::max(.45,o.radius)+.085;
  V2 pos=p,velocity=v,desired=previous;
  for(int k=0;k<=46;++k){
    const double h=.02*k;
    const V2 r=pos-o.p;
    const double reach=(age+h)*std::max(bound,o.v.norm());
    const double along=std::max(0.,std::abs(r.dot(lane))-reach);
    const double across=std::max(0.,std::abs(r.dot(side))-transverse*(age+h));
    if(std::hypot(along,across)<width) return reject("reach");
    if(h>=delay){
      const double distance=std::max(.0,(end_-pos).dot(unit));
      const V2 target=std::min({cap,std::sqrt(7.*std::max(.0,distance-.18)),4.*distance})*unit;
      desired+=bounded(target-desired,.16);
    }
    velocity+=.14*(desired-velocity);
    pos+=.02*velocity;
  }
  return Exit{cmd,p+unit+(o.p-p).normalized()};
}

} // namespace sentry
