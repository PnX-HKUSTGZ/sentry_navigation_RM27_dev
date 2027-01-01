#include "sentry/crossing_queue.hpp"

namespace sentry {
// On a long wait the first observed lateral ends can drift away from
// both current corners. Allow a second, independently stable set of six
// dense scans to corroborate the *same plane*. Keep the original normal
// limit and a common interior containing the goal. Never roll the
// reference forward indefinitely or turn a lost corner into free space.
bool StoppedEdge::overlap(const Track& o,const V2& goal,double low,double high,double near){
  if(o.strip.observations<650 || !(o.moving_stamp>=0.)){
    recent_={};return false;
  }
  if(o.stamp>recent_.back().t){
    std::move(recent_.begin()+1,recent_.end(),recent_.begin());
    recent_.back()={o.stamp,low,high,near};
  }
  if(!id_ || recent_.front().t<0. || o.stamp-recent_.front().t<.48 ||
     o.stamp!=recent_.back().t || o.stamp-o.moving_stamp<Track::return_time)
    return false;
  double l=low,r=high,min_l=l,max_r=r,front=near,back=near;
  for(const auto& a:recent_){
    l=std::max(l,a.left);min_l=std::min(min_l,a.left);
    r=std::min(r,a.right);max_r=std::max(max_r,a.right);
    front=std::max(front,a.plane);back=std::min(back,a.plane);
  }
  const double x=goal[1-face_.axis];
  return l-min_l<=.022 && max_r-r<=.022 && front-back<=.025 &&
         std::max(std::abs(low-left_),std::abs(high-right_))<=.065 &&
         std::abs((high-low)-(right_-left_))<=.020 &&
         x>std::max(l,left_)+.10 && x<std::min(r,right_)-.10;
}

std::optional<Track::Face> StoppedEdge::observe(const Track& o,const V2& p,
                                                  const V2& goal,double t){
  const auto reject=[&]()->std::optional<Track::Face>{*this={};return {};};
  // Use only extrema of actual returns. The expanded box, the centre
  // estimate and the forecast cannot establish a face on their own.
  if(o.id<=0 || o.unseen || o.hits<8 || !o.parked() || o.departing ||
     !o.v.isZero() || !o.brake_hint.isZero() || o.split_axis>=0 ||
     o.strip.observations<100 || !o.strip.low.allFinite() || !o.strip.high.allFinite() ||
     !(t>=o.stamp && t-o.stamp<=.16) || !o.p.allFinite() || !p.allFinite() ||
     !goal.allFinite() || !(o.radius>=.33 && o.radius<=.58) ||
     (o.moving_stamp>=0. && t-o.moving_stamp<.75)) return reject();
  const V2 size=o.strip.high-o.strip.low;
  const int n=size.x()<size.y()?0:1,u=1-n;
  if(size[n]<.02 || size[n]>.165 || size[u]<.47 || size[u]>.80) return reject();
  const int sign=p[n]>o.p[n]?1:-1;
  const double near=sign>0?o.strip.high[n]:-o.strip.low[n];
  const double low=o.strip.low[u],high=o.strip.high[u];
  if(near-sign*o.p[n]<.13 || near-sign*o.p[n]>.36 ||
     std::abs(.5*(high+low)-o.p[u])>.065 ||
     p[u]<low-.085 || p[u]>high+.085 ||
     goal[u]<low+.035 || goal[u]>high-.035 ||
     sign*p[n]-near<kRadius+.15 || sign*p[n]-near>1.35 ||
     sign*goal[n]-near<kRadius+.15) return reject();
  // Multiple callbacks in one scan must not build confidence. A new
  // face, a missed scan, sliding endpoints or normal motion restart it.
  const bool continuous=o.id==id_ && face_.axis==n && face_.sign==sign &&
      o.stamp>=face_.last && o.stamp-face_.last<=.15 && std::abs(near-near_)<=.025;
  const bool lateral=std::abs(low-left_)>.038 || std::abs(high-right_)>.038;
  const bool same_plane=continuous && overlap(o,goal,low,high,near);
  if(!continuous || (lateral && !same_plane)){
    *this={};id_=o.id;begin_=o.stamp;left_=low;right_=high;near_=near;
    face_.axis=n;face_.sign=sign;face_.limit=near;
    overlap(o,goal,low,high,near);
  }
  if(o.stamp>face_.last){
    if(face_.frames && o.stamp-face_.last<.055) return reject();
    ++face_.frames;
    face_.last=o.stamp;
    face_.limit=std::max(face_.limit,near);
  }
  if(face_.frames<6 || face_.last-begin_<.48 || sign*goal[n]-face_.limit<kRadius+.15)
    return {};
  return face_;
}

// After a crossing the destination can still be inside a reversal
// reserve. A stable side is a better reference for the waiting line
// than the last velocity of a decelerating car. Project the destination
// onto a line wholly outside the remaining sweep, including the worst
// possible increase in its length if there is no further exposure.
std::optional<CrossingQueue::Step> CrossingQueue::alongFace(
    const V2& p,const V2& v,const V2& goal,const Track& car,double t){
  const auto& f=car.face;
  if(car.id<=0 || car.hits<8 || car.split_axis>=0 || car.shapeKnown() ||
     !car.confirmedFace(t) || f.last!=car.stamp || f.frames<6 || t-f.last>.16 ||
     f.axis<0 || f.axis>1 || std::abs(f.sign)!=1 || car.strip.observations<100 ||
     !car.brake_hint.isZero() || !(car.radius>=.33 && car.radius<=.58) ||
     !p.allFinite() || !goal.allFinite() || !car.p.allFinite() || !v.allFinite() ||
     !car.inbound.allFinite() || !std::isfinite(f.limit) || v.norm()>.72 ||
     !(t-car.moving_stamp>=.75 && t-car.moving_stamp<Track::return_time)) return {};
  const V2 n=f.sign*V2::Unit(f.axis);
  const V2 sweep=car.returnSweep(t);
  if(sweep.norm()<.05 || std::abs(sweep.normalized().dot(n))>.17 ||
     car.faceSeparation(goal)<kRadius+.080) return {};
  const double radius=kRadius+std::max(.46,car.radius)+.20;
  const double reserve=radius+car.remainingReturn(t)*std::max(0.,sweep.normalized().dot(n));
  const double here=(p-car.p).dot(n),there=(goal-car.p).dot(n);
  if(here<reserve || here+.20*v.dot(n)<reserve || there<.70 || there>=radius ||
     std::abs((goal-p).dot(normal(n)))<.08 || (goal-p).norm()>1.30) return {};
  const V2 end=goal+(reserve-there)*n;
  if((end-p).norm()>.68 || (goal-end).norm()>=.90*(goal-p).norm()) return {};
  return Step{end,.6*goal+.4*car.p,false};
}

// Multiple reservations can prevent using a single-car opening even
// after the crossing. While the goal is blocked, a short step parallel
// to the observed traffic may still be possible. Never cross the lane,
// combine tracks, or approach a remote reservation within its reach.
std::optional<CrossingQueue::Step> CrossingQueue::parallelWait(
    const V2& p,const V2& v,const V2& goal,const std::vector<Track>& tracks,double t){
  const V2 route=goal-p;
  if(tracks.size()<2 || !p.allFinite() || !v.allFinite() || !goal.allFinite() ||
     !std::isfinite(t) || v.norm()>.64 || route.norm()<.35 || route.norm()>1.48)
    return {};
  const Track* car=nullptr;
  for(const auto& o:tracks){
    if(!o.p.allFinite() || !o.v.allFinite() || !o.inbound.allFinite() ||
       !o.brake_hint.allFinite() || !(o.radius>0. && o.radius<=.85) ||
       !std::isfinite(t-o.stamp) || t<o.stamp) return {};
    if((o.p-p).norm()>=3.30) continue;
    // If two nearby vehicles are able to block the step, ordinary
    // waiting and emergency withdrawal retain priority.
    if(car || o.id<=0 || o.hits<6 || o.unseen || o.split_axis>=0 ||
       o.radius<.30 || o.radius>.60 || t-o.stamp>.17 || o.strip.observations<80 ||
       !(o.moving_stamp>=0. && o.moving_stamp<=o.stamp && t-o.moving_stamp<=Track::return_time) ||
       o.inbound.norm()<.38 || o.inbound.norm()>1.42) return {};
    car=&o;
  }
  if(!car) return {};
  const V2 lane=car->inbound.normalized();
  const V2 n=std::copysign(1.,(p-car->p).dot(normal(lane)))*normal(lane);
  const double across=(goal-car->p).dot(n),along=route.dot(lane);
  const double room=kRadius+std::max(.46,car->radius)+.23;
  // Reserve an infinite line in both directions. Add the measured
  // transverse motion through the braking horizon, including exposure
  // age. An uncertain lane or transverse drift invalidates the step.
  const double closing=std::max({0.,car->v.dot(n),car->brake_hint.dot(n)});
  const double ahead=(p-car->p).dot(n)+std::min(0.,.22*v.dot(n));
  if(across<.68 || across>=1.05 || ahead>1.54 || std::abs(along)<.14 ||
     std::abs((goal-car->p).dot(lane))>1.20 || std::abs(car->v.dot(n))>.12 ||
     closing>.12 || ahead<room+(.80+t-car->stamp)*closing) return {};
  const V2 step=std::clamp(along,-.48,.48)*lane;
  if(step.dot(v)<-.05) return {};
  for(const auto& o:tracks){
    if(&o==car) continue;
    const double speed=std::max({2.35,o.v.norm()+.70,o.inbound.norm()+.70,o.brake_hint.norm()+.70});
    const double reach=kRadius+std::max(.55,o.radius)+.32+speed*(t-o.stamp+1.03);
    const V2 r=p-o.p;
    if(r.norm()>reach+step.norm()) continue;
    // A reachable bearing must remain behind the step at the start
    // and at the end of the preview. A stale return can only veto.
    if(step.dot(r)<.10*step.norm()*r.norm() || step.dot(p-o.position(t+.80))<0.)
      return {};
  }
  return Step{p+step,p+step.normalized()+(car->p-p).normalized(),false};
}

// A closing parked face can be out of sight before the robot has
// room to rotate. Retain the original side only as a veto on the
// fallback manoeuvre. It cannot command a withdrawal, alter the track
// or extend the prediction of the closing face.
void RecentLane::leaving(const Track& face,const V2& p,double t){
  if(!face.closing_face || face.id!=0 || face.hits<8 || !face.p.allFinite() ||
     !face.v.allFinite() || !p.allFinite() || !(face.radius>=.28 && face.radius<=.65) ||
     !(t>=face.stamp && t-face.stamp<=.31) ||
     face.v.norm()<.20 || face.v.norm()>1.35) return;
  const V2 axis=face.v.normalized(),offset=p-face.p;
  const V2 n=normal(axis);
  if(offset.dot(axis)<.10 || offset.dot(axis)>1.50 ||
     std::abs(offset.dot(n))<.12 || std::abs(offset.dot(n))>kRadius+face.radius+.09) return;
  initial_={face.p,face.stamp,face.radius};
  away_=std::copysign(1.,offset.dot(n))*n;
  heading_=axis;
}

V2 RecentLane::escapeSide(const V2& p,double t) const {
  if(initial_.t<0. || !(t>=initial_.t && t-initial_.t<=Track::return_time) ||
     !p.allFinite()) return V2::Zero();
  const V2 r=p-initial_.p;
  // Once the body is clear, well behind, or already on the other
  // side, do not insist on crossing the lane to return to this side.
  if(r.dot(heading_)<-.14 || r.dot(heading_)>2.10 ||
     r.dot(away_)<.07 || r.dot(away_)>kRadius+initial_.radius+.34) return V2::Zero();
  return away_;
}

// A single late lidar scan can cause a mandatory stop even though IMU,
// joint data and location are still valid. Remember just one coherent
// moving trail from the last scan. It cannot command a motion, certify
// visibility, or supply a vehicle to the tracker or the planner.
std::optional<RecentLane::BrakeTrail> RecentLane::suspend(double now,double scan) const {
  if(!(scan>0. && now-scan>=.19 && now-scan<.36)) return {};
  BrakeTrail saved;
  saved.held=now;
  for(size_t i=0;i<marks_.size();++i){
    const auto& a=marks_[(next_+marks_.size()-1-i)%marks_.size()];
    if(!a.id || scan-a.t>.88) break;
    if(!saved.count && a.t!=scan) return {};
    if(saved.count && a.id!=saved.points[0].id){
      if(a.t==scan) return {};
      continue;
    }
    if(saved.count && saved.points[saved.count-1].t-a.t>.22) break;
    saved.points[saved.count++]=a;
    if(saved.count==int(saved.points.size())) break;
  }
  if(saved.count<5) return {};
  const auto& last=saved.points[0];
  const auto& first=saved.points[saved.count-1];
  const V2 span=last.p-first.p;
  const double travel=span.norm();
  if(travel<.32 || travel>1.44 || last.t-first.t<.32) return {};
  const V2 u=span/travel;
  for(int i=1;i<saved.count;++i)
    if(std::abs((saved.points[i].p-last.p).dot(normal(u)))>.06 ||
       (saved.points[i-1].p-saved.points[i].p).dot(u)<.015) return {};
  return saved;
}

bool RecentLane::restore(const BrakeTrail& saved,const std::vector<Track>& tracks,double now){
  if(saved.count<5 || !(now>saved.held && now-saved.held<=.095)) return false;
  const auto& last=saved.points[0];
  const auto& first=saved.points[saved.count-1];
  const V2 velocity=(last.p-first.p)/(last.t-first.t);
  for(const auto& o:tracks){
    if(o.id!=last.id || o.unseen || o.split_axis>=0 || o.hits<8 ||
       o.moving_stamp!=o.stamp || !(o.radius>=.30 && o.radius<=.61) ||
       !(now>=o.stamp && now-o.stamp<=.18)) continue;
    const double dt=o.stamp-last.t;
    if(!(dt>=.055 && dt<=.26 && (o.v-velocity).norm()<.35 &&
         (o.p-last.p-dt*velocity).norm()<.075 && o.v.dot(velocity)>.15)) return false;
    // Keep the original age and identity. The new observation, added
    // once by observe(), is the only current estimate of the vehicle.
    for(int i=saved.count-1;i>=0;--i){
      marks_[next_]=saved.points[i];
      next_=(next_+1)%marks_.size();
    }
    return true;
  }
  return false;
}

void RecentLane::observe(const Track& car,double t){
  const V2 span=car.strip.high-car.strip.low;
  const bool side=span.minCoeff()>=.025 && span.minCoeff()<.20 &&
                  span.maxCoeff()>=.40 && span.maxCoeff()<=.78 && car.hits>=8;
  if(car.id>0 && !car.unseen && car.hits>=6 && car.split_axis<0 &&
     t>=car.stamp && t-car.stamp<=.18 && car.strip.observations>=75 &&
     car.v.allFinite() && span.allFinite() && (side || span.minCoeff()>=.20) &&
     span.maxCoeff()<.85){
    auto& store=side?sides_:outlines_;
    auto slot=store.begin();
    for(auto it=slot;it!=store.end();++it){
      if(it->id==car.id){ slot=it;break; }
      if(it->frames.back().t<slot->frames.back().t) slot=it;
    }
    if(slot->id!=car.id && car.stamp>slot->frames.back().t){
      *slot={};
      slot->id=car.id;
    }
    auto& a=slot->frames;
    if(slot->id==car.id && car.stamp>a.back().t){
      std::move(a.begin()+1,a.end(),a.begin());
      a.back()={car.stamp,car.strip.low,car.strip.high,car.v};
    }
  }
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
     t-car.moving_stamp>1.25 || (p-car.p).squaredNorm()>3.70*3.70 ||
     command.squaredNorm()<.01 || v.squaredNorm()>3.20*3.20) return false;
  const V2 coast=p+(.15+std::clamp(delay,0.,.10))*v;
  // At cruise speed a single extra scan can consume 30 cm of
  // shoulder. Include that travel before the brake begins to act.
  const V2 step=std::clamp(.18+.060*v.norm(),.27,.37)*command;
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
  if(closer && samples>=5 && far>.40) return true;
  return samples>=6 && closingOnLane(car,p,v,coast,step,t);
}

// Following a car into a bend, its visible trail can be short even
// after many good scans. When it slows, leave space to brake before
// meeting a possible return head on. A lateral exit, increasing gap or
// an already committed pass must still be able to clear the lane.
bool RecentLane::closingOnLane(const Track& car,const V2& p,const V2& v,const V2& coast,
                               const V2& step,double t) const {
  if(t-car.stamp>.18 || car.radius<.35 || car.split_axis>=0 ||
     car.v.squaredNorm()>1.16*1.16) return false;
  std::array<const Mark*,14> trail{};
  size_t n=0;
  for(size_t i=0;i<marks_.size() && n<trail.size();++i){
    const auto& m=marks_[(next_+marks_.size()-1-i)%marks_.size()];
    if(m.id!=car.id) continue;
    if(m.t>car.stamp || t-m.t>1.35 || m.radius<.35 ||
       (n && trail[n-1]->t-m.t>.165)) break;
    trail[n++]=&m;
  }
  if(n<6) return false;
  const auto& last=*trail[0];
  const double age=t-last.t,dt=last.t-trail[n-1]->t;
  const V2 span=trail[n-1]->p-last.p;
  if(age<0. || age>.82 || dt<.44 || span.norm()<.38) return false;
  const double speed=span.norm()/dt;
  if(speed<.54 || speed>1.60) return false;
  const V2 axis=span.normalized(),side=normal(axis),relative=p-car.p;
  if(relative.dot(axis)<.82*relative.norm() || step.dot(axis)>-.50*step.norm() ||
     (car.p-last.p).norm()>.24) return false;
  if(car.v.norm()>.72*speed){
    // At an oblique merge a fast chassis can use up its entire
    // braking distance before seeing the first sign of deceleration.
    // Reserve the same return corridor while converging from the side.
    // Ordinary following, parallel motion and an exit remain free.
    const double offset=relative.dot(side);
    const double inward=std::copysign(1.,offset);
    if(last.t!=car.stamp || car.v.dot(axis)>-.65*speed ||
       std::abs(car.v.dot(side))>.17 || -v.dot(axis)-speed<1.10 ||
       std::abs(offset)<kRadius+.045 || inward*v.dot(side)>-.60 ||
       inward*step.dot(side)>=-.02) return false;
  }
  for(size_t i=1;i<n;++i){
    const V2 d=trail[i]->p-trail[i-1]->p;
    if(d.dot(axis)<.014 || d.dot(axis)>.22 || std::abs((trail[i]->p-last.p).dot(side))>.08)
      return false;
  }
  // Bound the reservation along the measured direction. It shrinks
  // as the last actual motion ages, even if the stopped car stays in
  // view. It never causes an observation, a retreat or a new route.
  const double reach=std::min({1.72,1.8*speed+.36,(1.23-age)*2.15});
  const auto gap=[&](const V2& q){
    const V2 delta=q-car.p;
    return (delta-std::clamp(delta.dot(axis),0.,reach)*axis).norm();
  };
  const double radius=kRadius+std::max(.45,car.radius);
  const double before=std::min(gap(p),gap(coast));
  return before>radius+.05 && gap(coast+step)<std::min(radius+.18,before-.006);
}

// A car can disappear while the chassis is retreating. Its measured
// trail can end well short of the point where we turn back into its
// path. Use six consecutive views to bound a possible continuation.
// This only inhibits motion toward the lane and directs a fresh look.
// No extrapolated point is sent to the tracker or treated as a return.
std::optional<V2> RecentLane::unseenAhead(const Mark& last,const V2& p,const V2& coast,
                                          const V2& step,double age) const {
  if(!(age>=.32 && age<=Track::return_time) || last.radius<.35) return {};
  std::array<const Mark*,6> trail{};
  size_t n=0;
  for(size_t i=0;i<marks_.size();++i){
    const auto& m=marks_[(next_+marks_.size()-1-i)%marks_.size()];
    if(m.id!=last.id) continue;
    if(m.radius<.35 || (n && trail[n-1]->t-m.t>.15)) return {};
    trail[n++]=&m;
    if(n==trail.size()) break;
  }
  if(n<trail.size()) return {};
  const V2 span=last.p-trail.back()->p;
  const double elapsed=last.t-trail.back()->t;
  if(!(elapsed>=.40 && elapsed<=.68 && span.norm()>.31)) return {};
  const double speed=span.norm()/elapsed;
  if(!(speed>=.56 && speed<=1.60)) return {};
  const V2 axis=span.normalized(),side=normal(axis);
  for(size_t i=1;i<n;++i){
    const V2 delta=trail[i-1]->p-trail[i]->p;
    if(delta.dot(axis)<.028 || delta.dot(axis)>.19 ||
       std::abs((last.p-trail[i]->p).dot(side))>.046) return {};
  }
  const double reach=std::min(2.45,(age+.35)*std::min(1.75,1.30*speed)+.10);
  const double along=(coast-last.p).dot(axis);
  const double lateral=(coast-last.p).dot(side);
  const double radius=kRadius+std::max(.45,last.radius);
  // Stay on the shoulder. Do not stop a vehicle that has already
  // entered, is clearing laterally, or is travelling along the lane.
  if(along<.32 || along>reach || std::abs(lateral)<radius ||
     std::abs((p-last.p).dot(side))<radius ||
     std::copysign(1.,lateral)*step.dot(side)>=-.012 ||
     std::abs(lateral+step.dot(side))>=radius+.24) return {};
  return last.p+axis*std::clamp(along+.35*step.dot(axis),0.,reach);
}

// A track can age out before a tilted scanner next sees a low car.
// Find a recently traversed strip that our next step would enter.
// Once the vehicle is resolved, the ordinary live checks take over.
// On a turn the front and side can separate into two returns. Both
// centroids may then appear nearly stationary. Use four prior broad
// scans of the same car to veto entering its path during this gap.
// Keep each track intact. The last observed face is a look point only.
std::optional<V2> RecentLane::Outline::hiddenEdge(const V2& coast,const V2& step,double t) const{
  const auto& last=frames.back();
  const double age=t-last.t;
  if(!id || frames.front().t<0. || !(age>=.19 && age<.84)) return {};
  for(int k:{0,1}){
    const int j=1-k;
    const double sign=coast[k]>last.high[k]?1.:-1.;
    const auto edge=[&](const Silhouette& r){return sign>0.?r.high[k]:r.low[k];};
    const double along=sign*(coast[k]-edge(last));
    if(along<.23 || along>4.10) continue;
    double low=last.low[j],high=last.high[j],slow=2.,fast=0.,sum=0.;
    double inner_low=low,inner_high=high;
    int wide=0,steps=0;
    for(size_t i=0;i<frames.size();++i){
      const auto& r=frames[i];
      const double width=r.high[j]-r.low[j];
      if(width<.35 || width>.73) break;
      low=std::min(low,r.low[j]);high=std::max(high,r.high[j]);
      inner_low=std::max(inner_low,r.low[j]);inner_high=std::min(inner_high,r.high[j]);
      if(inner_low-low>.044 || high-inner_high>.044) break;
      if(r.high[k]-r.low[k]>.43) ++wide;
      if(!i) continue;
      const double dt=r.t-frames[i-1].t;
      if(!(dt>=.055 && dt<=.15)) break;
      const double speed=sign*(edge(r)-edge(frames[i-1]))/dt;
      slow=std::min(slow,speed);fast=std::max(fast,speed);sum+=speed;
      ++steps;
    }
    const double speed=sum/3.;
    if(steps!=3 || wide<2 || slow<.44 || fast>1.54 || fast-slow>.37 ||
       std::max(sign*last.v[k],sign*frames[2].v[k])>speed-.26) continue;
    const double side=coast[j]>high?1.:-1.;
    const double room=side*(coast[j]-(side>0.?high:low));
    // Leave a committed crossing and every outward step alone.
    const double guard=kRadius+.18,enter=-side*step[j];
    if(room<kRadius+.03 || enter<.025 || room-enter>=guard) continue;
    const double fraction=std::max(0.,room-guard)/enter;
    const double reach=(1.45+age)*speed+kRadius+.14;
    if(along>reach || along+fraction*(sign*step[k]-.35*speed)>reach) continue;
    V2 look;
    look[k]=edge(last);look[j]=.5*(low+high);
    return look;
  }
  return {};
}

// At a right-angle crossing a scanner can see only the side panel.
// A disappearing end can then pull the centroid to a stop in a single
// exposure. Test both ends of the thin strip, independently of the
// centroid trail. Only postpone moving inward from outside the lane.
// No reconstructed point or extrapolated vehicle enters the tracker.
std::optional<V2> RecentLane::Outline::passingSide(const V2& coast,const V2& step,
                                                  const std::vector<Track>& tracks,double t) const{
  const auto& last=frames.back();
  const double age=t-last.t;
  if(!id || frames[1].t<0. || !(age>=.24 && age<=1.50)) return {};
  const int k=last.high.x()-last.low.x()>last.high.y()-last.low.y()?0:1;
  const int n=1-k;
  const double sign=last.v[k]>0.?1.:-1.;
  if(sign*last.v[k]<.44 || std::abs(last.v[n])>.18) return {};
  const double side=coast[n]>last.high[n]?1.:-1.;
  const double inward=-side*step[n];
  if(inward<.025) return {};
  double slow=2.,fast=0.,plane=side>0.?last.high[n]:-last.low[n];
  for(int i=1;i<=3;++i){
    const auto& a=frames[i];
    if(a.high[k]-a.low[k]<.40 || sign*a.v[k]<.28 || std::abs(a.v[n])>.20 ||
       std::max(std::abs(last.high[n]-a.high[n]),std::abs(last.low[n]-a.low[n]))>.045)
      return {};
    plane=std::max(plane,side>0.?a.high[n]:-a.low[n]);
    if(i==1) continue;
    const auto& prev=frames[i-1];
    const double dt=a.t-prev.t;
    if(dt<.055 || dt>.15) return {};
    for(double d:{a.high[k]-prev.high[k],a.low[k]-prev.low[k]}){
      const double speed=sign*d/dt;
      slow=std::min(slow,speed);fast=std::max(fast,speed);
    }
  }
  if(slow<.43 || fast>1.58 || fast-slow>.48) return {};
  const double room=side*coast[n]-plane;
  if(room<kRadius+.035 || room-inward>=kRadius+.24) return {};
  const double leading=sign>0.?last.high[k]:last.low[k];
  const double along=sign*(coast[k]-leading);
  const double reach=std::min(2.45,(age+.62)*fast)+kRadius+.14;
  if(along<-.15 || along>reach || along+sign*step[k]>reach+.25) return {};
  for(const auto& o:tracks)
    if(o.id==id && !o.unseen && t>=o.stamp && t-o.stamp<.21 &&
       o.stamp>last.t && o.split_axis<0 && o.strip.observations>=75 &&
       o.strip.high[k]-o.strip.low[k]>=.40) return {};
  V2 look;
  look[k]=leading+sign*std::min(along,age*.5*(slow+fast));
  look[n]=side*plane;
  return look;
}

std::optional<V2> RecentLane::blindApproach(const V2& p,const V2& v,const V2& command,
                                             const std::vector<Track>& tracks,
                                             double t,double delay,bool* ahead) const {
  if(ahead) *ahead=false;
  if(command.squaredNorm()<.01 || v.squaredNorm()>2.6*2.6) return {};
  const V2 coast=p+(.15+std::clamp(delay,0.,.10))*v;
  const V2 step=.35*command;
  std::optional<V2> look;
  double nearest=1.e9;
  std::array<int,64> checked;
  size_t n=0;
  for(size_t i=0;i<marks_.size();++i){
    const auto& last=marks_[(next_+marks_.size()-1-i)%marks_.size()];
    const double age=t-last.t;
    // Allow three lidar periods to resolve a *live* ambiguous return.
    // A missed vehicle keeps exactly the original expiry below.
    if(last.id<=0 || age<0. || age>Track::return_time+.30 ||
       std::find(checked.begin(),checked.begin()+n,last.id)!=checked.begin()+n)
      continue;
    checked[n++]=last.id;
    if(age<.245 || (last.p-p).squaredNorm()>3.*3.) continue;
    const auto live=std::find_if(tracks.begin(),tracks.end(),[&](const auto& o){
         return o.id==last.id && !o.unseen && o.hits>=4 &&
                t>=o.stamp && t-o.stamp<=.245;
       });
    // The first enlarged return after a clipped corner may still have
    // zero filtered velocity. It confirms occupancy but cannot resolve
    // a reversal. Keep checking the measured lane until either a stable
    // footprint or a moving track takes over. No new mark is inserted.
    const bool resolving=live!=tracks.end() && age>1.25 && live->hits>=7 &&
        live->stamp>last.t && !live->shapeKnown() && live->v.squaredNorm()<.34*.34 &&
        live->radius>=.17 && live->radius<=.70 && (live->p-last.p).squaredNorm()<1.35*1.35;
    if(!resolving && (age>Track::return_time ||
                       (live!=tracks.end() && live->radius>=.30))) continue;
    if(live==tracks.end()){
      if(auto next=unseenAhead(last,p,coast,step,age)){
        if(ahead) *ahead=true;
        return next;
      }
    }
    int samples=0;
    double span=0.,before=1.e9,after=1.e9;
    V2 target=last.p;
    for(const auto& hit:marks_){
      if(hit.id!=last.id || hit.t>last.t || last.t-hit.t>1.26) continue;
      const double separation=(last.p-hit.p).norm();
      if(separation>1.78) continue;
      ++samples;
      span=std::max(span,separation);
      const V2 delta=coast-hit.p;
      const double radius=kRadius+std::max(.45,hit.radius);
      before=std::min(before,delta.norm()-radius);
      const double along=std::clamp(-delta.dot(step)/step.squaredNorm(),0.,1.);
      const double gap=(delta+along*step).norm()-radius;
      if(gap<after){after=gap;target=hit.p;}
    }
    if(samples>=5 && span>.36 && before>.06 && after<before-.006 &&
       after<.32 && after<nearest){
      look=resolving?.35*target+.65*live->p:.65*target+.35*last.p;
      nearest=after;
    }
  }
  if(!look) for(const auto& outline:outlines_)
    if(auto edge=outline.hiddenEdge(coast,step,t)) return edge;
  if(!look) for(const auto& side:sides_)
    if(auto edge=side.passingSide(coast,step,tracks,t)){
      if(ahead) *ahead=true;
      return edge;
    }
  return look;
}

static double attentionReach(const Track& o,double t){
  const double guard=kRadius+std::max(.48,o.radius)+.26;
  const double speed=std::max({1.50,o.v.norm()+.70,o.inbound.norm()+.70,
                               o.brake_hint.norm()+.70});
  return guard+speed*(t-o.stamp+.42);
}

// Detect the car to look at when a stationary vehicle guards a goal.
// Other tracked bodies can prevent travel without preventing a fresh
// look. Do not pick between competing nearby hazards. The unmodified
// list is still required for every route and brake check.
const Track* CrossingQueue::watchTarget(const std::vector<Track>& tracks,
                                        const V2& p,const V2& goal,double t){
  if((goal-p).squaredNorm()>1.60*1.60) return nullptr;
  const Track* target=nullptr;
  for(const auto& o:tracks){
    if(!o.p.allFinite() || !o.v.allFinite() || !o.inbound.allFinite() ||
       !o.brake_hint.allFinite() || !(t>=o.stamp) ||
       !std::isfinite(o.radius) || o.radius<=0.) return nullptr;
    const double age=t-o.stamp;
    if(o.id>0 && o.hits>=4 && !o.unseen && age<=.40 && o.radius>=.30 &&
       (o.p-goal).norm()<1.74 && (o.p-p).norm()<2.50){
      if(target) return nullptr;
      target=&o;
    } else {
      if((o.p-p).norm()<attentionReach(o,t)) return nullptr;
    }
  }
  return target;
}

// Keep the actual departure corridor (including the two flanks checked
// by Perception) close to the low sector centre. A bisector alone may
// leave the opposite flank permanently out of view. Keep the car in
// the same sector, or defer to the complete sweep if the angle is wide.
std::optional<V2> CrossingQueue::departureView(const V2& p,const V2& command,
                                               const Track& subject,double t,
                                               const ParkedApproach* parked){
  if(subject.id<=0 || subject.hits<6 || subject.unseen || subject.split_axis>=0 ||
     !(t>=subject.stamp && t-subject.stamp<=.25) ||
     !(subject.radius>=.30 && subject.radius<=.61) ||
     !p.allFinite() || !command.allFinite() || !subject.p.allFinite() ||
     command.squaredNorm()<.04) return {};
  const V2 face=subject.p-p;
  if(face.norm()<.78 || face.norm()>2.25) return {};
  const V2 drive=command.normalized(),toward=face.normalized();
  if(toward.dot(drive)<.24) return {};
  // A replan to a pivot can otherwise send the low sector through an
  // entire turn while the parked face is already visible. Only share
  // the view on a direct approach to the same freshly observed face.
  if(parked){
    const V2 step=parked->pivot-p;
    if(parked->id!=subject.id || !subject.shapeKnown() || subject.departing ||
       !subject.brake_hint.allFinite() || subject.brake_hint.norm()>.20 ||
       t-subject.stamp>.23 || !(step.norm()>.25 && step.norm()<1.65) ||
       step.dot(drive)<.82*step.norm()) return {};
  }
  return p+drive+.22*toward;
}

// A distant vehicle may have been last seen long enough ago to
// require another look. During a full stop, turn toward the shortest
// arc that contains its last bearing and the stopped neighbour. This
// does not certify either direction, move the base or remove a track.
std::optional<V2> CrossingQueue::sharedView(const std::vector<Track>& tracks,
                                            const V2& p,const Track& subject,double t){
  if(subject.id<=0 || subject.unseen || subject.hits<8 || !subject.parked() ||
     subject.departing || !subject.v.isZero() || !subject.brake_hint.isZero() ||
     !(subject.radius>=.32 && subject.radius<=.60) ||
     !(t>=subject.stamp && t-subject.stamp<=.18) || !p.allFinite() ||
     !subject.p.allFinite()) return {};
  const V2 face=subject.p-p;
  if(face.norm()<.80 || face.norm()>2.05) return {};
  constexpr double span=2.85;
  bool inside=false;
  double low=0.,high=0.,edge=0.;
  for(const auto& o:tracks){
    if(&o==&subject) continue;
    const V2 r=o.p-p;
    if(!r.allFinite() || !o.v.allFinite() || !o.inbound.allFinite() ||
       !o.brake_hint.allFinite() || !(o.radius>0. && o.radius<=.85) ||
       !(t>=o.stamp) || r.norm()<2.65) return {};
    if(r.norm()>=attentionReach(o,t)) continue;
    if(!o.unseen || t-o.stamp<.50) return {};
    const double angle=std::atan2(normal(face).dot(r),face.dot(r));
    low=std::min(low,angle);high=std::max(high,angle);
    inside|=std::abs(angle)<=span;
    edge=std::max(edge,std::abs(angle)-std::asin(o.radius/r.norm()));
  }
  if(!inside) return {};
  // Another reservation can enter the attention range in the middle
  // of a turn. Avoid reversing the sweep when the same sector still
  // covers one distant bearing and intersects every footprint on that
  // side. The closest edge is a gaze target only, never a sighting.
  if(high-low>span && ((low<0. && high>0.) || edge>span)) return {};
  return p+Eigen::Rotation2Dd(.50*std::clamp(low+high,-span,span))*face;
}

// A returning car can be acquired under a new id while a clipped
// return is still being held in the same sector. Keep both bearings
// and the goal inside the low sector during a stop. This cannot merge
// tracks, grant clearance or update the timestamp of any observation.
static std::optional<V2> groupBearing(const std::vector<Track>& tracks,const V2& p,
                                      const V2& route,double t,bool braking){
  const double length=route.norm();
  if(!(length>.24 && length<(braking?4.:1.48)) || !std::isfinite(t)) return {};
  bool seen=false;
  int count=0;
  double low=0.,high=0.;
  for(const auto& o:tracks){
    const V2 r=o.p-p;
    if(!r.allFinite() || !o.v.allFinite() || !o.inbound.allFinite() ||
       !o.brake_hint.allFinite() || !(o.radius>0. && o.radius<=.85) ||
       !std::isfinite(o.stamp) || t<o.stamp || r.norm()<kRadius+o.radius+.13) return {};
    // Include close, freshly seen neighbours even when they cannot
    // reach the chassis before the next stop.
    const double range=r.norm();
    if(range>(braking?2.95:2.65) && range>=attentionReach(o,t)) continue;
    if(o.id>0 && o.hits>=6 && !o.unseen && t-o.stamp<=.22 && o.radius>=.30){
      if(!braking) seen|=range<2.25 && (r-route).norm()<1.60;
      else if(o.split_axis<0 && o.radius>=.34 && t-o.stamp<=.18 &&
              range>=1.85 && range<2.95 && r.dot(route)>.33*range*length) seen=true;
    }
    const double angle=std::atan2(normal(route).dot(r),route.dot(r));
    low=std::min(low,angle);high=std::max(high,angle);
    if(high-low>1.74) return {};
    ++count;
  }
  if(!seen || count<2) return {};
  return p+Eigen::Rotation2Dd(.5*(low+high))*route.normalized();
}

std::optional<V2> CrossingQueue::groupView(const std::vector<Track>& tracks,
                                           const V2& p,const V2& goal,double t){
  const V2 route=goal-p;
  if(auto view=groupBearing(tracks,p,route,t,false)) return view;
  // While stopped, an old bearing on the far side can require a
  // fresh sweep just as the car blocking the goal finishes braking.
  // Choose the short arc between the cars if it covers both. The
  // departure direction must still be exposed before driving. Do not
  // use this wide look in brakingView or in the clearance tests.
  if(tracks.size()<2 || !(route.norm()>.24 && route.norm()<1.48)) return {};
  const Track* near=nullptr;
  for(const auto& o:tracks){
    const V2 r=o.p-p;
    if(!(o.radius>0. && o.radius<=.85 && t>=o.stamp) ||
       !std::isfinite(t-o.stamp) || !r.allFinite() || !o.v.allFinite() ||
       !o.inbound.allFinite() || !o.brake_hint.allFinite()) return {};
    if(r.norm()>=3.30) continue;
    if(near || o.unseen || o.id<=0 || o.hits<8 || o.split_axis>=0 ||
       o.radius<.32 || t-o.stamp>.16 || o.v.norm()>1.35 ||
       r.norm()<kRadius+o.radius+.18 || r.norm()>2.25 || (o.p-goal).norm()>1.45 ||
       r.dot(route)<.35*r.norm()*route.norm()) return {};
    near=&o;
  }
  if(!near) return {};
  const V2 current=near->p-p,next=near->position(t+.18)-p;
  const auto angle=[&](const V2& r){return std::atan2(normal(current).dot(r),current.dot(r));};
  double lo=std::min(0.,angle(next)),hi=std::max(0.,angle(next));
  bool stale=false;
  for(const auto& o:tracks){
    if(&o==near) continue;
    const V2 r=o.p-p;
    if(r.norm()>=attentionReach(o,t)) continue;
    if(o.id<=0 || o.hits<6 || t-o.stamp<1.0 ||
       (!o.unseen && (!o.parked() || o.departing || !o.v.isZero() ||
                       !o.brake_hint.isZero()))) return {};
    stale=true;
    lo=std::min(lo,angle(r));hi=std::max(hi,angle(r));
  }
  if(!stale || hi-lo>2.85) return {};
  return p+Eigen::Rotation2Dd(.5*(lo+hi))*current.normalized();
}

// A brake shortens the normal speed-dependent attention range. When
// one car is still visible near another reservation keep both bearings
// and the proposed departure visible instead of resuming a full turn.
std::optional<V2> CrossingQueue::brakingView(const std::vector<Track>& tracks,
                                             const V2& p,const V2& command,double t){
  return groupBearing(tracks,p,command,t,true);
}

// The detour can put a return lane outside the ordinary closest-pass
// test. A full turn at this point can lose the next reversal, forcing
// another stop. Share the low sector between the actual new bearing
// and the drive direction while both are well inside it. The lane
// selects where to look only if the car is in the current exposure.
std::optional<V2> CrossingQueue::detourView(const ReversingLane& lane,const Track& car,
                                            const V2& p,const V2& command,double t){
  if(car.id<=0 || car.hits<6 || car.unseen || car.split_axis>=0 ||
     !(car.radius>=.32 && car.radius<=.61 && t>=car.stamp && t-car.stamp<=.18 &&
       t>=lane.stamp && t-lane.stamp<=Track::return_time) ||
     !car.v.allFinite() || !command.allFinite() || command.norm()<.25) return {};
  const V2 span=lane.b-lane.a,delta=car.p-lane.a;
  if(!(span.norm()>=.82 && span.norm()<=2.35) ||
     !((delta-std::clamp(delta.dot(span)/span.squaredNorm(),0.,1.)*span).norm()<.28)) return {};
  const V2 face=car.position(t)-p,direction=command.normalized();
  const double range=face.norm();
  if(!(range>=1.95 && range<5.1 && face.dot(direction)>.43*range)) return {};
  return p+direction+face/range;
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

// A second car near the chassis can veto a crossing but cannot erase
// measurements of a shuttle near the destination. Keep the two tests
// independent. Ambiguity near the destination still yields no sample.
// Only route cost uses this history. It cannot select a car to pass.
void ReversalHistory::observeNearGoal(const std::vector<Track>& tracks,const V2& goal,double t){
  if(!goal.allFinite()) return;
  const Track* subject=nullptr;
  for(const auto& o:tracks){
    if(!o.p.allFinite()) return;
    if((goal-o.p).squaredNorm()>=2.80*2.80) continue;
    if(subject) return;
    subject=&o;
  }
  if(subject) observe(*subject,t);
}

void ReversalHistory::observe(const Track& car,double t){
  if(car.id<=0 || car.hits<5 || car.unseen || car.split_axis>=0 ||
     car.moving_stamp!=car.stamp || !(car.stamp>=0. && t>=car.stamp && t-car.stamp<=.18) ||
     !(car.radius>=.30 && car.radius<=.61) || !car.p.allFinite() ||
     !(car.v.squaredNorm()>=.38*.38 && car.v.squaredNorm()<=1.65*1.65)) return;
  if(car.id!=id_){samples_.clear();id_=car.id;}
  if(!samples_.empty() && car.stamp-samples_.back().t<.060) return;
  while(!samples_.empty() && (samples_.size()>=48 || car.stamp-samples_.front().t>=4.8))
    samples_.pop_front();
  samples_.push_back({car.p,car.v,car.stamp});
  if(samples_.size()<9 || car.stamp-samples_.front().t<1.45) return;
  // Endpoints must be actual observations of one body, even when a
  // narrow view omitted the turn itself. A jump in position cannot
  // supply the three measured velocities required in each direction.
  size_t a=0,b=0;
  double span=0.;
  for(size_t i=0;i<samples_.size();++i) for(size_t j=0;j<i;++j){
    const double d=(samples_[i].p-samples_[j].p).squaredNorm();
    if(d>span){a=j;b=i;span=d;}
  }
  if(!(span>=.84*.84 && span<=2.35*2.35)) return;
  const V2 first=samples_[a].p,last=samples_[b].p,axis=(last-first)/std::sqrt(span);
  double furthest=0.,back=0.;
  int forward=0,reverse=0;
  for(const auto& m:samples_){
    const V2 r=m.p-first;
    if(std::abs(r.dot(normal(axis)))>.22) return;
    const double d=r.dot(axis),speed=m.v.dot(axis);
    furthest=std::max(furthest,d);
    back=std::max(back,furthest-d);
    forward+=speed>.35;
    reverse+=speed<-.35;
  }
  if(back>=.42 && forward>=3 && reverse>=3) lane_=ReversingLane{first,last,car.stamp};
}

// After a confirmed reversal, clipping can give the next pass a
// different ID. The old vehicle and its reservations still expire.
// If an independent, recent track covers the same stretch, price just
// the part observed on that track. Do not join the two trajectories.
std::optional<ReversingLane> ReversalHistory::repeatedSection(double t) const{
  if(!lane_ || lane(t) || samples_.size()<8 || !(t-lane_->stamp<4.80)) return {};
  const auto& a=samples_.front();
  const auto& b=samples_.back();
  const double dt=b.t-a.t;
  if(!(a.t>lane_->stamp && b.t<=t && t-b.t<.44 && dt>=.66 && dt<=2.40)) return {};
  const V2 span=b.p-a.p;
  const double length=span.norm();
  if(!(length>=.84 && length<=2.35 && length/dt>.43 && length/dt<1.55)) return {};
  const V2 axis=span/length,old=lane_->b-lane_->a;
  const V2 line=old.normalized();
  if(std::abs(axis.dot(line))<.985) return {};
  const Mark* prev=nullptr;
  for(const auto& m:samples_){
    const V2 offset=m.p-lane_->a;
    if(std::abs(offset.dot(normal(line)))>.22 || offset.dot(line)<-.18 ||
       offset.dot(line)>old.norm()+.18 || m.v.dot(axis)<.35 ||
       std::abs(m.v.dot(normal(axis)))>.24 ||
       (prev && (m.t-prev->t>.45 || (m.p-prev->p).dot(axis)<.005))) return {};
    prev=&m;
  }
  return ReversingLane{a.p,b.p,b.t};
}

bool CrossingQueue::opening(const V2& p,const V2& v,const V2& end,const V2& lane,
                    const Track& o,double t,double cap,double delay){
  const double age=t-o.stamp,travel=(end-p).norm(),speed=o.v.dot(lane);
  if(age<0. || age>.16 || speed<.48 || speed>1.45 || travel<1.60 || travel>3.1 ||
     cap<2.4 || o.inbound.dot(lane)<.44 || std::abs(o.v.dot(normal(lane)))>.16 ||
     t-o.moving_stamp>.18 || !o.returnSweep(t).isZero()) return false;
  const V2 unit=(end-p)/travel;
  // A fast move along the shoulder can pass the distance rollout
  // while its transverse velocity would already veto clearing(). A
  // partial route on the next scan can then end *inside* the return
  // lane. Finish braking on the shoulder before accepting that chord.
  if(!v.allFinite() || std::abs(v.dot(normal(unit)))>.45) return false;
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

// The grid under the centre may still be level when one of the four
// wheels has already reached a ramp. Prefer stopping places that keep
// the wheel centres on one level through a full turn. The sample ring
// includes 16 mm for position error. This is a ranking preference only.
bool CrossingQueue::levelWheels(const World& w,const V2& stop){
  static const auto ring=[]{
    std::array<V2,40> points;
    const double reach=std::hypot(.218,.218)+.016;
    for(size_t i=0;i<points.size();++i){
      const double a=2.*kPi*i/points.size();
      points[i]=reach*V2(std::cos(a),std::sin(a));
    }
    return points;
  }();
  const int centre=w.cell(stop);
  if(w.excluded(centre)) return false;
  const double height=w.terrain[centre].z;
  for(const auto& offset:ring){
    const int i=w.cell(stop+offset);
    if(w.excluded(i) || !(std::abs(w.terrain[i].z-height)<.023)) return false;
  }
  return true;
}

std::optional<CrossingQueue::Step> CrossingQueue::choose(const V2& p,const V2& v,const V2& goal,const Track& o,
                          double t,double cap,double delay,const std::function<bool(const V2&)>& clear,
                          const World* support){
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
     (b_-a_).norm()>2.30) return {};
  // A few centimetres of braking drift at the shoulder can put the
  // outside wheel on the bank. That pitches the low scan away just
  // as the car turns. Prefer support through the existing approach
  // reserve, then the exact stop. Keep the narrow landing fallback.
  enum class Footing { reserve, centre, any };
  const auto supported=[&](Footing mode,const V2& stop,const V2& pad){
    if(mode==Footing::any) return true;
    return support && levelWheels(*support,stop) &&
        (mode!=Footing::reserve || levelWheels(*support,pad));
  };
  // The first turn can be a long pause. Once a broad, stable stop
  // is visible, prepare on our own side of the entire return lane.
  // A stop never authorizes departure across it.
  const bool paused=!turns_ && o.observedStop(t) && !o.returnSweep(t).isZero();
  if(!paused && t-o.moving_stamp>(have_shoulder_?1.44:.78)) return {};
  // During a first, sustained approach toward the end of a crossing,
  // move *along our own shoulder*, never into the lane. Stage against
  // the destination's projection. The extremum moves on every exposure
  // until the car first turns, and is a poor stopping reference here.
  if(!turns_){
    if(o.stamp!=last_ || t-last_>.17 || last_-begin_<1.02 ||
       (b_-a_).norm()<.75 || o.radius<.35 || o.radius>.55 ||
       (!paused && !have_shoulder_ && (o.v.norm()<.39 || o.v.norm()>1.25))) return {};
    const V2 line=(b_-a_).normalized();
    const V2 toward=std::copysign(1.,(goal-o.p).dot(normal(line)))*normal(line);
    const double after=(goal-o.p).dot(toward),before=(o.p-p).dot(toward);
    const double along=(o.p-goal).dot(line),side=(p-goal).dot(line);
    if(after<.70 || after>1.14 || before<1.12 || before>2.05 ||
       side<-2.52 || side>(have_shoulder_?-.12:-1.22) ||
       along<-.53 || along>.25 || std::abs(o.v.dot(toward))>.14 ||
       o.inbound.dot(line)<.46 || (!paused && t-o.moving_stamp>.83)) return {};
    const double reserve=kRadius+o.radius+.19;
    if(paused && (std::abs(o.inbound.dot(toward))>.11 || before<reserve ||
                  before-.23*v.dot(toward)<reserve)) return {};
    for(const auto mode:{Footing::reserve,Footing::centre,Footing::any}){
      const bool prefer=mode!=Footing::any;
      if(prefer && !support) continue;
      // At a confirmed pause, one cell less stand-off often allows a
      // shorter diagonal past the end of the lane on a narrow landing.
      // Require the whole wheel ring and 10 cm beyond the pause reserve.
      // Approaching traffic keeps the widest stand-off first.
      std::array<double,3> stands{1.22,1.17,1.12};
      if(prefer && paused && stands[1]>=reserve+.10) std::swap(stands[0],stands[1]);
      for(double stand:stands){
        if(paused && stand<reserve) continue;
        if(!prefer && stand>1.12) continue;
        for(double offset:{.27,.32,.38,.44,.50,.56,.62,.68}){
          const V2 stop=goal-(after+stand)*toward-offset*line;
          const V2 pad=stop+.078*line-.038*toward;
          if((stop-p).norm()>2.48 || (prefer && offset>.56) ||
             !supported(mode,stop,pad) || !clear(stop) || !clear(pad)) continue;
          if((p-stop).norm()>.60) return Step{stop,shoulderLook(p,stop,o,t),false};
          if((p-stop).norm()<.09 && v.norm()<.23 && clear(p)) return Step{p,o.p,false};
          return Step{stop,o.p,false};
        }
      }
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
    // turns. The centreline may fit while an outside wheel climbs the
    // bank, tilting the scanner just as the other car starts its return.
    // Compare wheel support only among independently clear openings.
    // Prefer the most lateral exit on equal footing. No shorter chord
    // inherits the dynamic clearance of a longer one.
    std::optional<Step> best;
    int least=std::numeric_limits<int>::max();
    for(double room:{1.02,.96,.90,.84,.78,.72,.66}){
      const V2 exit=base-room*axis-std::max(1.18,after+.22)*outward;
      if(!clear(exit) || !opening(p,v,exit,axis,o,t,cap,delay)) continue;
      int rough=0;
      if(support){
        const V2 delta=exit-p;
        const int steps=int(std::ceil(delta.norm()/.04));
        for(int i=1;i<=steps && rough<least;++i)
          if(!levelWheels(*support,p+(double(i)/steps)*delta)) ++rough;
      }
      if(rough>=least) continue;
      least=rough;
      best=Step{exit,p+1.2*((exit-p).normalized()+(o.p-p).normalized()),true};
      if(!rough) break;
    }
    if(best) return best;
  }
  // Remain on the original side. Both the present stop and the new
  // stop must clear the entire observed lane, not just the current car.
  if(before<width+.12 || shift>1.46) return {};
  // Stage once near the usable end. Moving a second time along the
  // shoulder just as the gap opens would demand a departure view at
  // right angles to the crossing, often losing the moving face. Keep
  // that view until the whole chord becomes feasible from this stop.
  // The near corner at the end of a turn moves across the scan.
  // Reserve another two grid cells for its lateral excursion while
  // approaching. A brief change in the measured centre would otherwise
  // put the waiting pose inside the start mask, just as a gap opens.
  // Keep the shorter fallback for a narrow landing. Do not nudge a
  // stationary robot out of a previously verified shoulder.
  const V2 look=base+std::clamp(.30*shift,.085,.24)*axis;
  // A late launch from rest can lose its exit as the other vehicle
  // brakes at the far end. Start taking up the available shoulder in
  // the direction of travel while two independent measurements agree
  // it is receding. This is a short stop on our side of the ENTIRE
  // lane. The next exposure must still pass opening() to cross.
  // Track::correct also reports two regular receding steps as a brake
  // hint. Compare that vector with the measured velocity. A transverse
  // or opposing hint must still veto the adjustment. The braking and
  // crossing checks receive the original, unmodified track.
  const bool consistent=o.brake_hint.isZero() ||
      (o.brake_hint.dot(axis)>.45 && std::abs(o.brake_hint.dot(outward))<.08 &&
       (o.brake_hint-o.v).squaredNorm()<.22*.22);
  if(support && have_shoulder_ && (p-shoulder_).norm()<.15 && v.norm()<.44 &&
     side<.75 && shift-side>.32 && shift-side<.60 && away>.57 && away<1.15 &&
     o.inbound.dot(axis)>.54 && o.step_dt>=.055 && o.step_dt<=.15 &&
     o.last_step.dot(axis)>.045 && std::abs(o.last_step.dot(outward))<.033 &&
     o.split_axis<0 && !o.parked() && consistent && o.returnSweep(t).isZero() &&
     o.strip.observations>=90 && (o.strip.high-o.strip.low).minCoeff()>.34 &&
     t-o.stamp<=.12 && t-o.moving_stamp<=.16 &&
     std::abs((o.p-base).dot(outward))<.06 && std::abs(o.v.dot(outward))<.12 &&
     before>width+.27 && before+.20*v.dot(outward)>width+.20){
    const V2 dir=(base-.96*axis-std::max(1.18,after+.22)*outward-p).normalized();
    const double advance=std::min(.16,(before-width-.21)/-dir.dot(outward));
    const V2 stop=p+advance*dir;
    const V2 brake=stop+.07*dir;
    if(advance>.068 && (brake-o.p).dot(outward)>width+.12 &&
       (brake-base).dot(outward)>width+.12 && levelWheels(*support,p) &&
       levelWheels(*support,.5*(p+stop)) && levelWheels(*support,stop) &&
       levelWheels(*support,brake) && clear(stop) && clear(brake))
      return Step{stop,p+dir+(o.p-p).normalized(),false,true};
  }
  if(have_shoulder_ && (p-shoulder_).norm()<.13 && v.norm()<.22 &&
     before>=width+.14 && side<.79 && clear(p))
    return Step{p,look,false};
  // A longer diagonal can cost a complete return cycle. When the
  // wheels have level support and at least 29 cm of reserve, rank by
  // the distance to the end of the lane. At equal distance, prefer
  // the larger stand-off. The narrow fallback is still last.
  const double wide=std::max(width+.34,1.22),near=std::max(width+.21,1.10);
  const auto stage=[&](double along,double stand,Footing mode)->std::optional<Step>{
    const V2 stop=base+along*axis+stand*outward;
    const V2 pad=stop-.084*axis+.035*outward;
    const double range=(p-stop).norm();
    if(range>2.25 || !supported(mode,stop,pad) || !clear(stop) || !clear(pad)) return {};
    if(range>.62) return Step{stop,shoulderLook(p,stop,o,t),false};
    if(range<.15 && v.norm()<.22 && clear(p) && before>=width+.14)
      return Step{p,look,false};
    return Step{stop,look,false};
  };
  if(support){
    for(const auto mode:{Footing::reserve,Footing::centre})
      for(double along:{.27,.32,.38,.44,.50,.56})
        for(double stand:{wide,wide-.05})
          if(auto step=stage(along,stand,mode)) return step;
    for(double along:{.27,.32,.38,.44,.50,.56})
      if(auto step=stage(along,near,Footing::centre)) return step;
  }
  for(double stand:{wide,near})
    for(double along:{.27,.32,.38,.44,.50,.56,.62,.68})
      if(auto step=stage(along,stand,Footing::any)) return step;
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
      // When a broad side reappears after a crop, its centre can
      // briefly jump away from the shoulder. That is not evidence
      // the lane is clear. Keep the stationary view for at most two
      // more scans if both measured velocities separate from us.
      // Never use this to override an approach or start a crossing.
      const double transverse=o.v.dot(side);
      const bool receding=t-last_<.34 && t-o.stamp<.17 && o.stamp>last_ &&
          o.split_axis<0 && o.strip.observations>=160 &&
          std::abs(o.v.dot(lane))>.36 && std::abs(transverse)<.42 &&
          transverse*r.dot(side)>.18 && o.last_step.dot(side)*r.dot(side)>.008;
      if(o.unseen || t-o.stamp>.31 || t-o.moving_stamp>1.85 ||
         std::min(pos(p),pos(brake))<kRadius+std::max(o.radius,.47)+.108 ||
         std::abs((o.p-a_).dot(side))>.15 || (std::abs(transverse)>.21 && !receding) ||
         o.brake_hint.dot(side)*r.dot(side)<-.16) return {};
      look=.70*o.p+.30*(a_+(p-a_).dot(lane)*lane);
    } else if(t-o.stamp>.32 || r.norm()<margin+.34 || o.v.norm()>.15) return {};
  }
  return look;
}

// The midpoint of a clipped face can jump towards the shoulder and
// temporarily veto chassis rotation. Starting an independent revolution
// at this instant loses the same car as it turns. While the scanner
// already faces it, allow up to two new exposures on this bearing.
// The rotation veto, emergency withdrawal and stop checks stay intact.
bool CrossingQueue::keepBearing(const V2& p,const V2& low,const Track& o,double t){
  if(!staged() || !turns_ || o.id!=id_ || o.id<=0 || o.unseen || o.hits<8 ||
     !(t>=o.stamp && t-o.stamp<.17 && t>=last_ && t-last_<.40) ||
     !(low.norm()>.32 && (p-shoulder_).norm()<.33)) return false;
  const V2 face=o.p-p;
  if(!(face.norm()>.64 && face.norm()<1.95 &&
       low.dot(face)>.80*low.norm()*face.norm())) return false;
  if(interrupted_<0.) interrupted_=t;
  return t>=interrupted_ && t-interrupted_<.24;
}

// The far corner of an enlarged disk may cover our shoulder on one
// scan even as the measured vehicle travels away from it. Verify the
// entire disk at rest, without yawing or starting a blind withdrawal.
// The same short deadline as keepBearing applies. The measured size
// remains in every route, spin, emergency and stopping test.
bool CrossingQueue::recheckShoulder(const V2& p,const V2& v,const V2& low,
                                    const Track& o,double t){
  const int k=o.profile.axis;
  if(!staged() || !turns_ || k<0 || k>1 || std::abs(o.profile.sign)!=1 ||
     !std::isfinite(o.profile.plane) || !p.allFinite() || !v.allFinite() ||
     !o.p.allFinite() || !o.v.allFinite() || !o.brake_hint.allFinite() ||
     o.split_axis>=0 || o.departing || o.parked() || o.strip.observations<600 ||
     !(o.radius>.54 && o.radius<.72) || (p-shoulder_).norm()>.16 ||
     v.norm()>.075 || t<o.stamp || t-o.stamp>.16 ||
     t<o.moving_stamp || t-o.moving_stamp>.26 || (b_-a_).norm()<.82) return false;
  const V2 lane=(b_-a_).normalized(),toward=o.profile.sign*V2::Unit(k);
  const V2 r=o.position(t)-p;
  if(std::abs(lane[k])>.14 || (p-a_).dot(toward)<1. ||
     (p-o.p).dot(toward)<1. || std::abs(o.v[k])>.11 ||
     std::abs(o.v.dot(lane))<.42 || o.v.dot(r)<.055 ||
     o.brake_hint.dot(toward)>.10 || !o.returnSweep(t).isZero()) return false;
  const double margin=kRadius+o.radius+.045;
  if(r.norm()<margin || (r-.20*v).norm()<margin || o.v.dot(r-.20*v)<=0.) return false;
  return keepBearing(p,low,o,t);
}

std::optional<V2> CrossingQueue::exitView(const V2& p,const V2& velocity,
    const V2& command,const Track& o,double t) const {
  if(!crossingAt(t) || o.id!=id_ || id_<=0 || o.unseen || o.hits<6 ||
     !(t>=o.stamp && t-o.stamp<.36) || !p.allFinite() || !velocity.allFinite() ||
     !command.allFinite() || !o.p.allFinite() || !o.v.allFinite() ||
     !(o.radius>=.29 && o.radius<=.64) || o.v.norm()>1.60) return {};
  // During re-planning the next command can point along the lane
  // even though the chassis is still crossing. Keep the measured
  // car in the low sector as long as both bearings can be covered.
  const double remaining=(p-end_).dot(out_);
  if(remaining<.16 || remaining>3.1 || std::abs((p-end_).dot(normal(out_)))>.48 ||
     -velocity.dot(out_)<.28 || command.dot(out_)>.24) return {};
  const V2 travel=.63*velocity+.37*command;
  const V2 car=o.position(std::min(t+.08,o.stamp+.24))-p;
  if(travel.norm()<.23 || car.norm()<.55 || car.norm()>2.65) return {};
  const V2 unit=travel.normalized();
  const double delta=std::atan2(normal(unit).dot(car),unit.dot(car));
  if(std::abs(delta)>2.30) return {};
  const double angle=std::clamp(.56*delta,-1.04,1.04);
  return p+Eigen::Rotation2Dd(angle)*unit;
}

// If a new plan brakes before the centre of a measured lane, the
// returning car and the way back to the original shoulder can both
// disappear behind a sweep along the lane. Look between them while
// there is still room to turn. Only the regular yield planner may
// request a withdrawal, using actual fresh rays and the live brakes.
std::optional<V2> CrossingQueue::retreatView(const V2& p,const V2& velocity,
    const V2& command,const Track& o,double t) const {
  if(!observingExit(t) ||
     id_<=0 || o.id!=id_ || !turns_ || o.unseen || o.split_axis>=0 || o.hits<8 ||
     !(t>=o.stamp && t-o.stamp<=.19 && t>=last_ && t-last_<.34) ||
     !(o.radius>=.32 && o.radius<=.61) || !o.p.allFinite() || !o.v.allFinite() ||
     !p.allFinite() || !velocity.allFinite() || !command.allFinite()) return {};
  const V2 lane=b_-a_;
  if(!(lane.norm()>=.82 && lane.norm()<=2.30)) return {};
  const V2 along=lane.normalized();
  const V2 side=std::copysign(1.,out_.dot(normal(along)))*normal(along);
  const double before=(p-a_).dot(side);
  const V2 face=o.p-p;
  if(out_.dot(side)<.65 || before<.28 || before>kRadius+o.radius+.14 ||
     before+.20*velocity.dot(side)<.24 || command.dot(side)<-.38 ||
     (p-end_).dot(out_)<1. || std::abs((o.p-a_).dot(side))>.16 ||
     std::abs(o.v.dot(side))>.22 || face.norm()>2.1 ||
     std::abs(face.dot(along))<.60 || o.v.dot(face)>.38*face.norm()) return {};
  const V2 dir=face.normalized();
  if(dir.dot(side)<-.78) return {};
  return p+(dir+side).normalized();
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
  // Once both issued and measured motion agree with the launched
  // chord, evaluate the exit on the next exposure. A newly fitted
  // route may otherwise turn across the lane during drive lag. This
  // cannot request a launch, a direction change or a restart.
  const bool advancing=t-passing_<=.38 && forward>.39 && -previous.dot(out_)>=1.18 &&
      std::abs(normal(out_).dot(v))<.18 && std::abs(normal(out_).dot(previous))<.23 &&
      -rel.dot(out_)>.998*left && age<=.12 && t-o.moving_stamp<.20;
  if((forward<.80 && !advancing) || -previous.dot(out_)<1.18 || left<.47 || left>3.1 ||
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
  // A full scan can confirm motion away from the part of the lane
  // being crossed. Use both the raw increment and the filtered speed.
  // Start the reverse rollout with the lower speed, less 20 cm/s.
  // Allow 5 m/s² reversal here (the launch test uses 3 m/s²).
  // This acceleration is a planning hypothesis, not a bound on an
  // opponent. A stop, corner-only return, brake hint or lost sight
  // uses the full instantaneous return speed again.
  const V2 away=std::copysign(1.,(o.p-p).dot(lane))*lane;
  const V2 size=o.strip.high-o.strip.low;
  const bool receding=age<=.12 && t-o.moving_stamp<=.20 && !o.parked() &&
      o.step_dt>=.055 && o.step_dt<=.15 && o.strip.observations>=70 &&
      size.minCoeff()>.34 && size.maxCoeff()<=.82 &&
      o.v.dot(away)>.34 && o.inbound.dot(away)>.43 && o.last_step.dot(away)>.028 &&
      std::abs(o.last_step.dot(side))<.043 && o.brake_hint.dot(away)>=-.04 &&
      o.returnSweep(t).isZero() && (o.p-p).dot(away)>.61;
  const double lower=receding?std::clamp(std::min({o.v.dot(away),o.inbound.dot(away),
                                           o.last_step.dot(away)/o.step_dt})-.20,0.,.85):0.;
  const double peak=std::max(bound,o.v.norm());
  V2 pos=p,velocity=v,desired=previous;
  for(int k=0;k<=46;++k){
    const double h=.02*k;
    const V2 r=pos-o.p;
    const double horizon=age+h;
    double reach=horizon*peak;
    if(receding && r.dot(away)<0.){
      const double u=std::min(horizon,(lower+peak)/5.);
      reach=std::max(0.,-lower*u+2.5*u*u+(horizon-u)*peak);
    }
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
