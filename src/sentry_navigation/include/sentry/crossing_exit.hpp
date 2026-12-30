#pragma once
#include "sentry/planner.hpp"

namespace sentry {
// Once the braking footprint is inside a crossing, a new shortest
// path that turns back along the lane can leave us stopped in it.
// Check whether continuing the existing transverse motion can clear
// the lane on level ground. Never start a new crossing from rest.
struct CrossingExit {
  // Integral of a first-order response to a unit velocity step.
  static double travel(double time){
    constexpr double tau=10.2/80.;
    return time>0.?time+tau*std::expm1(-time/tau):0.;
  }

  static std::optional<V2> choose(const World& world,const Planner& planner,
          const V2& p,const V2& velocity,const V2& previous,const V2& goal,
          const Track& car,double t,double delay,double limit,
          const std::function<bool(const V2&)>& allowed){
    const double age=t-car.stamp,speed=velocity.norm(),closing=car.v.norm();
    if(car.id<=0 || car.unseen || car.hits<6 || car.parked() || car.radius<.31 ||
       car.radius>.62 || age<0. || age>.175 || delay<0. || delay>.070 ||
       !std::isfinite(age+delay+limit+speed+closing+car.radius) ||
       !car.p.allFinite() || !previous.allFinite() || !p.allFinite() ||
       !goal.allFinite() || !allowed || speed<1.85 || speed>3.08 ||
       closing<.28 || closing>1.52 || previous.dot(velocity)<.82*speed*previous.norm())
      return {};
    const V2 lane=car.v/closing;
    const V2 across=std::copysign(1.,velocity.dot(normal(lane)))*normal(lane);
    const double forward=velocity.dot(across);
    const V2 relative=p-car.position(t);
    const double along=relative.dot(lane),left=-relative.dot(across);
    const double width=kRadius+std::max(.45,car.radius);
    const double brake=left-(.13+delay)*forward;
    if(forward<.80*speed || (goal-p).dot(across)<1.32 ||
       along<.65 || along>width+1.15*closing+.50 ||
       left>width+.05 || left < -width || brake>.49 ||
       (relative+(.14+delay)*velocity).norm()>2.05) return {};
    const double ceiling=std::min({limit,speed+.12,previous.norm()});
    if(ceiling<1.80) return {};
    // A changing view can understate the speed of a vehicle just
    // pulling out. Test an expanding disk around its last *measurement*
    // in addition to the normal rollout of its filtered velocity.
    const double bound=std::max(1.16,closing+.24);
    std::optional<V2> choice;
    double best=-1.e6;
    for(double lateral:{.12,.24,.36,.48,.0}){
      const V2 candidate=ceiling*(across*std::sqrt(1.-lateral*lateral)+lateral*lane);
      if(candidate.dot(velocity)<.83*ceiling*speed ||
         .24*candidate.dot(across)-brake<.12 || !allowed(candidate)) continue;
      const double hold=std::clamp((left+width+.22)/candidate.dot(across),.24,.62);
      V2 before=p;
      double gap=10.;
      for(int i=1;i<=22;++i){
        const double h=(hold+.26)*(i/22.);
        const double moving=travel(h-delay);
        const V2 q=p+(h-moving)*velocity+(moving-travel(h-delay-hold))*candidate;
        const double margin=(q-car.p).norm()-width-(age+h)*bound;
        const int cell=world.cell(q);
        if(margin<.095 || world.excluded(cell) || world.terrain[cell].slope>.070 ||
           world.clear(q)<kRadius+.050 || planner.speed(cell)+.001<ceiling ||
           !planner.spinSegment(before,q)){
          gap=-1.;break;
        }
        gap=std::min(gap,margin);
        before=q;
      }
      if(gap<.095 || (before-car.position(t)).dot(across)<width+.10) continue;
      const double score=std::min(.32,gap)+.26*candidate.dot(velocity)/(ceiling*speed);
      if(score>best){best=score;choice=candidate;}
    }
    return choice;
  }
};
}  // namespace sentry
