#include "sentry/planner.hpp"
#include "sentry/crossing_queue.hpp"
#include <opencv2/imgproc.hpp>
#include <queue>

namespace sentry {
namespace {
constexpr float inf=std::numeric_limits<float>::infinity();

// The filtered velocity of a car just pulling out can lag its two most
// recent centre observations. Use the lower trigger only for a nearby,
// well tracked closing body with a fresh, consistent displacement.
bool emerging(const Track& o,const V2& p,double t){
  if(o.hits<8 || o.surface() || o.unseen || o.parked() || o.radius<.30 ||
     t<o.stamp || o.v.squaredNorm()<.18*.18) return false;
  const V2 r=p-o.position(t);
  // The filtered centre velocity sometimes drops after the first
  // stride. A separately confirmed motion of the original face has no
  // centroid steps. Do not interrupt an exit during that short window.
  if(o.closing_face && o.id==0)
    return t-o.stamp<=Track::closing_horizon && r.squaredNorm()<1.5*1.5 && r.dot(o.v)>0.;
  if(t-o.stamp>.18 || o.step_dt<.045 || o.step_dt>.16 || o.last_step.norm()>.16) return false;
  return r.squaredNorm()<1.45*1.45 && r.dot(o.v)>.13 &&
         o.last_step.dot(o.v)>.020*o.v.norm();
}

// A withdrawal can outrun a crossing vehicle for a moment while moving
// into its path. If its next observation is occluded, stopping there
// would leave the chassis in the crossing. Preserve the side already
// occupied and include inward coast during the drive response.
bool entersLane(const Track& o,const V2& p,const V2& step,const V2& velocity,double t){
  if(o.hits<3 || (o.v.squaredNorm()<.065 && !emerging(o,p,t)) || o.surface() || o.unseen ||
     t-o.stamp>o.lifetime()) return false;
  const V2 axis=o.v.normalized(),r=p-o.position(t);
  const double along=r.dot(axis);
  const double width=kRadius+o.radius+.09;
  if(along<0. || along>width+1.65*o.v.norm()) return false;
  V2 across=normal(axis);
  const double side=r.dot(across);
  if(std::abs(side)<.12 || std::abs(side)>width+.24) return false;
  if(side<0.) across=-across;
  const double coast=.14*std::max(0.,-velocity.dot(across));
  const double recover=std::clamp((coast+std::min(width,std::abs(side))-
                                   std::abs(side))/.48,0.,.48);
  return step.dot(across)<recover-1.e-6;
}

// Fixed point keeps the storage per portal small. Round down on every
// step (at most 15.3 us per cell). Saturation preserves a lower bound.
constexpr double walk_units=65536.;
using WalkCost=std::int32_t;

// An upright detour may be much longer than the straight line to the
// goal. Contract each walkable component into a set of possible exits.
// Without walking tables use octile distance at the maximum speed.
// The only edges between components are the existing directed passages.
struct Exit {
  int x,y;
  double remaining;
  int portal;
  double from(int col,int row,double scale) const {
    const int a=std::abs(col-x),b=std::abs(row-y);
    return remaining+scale*(std::max(a,b)+.41421356*std::min(a,b));
  }
};

class Bounds {
 public:
  Bounds(const World& w,const PlannerConfig& cfg,const std::vector<Passage>& links,
         const std::vector<int>& region,int count,const std::vector<int>& entrances,
         int goal,int avoid,const std::vector<int>& rank,
         const std::vector<std::vector<WalkCost>>& walks)
      :width(w.w),scale(w.res/(cfg.shortest?1.:std::max({cfg.speed,cfg.slope_speed,cfg.approach_speed}))),
       labels(region),options(count),rank(rank),walks(walks){
    if(!walks.empty()){
      for(int j=0;j<int(entrances.size());++j)
        if(region[entrances[j]]==region[goal])
          goals.push_back({walks[j].data(),walks[j][rank[goal]]});
    }
    // Reverse Dijkstra on the small relaxed graph. A settled exit that
    // costs more than walking to a previous exit cannot improve any bound
    // in its region. Dynamic reservations can only increase actual cost.
    std::vector<double> distance(links.size(),inf);
    std::vector<bool> closed(links.size());
    int cell=goal,portal=-1;
    double cost=0.;
    for(;;){
      const int r=region[cell];
      const Exit exit{cell%width,cell/width,cost,portal};
      if(cost<estimate(cell)){
        options[r].push_back(exit);
        for(size_t j=0;j<links.size();++j){
          const auto& link=links[j];
          if(closed[j] || (!link.upright() && link.gate==avoid)) continue;
          const int landing=w.cell(link.exit);
          if(landing<0 || region[landing]!=r) continue;
          const double edge=cfg.shortest?(link.exit-link.entry).norm():
                                          link.cost(cfg.handshake_cost);
          distance[j]=std::min(distance[j],edge+bound(exit,landing));
        }
      }
      auto next=std::min_element(distance.begin(),distance.end());
      if(next==distance.end() || !std::isfinite(*next)) break;
      const size_t j=next-distance.begin();
      closed[j]=true;
      portal=int(j);cell=entrances[j];cost=*next;*next=inf;
    }
  }
  double estimate(int cell) const {
    double best=inf;
    for(const auto& exit:options[labels[cell]]) best=std::min(best,bound(exit,cell));
    return best;
  }
 private:
  int width;
  double scale;
  const std::vector<int>& labels;
  std::vector<std::vector<Exit>> options;
  const std::vector<int>& rank;
  const std::vector<std::vector<WalkCost>>& walks;
  std::vector<std::pair<const WalkCost*,WalkCost>> goals;
  double bound(const Exit& exit,int cell) const {
    if(walks.empty()) return exit.from(cell%width,cell/width,scale);
    const int local=rank[cell];
    // Exact lower bounds on the quantised walking graph. Each edge
    // is rounded down. For a terminal use the reverse triangle inequality
    // for each available landmark in its walking region.
    if(exit.portal>=0) return exit.remaining+walks[exit.portal][local]/walk_units;
    int alt=0;
    for(const auto& [walk,to]:goals)
      alt=std::max(alt,std::abs(int(walk[local])-int(to)));
    return std::max(exit.from(cell%width,cell/width,scale),alt/walk_units);
  }
};

// Clip the parameter of a segment to the open half-space f(t) < limit.
// Endpoints are retained for a conservative tangency check.
bool clip(double a,double b,double limit,double& lo,double& hi){
  if(a<limit && b<limit) return true;
  if(a>=limit && b>=limit) return false;
  const double u=(limit-a)/(b-a);
  if(a>=limit) lo=std::max(lo,u);
  else hi=std::min(hi,u);
  return lo<=hi;
}

Passage passage(const World& world,const PlannerConfig& cfg,int gate,const V2& entry,const V2& exit){
  Passage link;
  link.gate=gate;link.entry=entry;link.exit=exit;
  const auto& g=world.gates[gate];
  const double length=(exit-entry).norm();
  const V2 dir=link.dir();
  const int steps=std::ceil(length/.045);
  link.spacing=length/steps;
  link.limits.assign(steps+1,cfg.gate_speed);
  if(cfg.gate_profile){
    // The control loop requests a speed, it cannot instantaneously set
    // the speed of a tyre. Include the chassis response, a cell of map
    // uncertainty and the steering error in front of the leading axle.
    const double lead=.10+std::min(cfg.gate_speed,1.3)*.115;
    const V2 across=normal(dir);
    // A long, uniform climb loads the drive and slows the chassis. It
    // need not use a descent limit designed for gravity-driven overspeed.
    // Require a net rise, both wheel paths and a consistent shallow grade.
    const double rise=world.terrain[world.cell(exit)].z-world.terrain[world.cell(entry)].z;
    bool climb=rise>.10, steep_descent=false, steep_climb=false;
    bool descending=rise<-.10;
    // A side wall ending does not imply a change of floor. Require all
    // three tracks to be level at the same height before raising the
    // entrance limit. A single kerb under one wheel vetoes it.
    bool flat=true;
    double floor_high=-std::numeric_limits<double>::infinity(),floor_low=-floor_high;
    double toe=length, runout=0.;
    std::vector<int> graded;
    if(cfg.field_grade && rise>.10) graded.resize(steps+1);
    // A single noisy slope in a surveyed height grid should not
    // reclassify both ends of an otherwise shallow ramp. Only accept
    // an isolated, marginal spike supported by the heights over a
    // wheelbase and by all three longitudinal tracks. A ledge, bank,
    // steep neighbour or missing sample vetoes this classification.
    // Keep the raw slope for the axle-impact caps below.
    auto shallow_patch=[&](int cell,const V2& point){
      if(!cfg.field_grade || world.mode!="adapted" || world.res>.060 ||
         world.terrain[cell].slope>.26) return false;
      int spikes=0;
      for(double y:{-.215,0.,.215}){
        const V2 at=point+y*across;
        double first=0.;
        const int radius=std::max(2,int(std::round(.20/world.res)));
        for(int j=-radius;j<=radius;++j){
          const int k=world.cell(at+j*world.res*dir);
          if(k<0 || world.terrain[k].blocked) return false;
          const auto& sample=world.terrain[k];
          if(!std::isfinite(sample.z+sample.slope) || sample.slope>.26) return false;
          if(j==-radius) first=sample.z;
          if(j==0 && std::abs(sample.z-world.terrain[cell].z)>.014) return false;
          if(sample.slope>.245 && (k!=cell || ++spikes>1)) return false;
          if(j==radius){
            const double slope=(sample.z-first)/(2.*radius*world.res);
            if(slope<.115 || slope>.232) return false;
          }
        }
      }
      return spikes==1;
    };
    for(double y:{-.215,0.,.215}){
      double high=-std::numeric_limits<double>::infinity(),low=-high;
      for(int i=0;i<=steps;++i){
        const int j=world.cell(entry+i*link.spacing*dir+y*across);
        if(j<0 || world.terrain[j].blocked || !(world.terrain[j].slope<.032) ||
           !std::isfinite(world.terrain[j].z)) flat=false;
        if(j<0 || world.terrain[j].blocked ||
           (world.terrain[j].slope>.245 && !shallow_patch(j,entry+i*link.spacing*dir)) ||
           world.terrain[j].z<high-.055) climb=false;
        if(j<0 || world.terrain[j].blocked || world.terrain[j].slope>.245 ||
           world.terrain[j].z>low+.055) descending=false;
        if(j>=0 && world.terrain[j].slope>.075){
          if(!graded.empty()) ++graded[i];
          toe=std::min(toe,i*link.spacing);
          runout=std::max(runout,i*link.spacing);
          if(rise<-.10 && world.terrain[j].slope>.245) steep_descent=true;
          if(rise>.10 && world.terrain[j].slope>.245) steep_climb=true;
        }
        if(j>=0){
          high=std::max(high,double(world.terrain[j].z));
          low=std::min(low,double(world.terrain[j].z));
        }
      }
      floor_high=std::max(floor_high,high);
      floor_low=std::min(floor_low,low);
    }
    // An isolated sloped cell near the entry may be metres away
    // from the actual ramp. Fit only a sustained, multi-strip rise.
    // Use measured cell centres over one wheelbase to avoid turning
    // the rounded sample separation into an apparent pitch change.
    if(cfg.field_grade && climb && world.mode=="adapted" && world.res<=.060){
      int begin=-1,finish=-1;
      bool several=false;
      for(int i=0;i<=steps;){
        if(graded[i]<2){++i;continue;}
        const int a=i;
        while(i<=steps && graded[i]>=2) ++i;
        if((i-a)*link.spacing>.65){
          if(begin>=0) several=true;
          begin=a;finish=i-1;
        }
      }
      if(begin>=0 && !several){
        const V2 centre=entry+(.5*(begin+finish)*link.spacing)*dir;
        const auto pitch=[&](double offset){
          double x=0.,z=0.,xx=0.,xz=0.,zz=0.;
          int n=0,previous=-1;
          const V2 middle=centre+offset*across;
          const int count=int(std::ceil(.218/world.res));
          for(int j=-count;j<=count;++j){
            const int k=world.cell(middle+(j*world.res)*dir);
            if(world.excluded(k)) return 0.;
            if(k==previous) continue;
            const auto& cell=world.terrain[k];
            if(!std::isfinite(cell.z+cell.slope) || cell.slope<.095 || cell.slope>.26)
              return 0.;
            previous=k;
            const double dx=(world.center(k)-middle).dot(dir);
            x+=dx;z+=cell.z;xx+=dx*dx;xz+=dx*cell.z;zz+=cell.z*cell.z;
            ++n;
          }
          if(n<6 || xx-x*x/n<.06) return 0.;
          const double m=(xz-x*z/n)/(xx-x*x/n);
          if(zz-z*z/n-m*(xz-x*z/n)>n*.008*.008) return 0.;
          return m/std::hypot(1.,m);
        };
        const double a=pitch(-.215),b=pitch(0.),c=pitch(.215);
        const double lo=std::min({a,b,c}),hi=std::max({a,b,c});
        if(lo>.13 && hi<.232 && hi-lo<.045) link.climb_sine=(a+b+c)/3.;
      }
    }
    flat=flat && floor_high-floor_low<.016;
    // A patch of sloping ground on one tyre track can precede the actual
    // ramp by metres. Retain the cap there, and reapply it whenever two
    // tracks enter a sustained slope together after level travel.
    std::vector<double> breaks;
    for(int i=1;i+1<int(graded.size());++i)
      if(graded[i-1]<2 && graded[i]>=2 && graded[i+1]>=2 &&
         i*link.spacing>toe+world.res)
        breaks.push_back(i*link.spacing);
    // Raise only the interior cruise ceiling. Keep the service positions,
    // entry and exit shoulders and both braking passes. A nominal drawing
    // width alone is insufficient; require a measured pair of jambs.
    const bool cruise=flat && world.mode=="adapted" && length>3.5 &&
        g.width>=.73 && g.clearance>=kFolded+.009 &&
        g.face_spacing>=.77 && g.face_spacing<=.90 &&
        g.extent(-1.)>1.15 && g.extent(1.)>1.15;
    const bool long_descent=descending && runout-toe>.80 && length-runout>1.23;
    if(cfg.field_grade && long_descent && !steep_descent && world.mode=="adapted")
      link.level_runout=length-runout-std::max(.33,.218+world.res+.04);
    // At the leading tyre impact, excessive speed can briefly unload
    // the roll lock. Keep enough drive to get the second axle over the
    // lip but avoid a second impulse at full climbing speed.
    const auto toe_speed=[&](double ahead){
      if(cfg.field_grade) return ahead>=.055?.61:.76;
      return ahead>=.055?.71:.84;
    };
    for(int i=0;i<=steps;++i){
      const V2 p=exit-i*link.spacing*dir;
      const double s=g.along(p);
      if(cruise && i*link.spacing>1.24 && length-i*link.spacing>1.00)
        link.limits[i]=std::max(cfg.gate_speed,std::min(cfg.level_gate_speed,cfg.speed));
      // Both axle impacts at the foot of a shallow grade can lift the
      // folded joint. Brake before the leading wheels load the slope.
      // Restore some effort against gravity but defer full acceleration
      // until the rear wheels have also cleared the break in grade.
      const double onset=toe-(length-i*link.spacing);
      if(climb && onset>=-.30 && onset<=.32+lead)
        link.limits[i]=std::min(link.limits[i],toe_speed(onset));
      // On a steep ascent the trailing tyres can hit the toe at different
      // times. Cover both axles and one map cell, including the approach
      // braking distance. Reserve the drive delay over the time to move
      // one axle offset, not a single steering update. A lower sustained
      // command can strand the rear axle at the lip during a correction.
      if(steep_climb && cfg.drive_delay>0. && onset>=-.32-world.res && onset<=.32+lead){
        constexpr double axle=.218;
        const double approach=axle/(axle/.84+cfg.drive_delay);
        link.limits[i]=std::min(link.limits[i],approach);
      }
      for(double start:breaks){
        const double ahead=start-(length-i*link.spacing);
        if(ahead<-.32-world.res || ahead>.32+lead) continue;
        if(climb) link.limits[i]=std::min(link.limits[i],toe_speed(ahead));
        if(steep_climb)
          link.limits[i]=std::min(link.limits[i],.218/(.218/.84+cfg.drive_delay));
      }
      // After the leading axle lands the trailing axle still has to cross
      // the break in grade. This excites the folded hinge even on a flat
      // centre cell. Account for the velocity servo's lag on the descent
      // and for rear-wheel recontact at the crest of a steep climb.
      const double to_level=runout-(length-i*link.spacing);
      // Keep both axles inside the slower interval, even if the last
      // graded cell is one grid step late or the drive is still executing
      // a previous command. Never raise a pre-existing limit. A flat
      // shoulder, a climb or the reverse direction has its own profile.
      if(cfg.landing_limit>0. && steep_descent && runout>toe){
        constexpr double axle=.218;
        const double edge=axle+world.res+.045;
        if(to_level>=-edge && to_level<=edge+lead+cfg.drive_delay*cfg.gate_speed)
          link.limits[i]=std::min(link.limits[i],cfg.landing_limit);
      }
      // At the top of a long, shallow descent the axles unload rather
      // than striking the floor. Keep momentum there only if both wheel
      // paths descend monotonically and there is a full run-out. The
      // backwards braking pass must still reach the lower impact limit
      // before the leading axle lands.
      const bool upper_descent=long_descent && to_level>.32+lead && toe>.70;
      const double upper_limit=cfg.field_grade?1.04:1.22;
      if(runout>toe && to_level>=-.33){
        // At a steep toe the leading tyres reach the lower floor while
        // the centre is still on the slope. Slow before that first impact
        // including the uncertainty of the last graded cell. Retain the
        // usual descent cap through the trailing axle's landing.
        if(steep_descent && to_level>=.14 && to_level<=.42+lead)
          link.limits[i]=std::min(link.limits[i],.61);
        if(rise<-.10 && to_level<=.32+lead){
          // On a long grade the trailing wheels can unload a second
          // time when the first pair is already on level floor. On a
          // short landing the same impact coincides with final braking.
          // Bleed speed before recontact, then let the acceleration pass
          // recover it once the rear axle has cleared the graded cells.
          // Keep a long shallow descent at the landing speed until the
          // trailing axle clears the last graded cell. Recovering at
          // 26 cm can unload a tyre just as the opposite one lands.
          // In the field replay a delayed velocity command can carry a
          // shallow descent into rear tyre contact at ~0.50 m/s. Leave
          // margin for roll rate at the folded head's mechanical stop.
          const double rear=steep_descent?.60:long_descent?(cfg.field_grade?.405:.47):.55;
          const bool stopping=steep_descent && length-runout<.50 && i*link.spacing<.18;
          // Stage the deceleration ahead of the first contact. On a
          // shallow landing braking across the lip can otherwise twist
          // the chassis faster than the folded head can correct it.
          const double front=cfg.field_grade && long_descent?.55:.70;
          const double cap=stopping?.36:to_level>.06?front:to_level<-.26 && !long_descent?.68:rear;
          link.limits[i]=std::min(link.limits[i],cap);
        }
        if(rise>.10 && !climb && to_level<=.02+lead)
          link.limits[i]=std::min(link.limits[i],to_level<-.085?.60:.68);
      }
      // The front axle reaches the end of the rail before the body
      // centre. Coplanar floor patches can still deliver an impulse
      // there. Reserve the wheel offset and two cells of uncertainty,
      // then let the regular forward pass recover the shoulder speed.
      if(flat && g.extent(dir.dot(g.axis))>.85){
        const double to_edge=g.extent(dir.dot(g.axis))-s*dir.dot(g.axis);
        if(std::abs(to_edge-.218)<2.*world.res+.012)
          link.limits[i]=std::min(link.limits[i],.68);
      }
      // A wheel hitting the end of a landing can shake the folded joint
      // even along a nominally level long lane. Reserve a wheelbase at
      // the shoulder. On grades, inspect the ground under both axles.
      // On a confirmed shallow descent a long flat run-out can recover
      // speed once both axles have passed the last graded cell. Keep
      // the exit braking window and both tyre impact limits unchanged.
      const bool level_exit=descending && runout>toe && to_level<-.37 &&
          length-runout>1.23 && i*link.spacing>.34;
      for(double delta=-.32;delta<=.32+lead;delta+=.04){
        const double along=s+delta*dir.dot(g.axis);
        if(g.extent(along)>.6 && std::abs(std::abs(along)-g.extent(along))<.055){
          // Keep the far shoulder slow even on a measured level floor.
          // A seam below grid resolution can excite the folded hinge
          // there, where the drive has already reached cruise speed.
          const bool flat_entry=flat && along*dir.dot(g.axis)<0.;
          const double shoulder=climb?1.18:level_exit?1.27:flat_entry?1.15:upper_descent?upper_limit:.95;
          link.limits[i]=std::min(link.limits[i],shoulder);
        }
        // The two wheels need not hit the same break in grade at the
        // same time. Use the least favourable of both tyre paths.
        for(double cross:{-.215,0.,.215}){
          int j=world.cell(p+dir*delta+cross*across);
          if(j<0 || world.terrain[j].slope>.075){
            link.limits[i]=std::min(link.limits[i],climb?1.12:upper_descent?upper_limit:.84);
            break;
          }
        }
      }
    }
    // Speed changes must fit before the restriction, including actuator
    // response. Use a gentler ramp here than for open-floor braking.
    for(int i=1;i<=steps;++i)
      link.limits[i]=std::min(link.limits[i],
          std::sqrt(link.limits[i-1]*link.limits[i-1]+2.4*link.spacing));
    for(int i=steps-1;i>=0;--i)
      link.limits[i]=std::min(link.limits[i],
          std::sqrt(link.limits[i+1]*link.limits[i+1]+3.6*link.spacing));
  }
  for(int i=1;i<=steps;++i)
    link.travel_time+=2.*link.spacing/(link.limits[i-1]+link.limits[i]);
  return link;
}
}

bool Track::crossesStop(const V2& from,const V2& velocity,const V2& command,double t,double delay) const {
  // The initial rollout can be clear even if a crossing vehicle
  // arrives at the stopping point just after braking. Predict closest
  // approach during the remaining trustworthy part of this track.
  const double age=t-stamp;
  if(hits<3 || age<0. || age>.67 || surface() || unseen)
    return false;
  // Integral of the velocity response over a 240 ms command followed
  // by zero. Include current momentum even if the command turns around.
  auto conflict=[&](const V2& movement,double lead){
    const V2 brake=from+(10.2/80.+lead)*velocity;
    const V2 stop=brake+.24*command;
    const double horizon=std::clamp((stop-p-age*movement).dot(movement)/movement.squaredNorm(),
                                    .60,std::min(1.20,1.45-age));
    const V2 car=p+(age+horizon)*movement;
    const double gap=(stop-car).norm();
    // A broad face that has just started moving can still rotate or
    // expose a different edge. Leave enough room to resume scanning.
    const bool incoming=hits>=5 && radius>=.30 && (from-p).dot(movement)>0.;
    const double uncertainty=incoming?std::min(.115,.13*(age+horizon)):0.;
    // Do not reject a withdrawal that increases separation over immediate
    // braking. The detailed response check still guards the first 600 ms.
    return gap<radius+kRadius+.055+uncertainty && gap+.003<(from-car).norm() &&
           gap+.003<(brake-car).norm();
  };
  const auto unsafe=[&](const V2& candidate){
    return conflict(candidate,0.) || (delay>0. && conflict(candidate,std::min(.1,delay)));
  };
  if(v.squaredNorm()>=.065 && unsafe(v)) return true;
  return age<.19 && hits>=5 && radius>=.30 && brake_hint.squaredNorm()>.065 &&
         (from-p).dot(brake_hint)>.06 && unsafe(brake_hint);
}

double Passage::speed(double remaining) const{
  if(limits.empty() || spacing<=0.) return 0.;
  const double samples=std::clamp(remaining/spacing,0.,double(limits.size()-1));
  const size_t k=static_cast<size_t>(samples);
  if(k+1>=limits.size()) return limits.back();
  return std::lerp(limits[k],limits[k+1],samples-k);
}

double Passage::command(double remaining,double measured,bool feedback) const {
  const double limit=speed(remaining);
  double cap=limit;
  if(feedback){
    // A downhill chassis can exceed its requested speed before the rear
    // tyres reach the toe. Bleed off measured overspeed without demanding
    // reverse motion or compensating for the slower climb in the other
    // direction. Retain the separate stopping controller near the exit.
    const double excess=std::max(0.,measured-limit-.015);
    cap-=std::min(.42*limit,1.55*excess);
  }
  return std::clamp(5.8*remaining-.48*measured,-.23,cap);
}

// After braking against gravity the drive can retain a reverse load.
// Approach the rising profile one actuator response ahead. Use the
// measured speed to bound travel, never anticipate through a falling
// limit, and leave exit braking and overspeed feedback in charge.
double Passage::recover(double remaining,double measured,double requested,double delay) const {
  if(!(remaining>.62 && remaining<=level_runout && measured>.22 &&
       delay>=0. && delay<=.020 && spacing>0.)) return requested;
  const double here=speed(remaining);
  if(requested<here || measured>here-.025) return requested;
  const double response=.105+delay;
  const double distance=response*(measured+1.1*response);
  double cap=here;
  for(double step=spacing;step<distance+spacing;step+=spacing){
    const double next=speed(remaining-std::min(distance,step));
    if(next<cap) return requested;
    cap=next;
  }
  return std::max(requested,std::min({cap,here+.23,measured+.34}));
}

Planner::Planner(const World& world,PlannerConfig cfg) : world_(world),cfg_(cfg) {
  refresh();
}

double Passage::requiredGrade(double start_z,double entry_z,double exit_z,double goal_z) const {
  const double net=goal_z-start_z,step=exit_z-entry_z;
  if(grade_cost<=0. || step*net<=0.) return 0.;
  // A ramp in the right direction can still require descending to
  // its foot or climbing back up after the exit. Count only crossings
  // inside the requested height interval. Taper across the 2–4 cm
  // uncertainty band of the surveyed landings.
  const double overlap=std::max(0.,std::min(std::max(start_z,goal_z),std::max(entry_z,exit_z))-
                                    std::max(std::min(start_z,goal_z),std::min(entry_z,exit_z)));
  const double outside=std::max(0.,std::abs(step)-overlap);
  const double needed=std::min(std::abs(net),std::abs(step));
  return std::min(1.,kGradeWeight*needed/grade_cost)*std::clamp((.040-outside)/.020,0.,1.);
}

void Planner::refresh() {
  const auto& w=world_;
  const int n=w.w*w.h;
  links_.clear();
  entrances_.clear();dynamic_cost_=false;
  cost_.assign(n,0);speed_.assign(n,0);dist_.resize(n);parent_.resize(n);portal_.assign(n,-1);
  extra_.assign(n,0); jump_.resize(n);
  // Conservative envelope of the actual CAD hull at an axial heading.
  // A free narrow gap must fit the corners as well as the two sides.
  const int half=std::ceil((kRadius+.009)/w.res+1);
  cv::Mat stencil=cv::Mat::zeros(2*half+1,2*half+1,CV_8U);
  std::vector<Eigen::Vector2i> fringe;
  for(int dy=-half;dy<=half;++dy) for(int dx=-half;dx<=half;++dx){
    const double x=std::max(0.,(std::abs(dx)-.5)*w.res);
    const double y=std::max(0.,(std::abs(dy)-.5)*w.res);
    if(std::max(x,y)<kHalfWidth+.009 && std::hypot(x,y)<kRadius+.009)
      stencil.at<uint8_t>(dy+half,dx+half)=1;
    else {
      const double nx=std::max(0.,x-.5*w.res);
      const double ny=std::max(0.,y-.5*w.res);
      // Keep the full swept disk as a broad phase. The same list then
      // answers axial, arbitrary-yaw and continuous-turn queries.
      if(std::hypot(nx,ny)<kRadius+.009)
        fringe.emplace_back(dx,dy);
    }
  }
  cv::Mat blocked(w.h,w.w,CV_8U);
  for(int i=0;i<n;++i)
    blocked.data[i]=w.excluded(i) || w.terrain[i].headroom<kUpright+.015;
  cv::Mat unsafe;
  cv::dilate(blocked,unsafe,stencil,{-1,-1},1,cv::BORDER_CONSTANT,cv::Scalar(1));
  // A long upright aisle can restrict the lidar sweep and force the
  // controller to wait for new low returns. Distinguish a tube from one
  // isolated wall by looking for a nearby wider line of travel. Charge
  // expected observation time per metre, without commanding a lower
  // speed when a fresh view is actually available.
  cv::Mat nearby;
  if(cfg_.sweep && !cfg_.shortest){
    const int side=2*int(std::ceil(.20/w.res))+1;
    cv::Mat floor(w.h,w.w,CV_32FC1);
    std::copy(w.clearance.begin(),w.clearance.end(),floor.ptr<float>());
    cv::dilate(floor,nearby,cv::getStructuringElement(cv::MORPH_RECT,{side,side}));
  }
  // A shortcut can put one wheel on a bank even if the centre cell is
  // level. Approximate the swept tyre contacts with a 32 cm radius disk.
  // Blend the height range there with the measured centre grade. The
  // deadbands suppress centimetre-scale drawing and registration noise.
  // This is a soft cost only. Keep the graph, braking and speed limits
  // intact when a climb is necessary to reach a platform or avoid a car.
  grade_boost_=0.;
  grade_.assign(n,0.f);
  if(cfg_.prefer_level && !cfg_.shortest){
    cv::Mat span,heights(w.h,w.w,CV_32FC1);
    for(int i=0;i<n;++i) heights.ptr<float>()[i]=w.terrain[i].z;
    const int r=std::max(1,int(std::round(.32/w.res)));
    cv::morphologyEx(heights,span,cv::MORPH_GRADIENT,
                     cv::getStructuringElement(cv::MORPH_ELLIPSE,{2*r+1,2*r+1}));
    for(int i=0;i<n;++i){
      const double support=std::clamp((span.ptr<float>()[i]-.024)/(.85*2*r*w.res),0.,.50);
      const double grade=w.terrain[i].slope;
      const double centre=grade*std::clamp((grade-.050)/.10,0.,1.);
      grade_[i]=kGradeWeight*std::lerp(centre,support,.55);
    }
  }
  features_.clear();boundary_.resize(n+1);
  for(int i=0;i<n;++i){
    boundary_[i]=int(features_.size());
    if(unsafe.data[i]) continue;
    // An upright path cannot enter the side rails, even on open ground
    // before the beam. Apply this equally to A*, shortcuts and recovery.
    const V2 p=w.center(i);
    bool confined=false;
    for(int k=0;k<int(w.gates.size());++k){
      const auto& gate=w.gates[k];
      if(gate.confined(p,kHalfWidth+.022)){confined=true;break;}
      const double s=gate.along(p);
      if(std::abs(s)<gate.extent(s)+kRadius+.030+w.res &&
         std::abs(gate.lateral(p))<.5*gate.width+w.res) features_.push_back(-k-1);
    }
    if(confined) continue;
    // The dilation checks cell centres. A shortcut can traverse any
    // point inside a free cell, including half a cell closer to a wall.
    for(const auto& d:fringe){
      const int j=w.index(i%w.w+d.x(),i/w.w+d.y());
      if(j>=0 && blocked.data[j]) features_.push_back(j);
    }
    double slope=w.terrain[i].slope;
    const double clearance=w.clearance[i];
    const double room=std::clamp((clearance-.36)/.32,0.,1.);
    double vmax=cfg_.approach_speed+(cfg_.speed-cfg_.approach_speed)*room;
    // The graph has no information about approach length or braking
    // room. Grant the open-ramp speed only on a checked straight below.
    const double grade=std::clamp((slope-.055)/.16,0.,1.);
    vmax=std::min(vmax,std::lerp(cfg_.speed,std::min(2.,cfg_.slope_speed),grade));
    speed_[i]=vmax;
    cost_[i]=cfg_.shortest?1.:(1.+.12*(1.-room))/vmax;
    cost_[i]+=grade_[i];
    if(!nearby.empty()){
      const double width_margin=nearby.ptr<float>()[i]-kRadius;
      cost_[i]+=.36*std::clamp((.15-width_margin)/.08,0.,1.);
    }
  }
  boundary_[n]=int(features_.size());
  // Diagonals cannot cut corners, hence four-connected components suffice.
  region_.resize(n);
  cv::Mat labels(w.h,w.w,CV_32S,region_.data());
  for(int i=0;i<n;++i) unsafe.data[i]=standable(i);
  regions_=cv::connectedComponents(unsafe,labels,4,CV_32S,cv::CCL_WU);
  for(int id=0;id<int(w.gates.size());++id){
    const auto& g=w.gates[id];
    if(g.width<2*(kHalfWidth+.015) || g.clearance<kFolded+.003) continue;
    // Stage clear of the roof on a level patch, even for a ramp immediately
    // behind the opening. Crossing edges are the only way through a low beam.
    auto end=[&](double sign)->int {
      const double minimum=std::max(.76,g.extent(sign)+kRadius+.205);
      int landing=-1;
      // On a level, fully open shoulder the last one or two cells of a
      // folded traversal merely replace faster upright travel. Consider
      // those cells only with clearance for the complete turning envelope
      // and lateral corrections. Keep the usual fallback on narrow rails.
      for(int step=-2;step*w.res<=1.40;step++){
        const double d=minimum+step*w.res;
        int i=w.cell(g.center+sign*d*g.axis);
        if(i<0 || w.terrain[i].blocked){
          if(step<0) continue;
          break;
        }
        // A narrow landing can require almost a full independent scanner
        // revolution before the next departure. Prefer a nearby level
        // shoulder with enough swept clearance even after wall correction.
        if(landing>=0 && (std::abs(g.along(w.center(i))-g.along(w.center(landing)))>.66 ||
                          d>2.63 || !standable(i))) break;
        if(!standable(i) || w.terrain[i].slope>=.075) continue;
        // Check both axles. A centre cell just beyond the top of a ramp can
        // still leave the rear wheels on a grade during the service exchange.
        bool level=true;
        for(double wheel:{-.24,.24}) for(double across:{-.215,0.,.215}){
          const V2 axle=g.center+(g.along(w.center(i))+wheel)*g.axis;
          const int j=w.cell(axle+across*normal(g.axis));
          if(j<0 || w.terrain[j].blocked || w.terrain[j].slope>.085 ||
             std::abs(w.terrain[j].z-w.terrain[i].z)>.022)
            level=false;
        }
        if(!level) continue;
        const V2 p=g.center+g.along(w.center(i))*g.axis;
        if(step<0){
          if(sign*g.along(p)-g.extent(sign)<kRadius+.145 || !tightPivot(p)) continue;
        } else if(landing<0) landing=i;
        const V2 lateral=(step<0?.065:.042)*normal(g.axis);
        if(spinClear(p) && spinClear(p+lateral) && spinClear(p-lateral)) return i;
      }
      return landing;
    };
    const int a=end(-1.),b=end(1.);
    if(a<0 || b<0) continue;
    const V2 entry=g.center+g.along(w.center(a))*g.axis;
    const V2 exit=g.center+g.along(w.center(b))*g.axis;
    bool possible=true;
    for(double d=0;d<=(exit-entry).norm();d+=.02){
      const auto p=entry+d*g.axis;
      int i=w.cell(p);
      if(i<0 || w.terrain[i].blocked || w.clearance[i]<kHalfWidth+.005 ||
         w.terrain[i].headroom<kFolded+.003) possible=false;
    }
    if(!possible) continue;
    for(int direction:{1,-1}){
      const int i=direction>0?a:b;
      portal_[i]=int(links_.size());
      entrances_.push_back(i);
      links_.push_back(passage(w,cfg_,id,direction>0?entry:exit,direction>0?exit:entry));
      auto& link=links_.back();
      // A portal skips all grid edges inside the folded crossing.
      // Price the same grade field along its axis, once per direction.
      if(cfg_.prefer_level && !cfg_.shortest){
        const int steps=std::max(1,int(std::ceil((link.exit-link.entry).norm()/(.5*w.res))));
        const V2 wheel=.215*normal(link.dir());
        double exposure_cost=0.;
        for(int k=0;k<steps;++k){
          const V2 at=link.entry+((k+.5)/steps)*(link.exit-link.entry);
          const int sample=w.cell(at),left=w.cell(at+wheel),right=w.cell(at-wheel);
          if(sample<0) continue;
          exposure_cost+=grade_[sample];
          if(left<0 || right<0) continue;
          // The same height change on a short, steep ramp needs more
          // alignment and hinge reserve. Use the median over the two tyre
          // paths and centre. A single erroneous patch cannot price out
          // an otherwise level route. This only affects route selection.
          const double a=w.terrain[left].slope,b=w.terrain[sample].slope,c=w.terrain[right].slope;
          const double grade=std::clamp(b,std::min(a,c),std::max(a,c));
          exposure_cost+=.85*std::clamp((grade-.230)/.040,0.,1.);
        }
        link.grade_cost=exposure_cost*(link.exit-link.entry).norm()/steps;
      }
      // Pricing a crossing by its centreline alone favours an exit
      // which needs a separate slow side step to see the next path.
      // Centring during the last part of braking saves some time but
      // still needs a steady low-speed stop on the narrow shoulder.
      if(cfg_.sweep && !pivotClear(link.exit)){
        const auto shoulder=exitPivot(link.exit,link.exit,normal(g.axis),link.heading(),link.heading());
        link.departure_delay=shoulder?.31:.55;
      }
    }
  }
  addDiagonalLinks();
  cacheWalks();
}

template<bool live,class F>
void Planner::neighbours(int i,F visit) const {
  const auto& w=world_;
  auto allowed=[&](int j){return live?open(j):standable(j);};
  for(int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy){
    if(!dx && !dy) continue;
    const int j=w.index(i%w.w+dx,i/w.w+dy);
    if(!allowed(j)) continue;
    const bool diagonal=dx&&dy;
    if(diagonal && (!allowed(i+dx) || !allowed(i+dy*w.w))) continue;
    const double dz=w.terrain[j].z-w.terrain[i].z;
    const double length=std::sqrt(w.res*w.res*(diagonal?2.:1.)+dz*dz);
    const float cost=live ? walkCost(i)+extra_[i]+walkCost(j)+extra_[j]
                          : cost_[i]+cost_[j];
    visit(j,float(length*.5*cost));
  }
}

// A survey revises its terrain online. On a measured, fixed map we
// can cache the static walking cost to each portal in its own region.
// No crossing, dynamic reservation or request is part of this cache.
void Planner::cacheWalks(){
  rank_.clear();walks_.clear();
  const auto& w=world_;
  if(w.mode!="adapted" || cfg_.shortest || links_.empty()) return;
  std::vector<int> sizes(regions_);
  rank_.resize(region_.size(),-1);
  for(int i=0;i<int(region_.size());++i)
    if(region_[i]) rank_[i]=sizes[region_[i]]++;
  // A large custom map with many openings falls back to the inexpensive
  // octile heuristic instead of multiplying the map size by every exit.
  size_t remaining=8*1024*1024/sizeof(WalkCost);
  for(int source:entrances_){
    const auto cells=size_t(sizes[region_[source]]);
    if(cells>remaining){rank_.clear();return;}
    remaining-=cells;
  }
  walks_.reserve(entrances_.size());
  using Item=std::pair<WalkCost,int>;
  for(int source:entrances_){
    auto& dist=walks_.emplace_back(sizes[region_[source]],std::numeric_limits<WalkCost>::max());
    std::priority_queue<Item,std::vector<Item>,std::greater<Item>> frontier;
    dist[rank_[source]]=0;
    frontier.emplace(0,source);
    while(!frontier.empty()){
      auto [g,i]=frontier.top();frontier.pop();
      if(g>dist[rank_[i]]) continue;
      neighbours<false>(i,[&](int j,float edge){
        auto& best=dist[rank_[j]];
        const double step=walk_units*edge;
        if(!(step>=0. && step<best-g)) return;
        best=g+WalkCost(step);
        frontier.emplace(best,j);
      });
    }
  }
}

void Planner::obstacles(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t,
                        std::optional<V2> mission) {
  if(!dynamic_cost_ && tracks.empty()) return;
  dynamic_cost_=!tracks.empty();
  std::fill(extra_.begin(),extra_.end(),0.f);
  const auto& w=world_;
  for(const auto& o:tracks){
    if(t-o.stamp>o.lifetime() || !o.p.allFinite() || !o.v.allFinite()) continue;
    const V2 p=o.position(t);
    const V2 to_start=from-p;
    const double speed=o.v.norm();
    // The parked envelope already includes 70 mm outside every measured
    // face. Keep an additional 80 mm for steering and cell discretisation.
    // The first sign of departure restores the moving-object reserve.
    const bool parked=o.shapeKnown(),face=o.confirmedFace(t);
    const double radius=o.radius+kRadius+(o.surface()?.060:(parked?.080:.11));
    // A vehicle coming straight at a narrow exit can occupy it before
    // a lateral manoeuvre finishes. Reserve its swept footprint early.
    // A crossing track still gets the short horizon so we can pass behind.
    const bool approaching=o.hits>=3 && speed>.25 && t-o.stamp<.48 &&
        to_start.dot(o.v)>.35*speed && to_start.dot(o.v)<4.*speed &&
        std::abs(to_start.dot(normal(o.v)))<(radius+.25)*speed;
    double horizon=speed<.10?0.:std::clamp(1.45-(t-o.stamp),0.,.65);
    double guard=radius;
    if(approaching){
      guard+=.065;
      // Keep the extra reservation short of the current cell. Never
      // shorten the immediate collision envelope just to find a path.
      const double until_start=(to_start.norm()-guard-.07)/speed;
      horizon=std::max(horizon,std::min({1.55,1.55/speed,until_start}));
    }
    const V2 segment=o.v*std::max(0.,horizon);
    // A head-on car can seal a gap behind a corner. A reservation that
    // shrinks as it closes can reopen that gap just as we start backing
    // out. Keep the forward part of the approach closed while leaving
    // both side steps and the escape route available. The immediate
    // collision envelope above still applies in all directions.
    const V2 axis=o.v/std::max(.01,speed);
    const double along=to_start.dot(axis);
    const double width=kRadius+o.radius+.14;
    const bool head_on=approaching && !o.surface() && !o.unseen && o.hits>=5 &&
        speed>=.27 && along>.50 && along<std::min(3.05,1.40+3.7*speed) &&
        std::abs(to_start.dot(normal(axis)))<width-.15 &&
        ((goal-from).dot(axis)<-.78*(goal-from).norm() ||
         (mission && (*mission-from).dot(axis)<-.78*(*mission-from).norm()));
    const V2 end=p+(head_on?std::max(along,segment.norm())*axis:segment);
    // Give a stopped vehicle room to reverse along its most recent
    // direction. Include this patch in the search as well as braking;
    // otherwise the shortest route leads straight back into the lane
    // that we have just cleared. If already beside the patch leave room
    // to withdraw, without ever reducing the ordinary obstacle envelope.
    const V2 back=cfg_.field_grade?o.returnSweep(t):V2::Zero();
    const bool returning=back.squaredNorm()>.015*.015;
    const double inv=1./std::max(1.e-10,back.squaredNorm());
    const auto back_gap=[&](const V2& q){
      const V2 d=q-o.p;
      return (d-std::clamp(d.dot(back)*inv,0.,1.)*back).norm();
    };
    const double reserve=returning?std::min(kRadius+o.radius+.15,back_gap(from)-.080):0.;
    // A static cost grid used to hold even the last waypoint until
    // the reversal lease expired. Once we actually see a stopped car,
    // apply its extra reservation to every cell reachable during that
    // lease. Keep both the ordinary body and its 70 mm allowance over
    // the entire map. The live braking veto still checks the full sweep.
    const double until=o.moving_stamp+Track::return_time-t;
    const double reach=returning && o.observedStop(t) && (goal-o.p).norm()<1.60?
        std::max(4.,1.3*cfg_.speed)*std::max(0.,until)+.16+1.42*w.res:
        std::numeric_limits<double>::infinity();
    const V2 tail=returning?V2(o.p+back):p;
    const double border=std::max(guard,reserve)+.45;
    const V2 first=(p.cwiseMin(end).cwiseMin(tail)-w.origin-V2::Constant(border))/w.res;
    const V2 last=(p.cwiseMax(end).cwiseMax(tail)-w.origin+V2::Constant(border))/w.res;
    const double inverse=1./std::max(1.e-10,segment.squaredNorm());
    const int xmax=std::min(w.w-1,int(last.x())),ymax=std::min(w.h-1,int(last.y()));
    for(int y=std::max(0,int(first.y()));y<=ymax;++y) for(int x=std::max(0,int(first.x()));x<=xmax;++x){
      const int j=x+y*w.w;
      if(extra_[j]<0) continue;
      const V2 delta=w.center(j)-p;
      if(head_on && delta.dot(axis)>=0. && delta.dot(axis)<along-.105 &&
         std::abs(delta.dot(normal(axis)))<width){
        extra_[j]=-1;
        continue;
      }
      const double u=std::clamp(delta.dot(segment)*inverse,0.,1.);
      double margin=parked?o.separation(w.center(j),t)-(guard-o.radius):
                                  (delta-u*segment).norm()-guard;
      if(face) margin=std::max(margin,o.faceSeparation(w.center(j))-kRadius-.080);
      if(returning && (w.center(j)-from).squaredNorm()<=reach*reach)
        margin=std::min(margin,back_gap(w.center(j))-reserve);
      if(margin<0) extra_[j]=-1;
      else if(margin<.45) extra_[j]=std::max(extra_[j],float((.45-margin)*2.5/(1.+u*horizon)));
    }
  }
}

int Planner::connect(const V2& p,bool start) const {
  const auto& w=world_;
  int i=w.cell(p);
  if(open(i)) return i;
  // A small tracking error can put the centre next to the single valid cell
  // in a corridor. Allow recovery only in verified, unoccupied space.
  if(!start || i<0 || w.clearance[i]<kHalfWidth || w.terrain[i].headroom<kUpright ||
     extra_[i]<0) return -1;
  double best=.115;
  int near=-1;
  for(int dy=-2;dy<=2;++dy) for(int dx=-2;dx<=2;++dx){
    const int j=w.index(i%w.w+dx,i/w.w+dy);
    if(!open(j)) continue;
    const double d=(w.center(j)-p).norm();
    if(d<best){near=j;best=d;}
  }
  return near;
}

bool Planner::chordClear(int i,const V2& a,const V2& b,Footprint body,bool departing) const {
  const auto& w=world_;
  const double extent=body.extent;
  const double radius=std::max(kRadius+.001,extent);
  for(int k=boundary_[i];k<boundary_[i+1];++k){
    const int j=features_[k];
    double lo=0.,hi=1.;
    if(j<0){
      const auto& gate=w.gates[-1-j];
      const double x=gate.along(a),y=gate.along(b);
      const double u=gate.lateral(a),v=gate.lateral(b);
      if(clip(x,y,gate.extent(1)+extent+.021,lo,hi) &&
         clip(-x,-y,gate.extent(-1)+extent+.021,lo,hi) &&
         clip(u,v,.5*gate.width,lo,hi) && clip(-u,-v,.5*gate.width,lo,hi)) return false;
      continue;
    }
    // Inside one grid cell each unsigned distance to an occupied
    // rectangle is affine (or identically zero). Clip to the axial box,
    // then minimize the squared distance there for the rounded corners.
    const V2 c=w.center(j);
    const V2 x=((a-c).cwiseAbs().array()-.5*w.res).max(0.);
    const V2 y=((b-c).cwiseAbs().array()-.5*w.res).max(0.);
    if(!clip(x.x(),y.x(),extent,lo,hi) ||
       !clip(x.y(),y.y(),extent,lo,hi)) continue;
    // x and y are the unsigned per-axis gaps at the two endpoints.
    // Their coordinate sums are the L1 distance to the tile, affine
    // within this grid chord. Clip the same interval as the axial box
    // and disk so all three constraints refer to the same instant.
    if(body.sum<1. && !clip(x.sum(),y.sum(),body.sum,lo,hi)) continue;
    const V2 d=y-x;
    // A small error in an estimated wall can put the *current* hull
    // millimetres inside a cell face. For a short, unrotated side step
    // only, allow separation from that face on the first grid chord.
    // Both the axial and radial distances must increase monotonically,
    // and the discrepancy must be resolved before the next cell. This
    // branch cannot exempt a gate or any newly encountered obstacle.
    if(departing){
      Eigen::Index axis;
      const double gap=x.maxCoeff(&axis);
      if(gap<extent && extent-gap<.012 && y[axis]>=extent &&
         x.dot(d)>0. && d[axis]>.5*(b-a).norm()) continue;
    }
    const double t=std::clamp(-x.dot(d)/std::max(1e-24,d.squaredNorm()),lo,hi);
    if((x+t*d).squaredNorm()<radius*radius) return false;
  }
  return true;
}

double Planner::lineCost(const V2& a,const V2& b,Footprint body,bool departing,Layer layer) const {
  const auto& w=world_;
  const auto usable=[&](int i){return layer==Layer::live?open(i):standable(i);};
  const auto cost=[&](int i){return walkCost(i)+(layer==Layer::live?extra_[i]:0.f);};
  const double extent=body.extent;
  int current=w.cell(a);
  const int target=w.cell(b);
  if(!usable(current) || !usable(target)) return inf;
  const V2 lo=a.cwiseMin(b)-w.origin,hi=a.cwiseMax(b)-w.origin;
  if(lo.minCoeff()<extent || hi.x()>w.res*w.w-extent || hi.y()>w.res*w.h-extent) return inf;
  // Exact grid traversal. Fixed-distance point samples can jump over a
  // short chord of an occupied cell. Integrate the cost over actual chords
  // and handle a simultaneous corner crossing like the diagonal A* step.
  const V2 start=(a-w.origin)/w.res;
  const V2 delta=(b-a)/w.res;
  const int sx=delta.x()>=0.?1:-1,sy=delta.y()>=0.?1:-1;
  const double length=(b-a).norm();
  const int goal_x=target%w.w, goal_y=target/w.w;
  int x=current%w.w, y=current/w.w;
  double total=0.,last=0.;
  while(current!=target){
    const double tx=x==goal_x?inf:(x+(sx>0)-start.x())/delta.x();
    const double ty=y==goal_y?inf:(y+(sy>0)-start.y())/delta.y();
    const double next=std::clamp(std::min(tx,ty),last,1.);
    if(boundary_[current]!=boundary_[current+1] &&
       !chordClear(current,a+last*(b-a),a+next*(b-a),body,departing)) return inf;
    departing=false;
    total+=(next-last)*cost(current);
    last=next;
    if(std::abs(tx-ty)<1.e-10){
      if(!usable(w.index(x+sx,y)) || !usable(w.index(x,y+sy))) return inf;
      x+=sx;y+=sy;
    } else if(tx<ty) x+=sx;
    else y+=sy;
    current=w.index(x,y);
    if(!usable(current)) return inf;
  }
  if(boundary_[target]!=boundary_[target+1] && !chordClear(target,a+last*(b-a),b,body,departing)) return inf;
  return length*(total+(1.-last)*cost(target));
}
bool Planner::segment(const V2& a,const V2& b) const {return std::isfinite(lineCost(a,b));}
bool Planner::fixedHeading(const V2& a,const V2& b,double yaw) const {
  return std::isfinite(yaw) && std::isfinite(lineCost(a,b,atHeading(yaw)));
}
bool Planner::spinSegment(const V2& a,const V2& b) const {
  return a.allFinite() && b.allFinite() && std::isfinite(lineCost(a,b,turning));
}
bool Planner::backoffSweep(const V2& p,const V2& v,const V2& command) const {
  // A discretionary back-off can begin in a cell reserved for another
  // vehicle. Check the spinning hull against terrain, including inertia.
  // The live obstacle, visibility and braking vetoes remain independent.
  if(!p.allFinite() || !v.allFinite() || !command.allFinite()) return false;
  const V2 coast=p+.16*v,end=coast+.37*command;
  const auto clear=[&](const V2& a,const V2& b){
    return std::isfinite(lineCost(a,b,turning,false,Layer::terrain));
  };
  return clear(p,coast) && clear(coast,end) && clear(p,end);
}
bool Planner::laneCapture(const V2& from,const V2& to,double error,double rate) const {
  if(!from.allFinite() || !to.allFinite() || !std::isfinite(error+rate)) return false;
  if(spinSegment(from,to)) return true;
  // Once within a small correction of an axial heading, bound the
  // stopping sweep with the CAD support for |yaw| <= .31 rad. The
  // piecewise support envelope stays below .36 over that interval.
  if(std::abs(error)+.14*std::abs(rate)>.29) return false;
  return std::isfinite(lineCost(from,to,Footprint{.370,1.}));
}

bool Planner::liftChord(const V2& from,const V2& to,double yaw,double rate,const V2& velocity) const {
  if(!from.allFinite() || !to.allFinite() || !velocity.allFinite() ||
     !std::isfinite(yaw+rate) || (from-to).norm()>.11 || velocity.norm()>.14 ||
     std::abs(rate)>.055) return false;
  // The drive may coast perpendicular to the recovery chord. Enclose
  // that displacement, the current yaw rate and one more control tick.
  auto body=atHeading(yaw);
  const double pad=.005+.17*velocity.norm()+kRadius*(.012+.17*std::abs(rate));
  body.extent+=pad;
  body.sum+=std::sqrt(2.)*pad;
  return std::isfinite(lineCost(from,to,body));
}

bool Planner::brakeClear(const V2& p,const V2& drift,double yaw,double error,double rate,
                         const V2& support) const {
  if(!p.allFinite() || !drift.allFinite() || !std::isfinite(yaw) ||
     !std::isfinite(error) || !std::isfinite(rate) ||
     !support.allFinite() || support.norm()>.079001 ||
     drift.norm()>.006 || std::abs(error)>.025 || std::abs(rate)>.055) return false;
  // Enclose the complete yaw correction and a short coast after release.
  // Support in each unit direction can grow by at most radius * angle
  // from the midpoint. Check that envelope along the whole braking chord.
  auto body=atHeading(yaw+.5*error);
  const double pad=kRadius*(.5*std::abs(error)+.10*std::abs(rate)+.006);
  body.extent+=pad;
  body.sum+=std::sqrt(2.)*pad;
  const V2 stop=p+drift;
  // Check both the passive coast and the commanded support as if the
  // wheels could instantly follow it over the entire response horizon.
  const V2 loaded=stop+.24*support;
  return std::isfinite(lineCost(p,stop,body)) &&
      (support.isZero() || (std::isfinite(lineCost(stop,loaded,body)) &&
                            std::isfinite(lineCost(p,loaded,body))));
}
bool Planner::viewShift(const V2& from,const V2& to,double heading) const {
  if(!std::isfinite(heading) || (to-from).squaredNorm()>.48*.48 || !spinClear(to)) return false;
  const auto body=atHeading(heading);
  return std::isfinite(lineCost(from,to,body,body.extent<kHalfWidth+.015));
}

// Test the continuous centre against occupied cell rectangles. An upright
// chassis can translate in some spaces where a full turn would clip a
// corner. For rotation, extent includes a small clearance at every bearing.
bool Planner::fits(const V2& p,Footprint body) const {
  const auto& w=world_;
  const double extent=body.extent;
  int k=w.cell(p);
  if(!standable(k)) return false;
  const V2 delta=p-w.origin;
  if(delta.minCoeff()<extent || delta.x()>w.res*w.w-extent || delta.y()>w.res*w.h-extent)
    return false;
  return chordClear(k,p,p,body);
}

std::optional<V2> Planner::terminal(const V2& request,double heading) const {
  // A continuous target near a wall can fall on the wrong side of a 5 cm
  // raster boundary. Look only inside the existing 32 mm stopping tolerance.
  // Never project a goal out of an obstacle, ceiling or reserved lane.
  const auto& w=world_;
  int i=w.cell(request);
  if(w.excluded(i) || !std::isfinite(heading) ||
     w.terrain[i].headroom<kUpright+.015) return {};
  // The grid covers an axially aligned chassis at cell centres. At a
  // continuous pose the nearest face can be up to half a cell closer.
  // Check the requested heading against actual cell rectangles as well.
  const auto body=atHeading(heading);
  const double extent=body.extent;
  if(fits(request,body)){
    // A yaw-dependent endpoint can fit at the very lip of an upright
    // crossing, with hardly any room to arrive or leave at that yaw.
    // Use the same small stopping budget as for a raster seam. Keep
    // the landing, orientation and region, and check BOTH directions
    // against static terrain. The live plan checks moving objects.
    if(w.clearance[i]<kRadius+.10 && !pivotClear(request)){
      if(const auto pivot=gapLanding(request)){
        return gapStop(request,*pivot,heading);
      } else if(w.terrain[i].slope>.085 && !poseClear(request,0.)){
        // An oblique stop on a grade can be sensitive to tiny heading
        // errors under load. Reserve another 14 mm around the target,
        // within the same surface and the existing terminal tolerance.
        const Footprint padded{extent+.014,body.sum+.014*std::sqrt(2.)};
        if(!fits(request,padded)){
          for(double distance:{.006,.009,.012,.015,.018,.021,.0239}){
            for(int j=0;j<32;++j){
              const double a=j*kPi/16.;
              const V2 q=request+distance*V2(std::cos(a),std::sin(a));
              const int k=w.cell(q);
              if(standable(k) && region_[k]==region_[i] &&
                 std::abs(w.terrain[k].z-w.terrain[i].z)<.015 && fits(q,padded)) return q;
            }
          }
        }
      }
    }
    return request;
  }
  // A request beyond the end of a rail may clear the complete swept
  // disk, yet lack the additional margin reserved before a passage.
  // Move only outwards on a level, open landing, within the same 24 mm
  // budget as a raster seam. Never admit a hull overlapping the lane.
  if(standable(i) && w.clearance[i]>=kRadius+.055 && w.terrain[i].slope<.075){
    for(const auto& gate:w.gates){
      const double s=gate.along(request);
      const double gap=std::abs(s)-gate.extent(s);
      if(std::abs(gate.lateral(request))>=.5*gate.width || gap<=kRadius+.001 ||
         gap>=extent+.021) continue;
      const double shift=std::min(.0239,extent+.021+.0135-gap);
      const V2 point=request+std::copysign(shift,s)*gate.axis;
      if(spinClear(point) && fits(point,body) && w.clear(point)>=kRadius+.055 &&
         w.terrain[w.cell(point)].slope<.075) return point;
    }
  }
  // The exterior uncertainty band is deliberately wider than a real
  // obstacle. A corner of an oblique pose can just enter that band
  // despite generous measured room. Move the parking point inward
  // only on an otherwise empty, level edge. Leave the entire two-cell
  // band intact, including an extra pad for the final pose error.
  if(!w.perimeter.empty() && standable(i) && extent>kHalfWidth+.009 &&
     w.clearance[i]>.36 && w.terrain[i].slope<.045){
    for(const auto& gate:w.gates)
      if(gate.confined(request,kRadius+.10)) return {};
    const double range=kRadius+.055;
    const int cells=int(std::ceil(range/w.res))+1;
    int axis=-1;
    double delta=0.;
    for(int y=-cells;y<=cells;++y) for(int x=-cells;x<=cells;++x){
      const int j=w.index(i%w.w+x,i/w.w+y);
      if(j<0) continue;
      const V2 r=w.center(j)-request;
      const V2 gap=(r.cwiseAbs()-V2::Constant(.5*w.res)).cwiseMax(0.);
      if(gap.squaredNorm()>range*range) continue;
      if(w.terrain[j].blocked || w.terrain[j].headroom<kUpright+.015) return {};
      if(!w.perimeter[j] || (x && y)) continue;
      const int k=x?0:1;
      if(gap[k]>=extent) continue;
      if(axis>=0 && axis!=k) return {};
      axis=k;
      const double shift=extent+.018-gap[k];
      if(shift>std::abs(delta)) delta=-std::copysign(shift,r[k]);
    }
    if(axis<0 || std::abs(delta)>.0239) return {};
    V2 q=request;
    q[axis]+=delta;
    const int j=w.cell(q);
    const Footprint padded{extent+.017,body.sum+.017*std::sqrt(2.)};
    if(standable(j) && w.terrain[j].slope<.045 && std::abs(w.terrain[j].z-w.terrain[i].z)<.012 &&
       fits(q,padded) && poseClear(q,heading-.055) && poseClear(q,heading+.055)) return q;
    return {};
  }
  if(w.clearance[i]<kHalfWidth-.5*w.res || axialSupport(heading)>kHalfWidth+.009) return {};
  for(const auto& gate:w.gates)
    if(gate.confined(request,kHalfWidth+.022)) return {};
  std::optional<V2> selected;
  double best=.024;
  const double inset=std::min(.0135,w.res*.49);
  const double interior=w.res*.5-inset;
  for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x){
    int j=w.index(i%w.w+x,i/w.w+y);
    if(!standable(j)) continue;
    const auto c=w.center(j);
    const V2 clipped=c+(request-c).cwiseMax(-interior).cwiseMin(interior);
    // A flat wall only constrains its normal. A tangential grid seam
    // shared by free cells must not consume any of the stopping tolerance.
    for(int mask:{1,2,3}){
      const V2 point(mask&1?clipped.x():request.x(),mask&2?clipped.y():request.y());
      const double shift=(point-request).norm();
      if(shift>=best || w.cell(point)!=j || !fits(point,body)) continue;
      bool interior_ok=true;
      for(double dx:{-inset+1e-7,inset-1e-7}) for(double dy:{-inset+1e-7,inset-1e-7})
        if(!standable(point+V2(dx,dy))) interior_ok=false;
      if(interior_ok){best=shift;selected=point;}
    }
  }
  // A cell-centre clearance of 35 cm can leave under a millimetre at
  // the projected continuous pose. Reserve some of the remaining goal
  // tolerance for coast and scan jitter so the next leg can depart.
  // Stay in the same free cell and check the entire extra displacement.
  if(selected && best>1.e-6 && best<.0239){
    const int cell=w.cell(*selected);
    const Footprint padded{extent+.006,body.sum+std::sqrt(2.)*.006};
    if(w.terrain[cell].slope<.045 && !fits(*selected,padded)){
      const V2 inside=*selected+std::min(.008,.0239-best)*(*selected-request)/best;
      if(w.cell(inside)==cell && fits(inside,padded) && chordClear(cell,*selected,inside,body))
        return inside;
    }
  }
  return selected;
}

bool Planner::pivotClear(const V2& p) const {
  for(const auto& gate:world_.gates) if(gate.confined(p,kRadius+.09)) return false;
  return spinClear(p);
}

bool Planner::tightPivot(const V2& p,double pad) const {
  auto usable=[&](const V2& u){
    const int i=world_.cell(u);
    return open(i) && world_.terrain[i].slope<=.085 && extra_[i]<=.2 && pivotClear(u);
  };
  return usable(p) && usable(p+V2(pad,pad)) && usable(p+V2(-pad,pad)) &&
         usable(p+V2(pad,-pad)) && usable(p-V2(pad,pad));
}

std::optional<V2> Planner::exitPivot(const V2& p,const V2& nominal,const V2& lateral,
                                     double heading,double actual) const {
  // While still folded on a short level landing, protect against
  // centimetric drift during the lift. This branch only considers a
  // nominal pivot that already fits and never replaces it with a less
  // robust one. A missing shoulder leaves the old stop unchanged.
  if(cfg_.field_grade && pivotClear(nominal)){
    for(int i=0;i<=20;++i) for(double sign:{-1.,1.}){
      const V2 q=nominal+sign*(i*.0025)*lateral;
      if(std::abs((q-p).dot(lateral))>.055 || !tightPivot(q,.032) ||
         world_.clear(q)<=kRadius+.035 || !fixedHeading(p,q,actual) ||
         !fixedHeading(p,q,heading)) continue;
      return q;
    }
    return {};
  }
  // A few millimetres of coast or registration drift during the lift
  // can put a marginal pivot back against the rail. Prefer 10 mm of
  // additional room when available on the same shoulder. Retain the
  // nearest admissible pivot in a narrow, two-sided aisle.
  std::optional<V2> nearest;
  for(int k=1;k<=30;++k) for(double sign:{-1.,1.}){
    const V2 q=nominal+sign*(k*.0025)*lateral;
    if(std::abs((q-p).dot(lateral))>.075 || (nearest && (q-*nearest).norm()>.0125+1.e-9) ||
       !tightPivot(q) || !fixedHeading(p,q,heading) || !fixedHeading(p,q,actual)) continue;
    if(tightPivot(q,.018)) return q;
    if(!nearest) nearest=q;
  }
  return nearest;
}

std::optional<V2> Planner::turningPoint(const V2& from,const V2& goal,
                                        double initial_yaw,double final_yaw) const {
  // Translate under the initial heading, turn with a clear swept disk,
  // then enter the final bay at the requested heading. Test both full
  // chords, including intervening corners, against the appropriate hull.
  const auto& w=world_;
  int g=w.cell(goal);
  if(!open(g) || !open(w.cell(from)) || !poseClear(from,initial_yaw) ||
     !poseClear(goal,final_yaw)) return {};
  std::optional<V2> point;
  const int span=std::ceil(1.10/w.res);
  double best=std::numeric_limits<double>::infinity();
  for(int y=-span;y<=span;++y)for(int x=-span;x<=span;++x){
    int i=w.index(g%w.w+x,g/w.w+y);
    if(!open(i) || w.terrain[i].slope>.085 || w.clearance[i]<kRadius+.055 || extra_[i]>.2) continue;
    const V2 p=w.center(i);
    const double cost=(p-from).norm()+(p-goal).norm()+
                      12.*std::max(0.,.50-w.clearance[i]);
    if(cost>=best || !pivotClear(p) || !fixedHeading(from,p,initial_yaw) ||
       !fixedHeading(p,goal,final_yaw)) continue;
    best=cost;
    point=p;
  }
  if(point) return point;
  // A flat strip can be just wide enough to spin on its centreline
  // while neither adjacent cell centre is usable. Only in this case
  // try half-cell offsets. Keep enough room for final position error
  // on both axes and let the controller recheck the measured position.
  for(int y=-2*span;y<=2*span;++y)for(int x=-2*span;x<=2*span;++x){
    const V2 p=w.center(g)+.5*w.res*V2(x,y);
    const double cost=(p-from).norm()+1.15*(p-goal).norm();
    if(cost>=best) continue;
    if(!tightPivot(p) ||
       !fixedHeading(from,p,initial_yaw) || !fixedHeading(p,goal,final_yaw)) continue;
    best=cost;
    point=p;
  }
  return point;
}

V2 Planner::yieldVelocity(const V2& from,const V2& previous,
                          const std::vector<Track>& tracks,double t,
                          const std::function<bool(const V2&)>& allowed) const {
  // A blocked destination does not imply a safe place to wait. Roll out
  // short withdrawals independently of destination reachability. Frozen
  // or crossing tracks outside our stopping footprint do not trigger one.
  const Track* threat=nullptr;
  double earliest=2.25;
  for(const auto& o:tracks){
    if(o.surface() || o.hits<3 || t-o.stamp>.67 ||
       (o.v.squaredNorm()<.065 && !emerging(o,from,t))) continue;
    const V2 r=from-o.position(t);
    const double radius=kRadius+o.radius+.13;
    const double dot=r.dot(o.v);
    const double discriminant=dot*dot-o.v.squaredNorm()*(r.squaredNorm()-radius*radius);
    if(dot<=0. || discriminant<0.) continue;
    const double contact=(dot-std::sqrt(discriminant))/o.v.squaredNorm();
    if(contact<earliest){threat=&o;earliest=contact;}
  }
  if(!threat || !standable(from) || !spinClear(from)) return V2::Zero();
  // Below a scan plus a braking interval, a newly emerging track's
  // filtered speed can substantially understate closing speed. Evaluate
  // a faster exit inside the same speed, visibility and braking limits.
  const double urgency=std::clamp((.40-earliest)/.40,0.,1.);
  const double speed=std::min({cfg_.speed,1.12,.42+threat->v.norm()+.30*urgency});
  const V2 away=from-threat->position(t);
  const V2 axis=threat->v.normalized();
  V2 choice=V2::Zero();
  double best=0.;
  for(int i=0;i<48;++i){
    const double a=i*(2*kPi/48.);
    const V2 u(std::cos(a),std::sin(a));
    if(u.dot(away)<-.025 ||
       std::any_of(tracks.begin(),tracks.end(),[&](const auto& o){
         return entersLane(o,from,u,previous,t);
       })) continue;
    for(int j=1;j<=27;++j){
      const double d=j*.04;
      const V2 p=from+d*u;
      if(!standable(p) || !spinClear(p) || world_.clear(p)<kRadius+.024) break;
      bool unsafe=false;
      // Include servo delay, all other vehicles and any blocked sector.
      for(const auto& o:tracks){
        const V2 q=o.position(t+.14+d/speed);
        const double guard=kRadius+o.radius+.09;
        if((p-q).norm()<std::min(guard,(from-q).norm()+.15*d)){
          unsafe=true;break;
        }
      }
      if(unsafe) break;
      if(d<.40) continue;
      const double lateral=std::abs((away+d*u).dot(normal(axis)));
      const double merit=.46*d+.68*std::min(lateral,1.05)+.29*u.dot(axis)
          +.21*std::min(world_.clear(p),.8)+.16*u.dot(previous);
      // A good geometric direction may still be outside the most recent
      // exposure, or unsafe during initial braking. A rejected candidate
      // must not eclipse a slightly shorter observed way out.
      if(merit<=best) continue;
      const V2 candidate=std::min(speed,1.65*d)*u;
      if(allowed && !allowed(candidate)) continue;
      choice=candidate;best=merit;
    }
  }
  return choice;
}

V2 Planner::escape(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t,
                   const std::function<bool(const V2&)>& allowed,double speed,const V2& velocity) const {
  // A predicted obstacle can cover the start after braking. Do not carve a
  // hole in the cost map. Permit only a short withdrawal that gains clearance
  // from every overlapping obstacle, including its predicted displacement.
  if(tracks.empty() || !standable(from) || world_.clear(from)<kRadius+.02) return V2::Zero();
  // A recently measured parked face can start to close before a stable
  // velocity track exists. Test its guarded exit at the actual requested
  // speed. Never reuse a slow rollout to approve a faster command.
  if(!std::isfinite(speed) || speed<=0.) return V2::Zero();
  const bool guarded=speed!=.42;
  const auto footprint=[&](const V2& end){
    return std::isfinite(lineCost(from,end,turning,false,Layer::terrain));
  };
  if(guarded) {
    if(!cfg_.field_grade || !allowed || tracks.size()!=1 || !velocity.allFinite() ||
       !from.allFinite() || !goal.allFinite() || velocity.norm()>.92) return V2::Zero();
    const auto& o=tracks.front();
    if(o.id<=0 || o.hits<8 || o.unseen || o.split_axis>=0 || !o.p.allFinite() ||
       !o.v.allFinite() || !(o.radius>=.30 && o.radius<=.62) ||
       !(t>=o.stamp && t-o.stamp<=.42) || !footprint(from+.16*velocity)) return V2::Zero();
    speed=std::min({speed,cfg_.speed,1.06});
    if(!(speed>0.)) return V2::Zero();
  }
  V2 choice=V2::Zero();
  double best=std::numeric_limits<double>::infinity();
  for(int i=0;i<36;++i){
    const double a=i*(2*kPi/36.);
    const V2 u(std::cos(a),std::sin(a));
    if(std::any_of(tracks.begin(),tracks.end(),[&](const auto& o){
         return entersLane(o,from,u,velocity,t);
       })) continue;
    for(int j=1;j<=20;++j){
      const double d=j*.04;
      const V2 p=from+d*u;
      if(!standable(p) || world_.clear(p)<kRadius+.02) break;
      bool unsafe=false, escaped=true;
      for(const auto& o:tracks){
        const double radius=kRadius+o.radius+.12;
        const V2 obstacle=o.position(t+std::min(.75,d/speed));
        const double before=(from-obstacle).norm();
        const double after=(p-obstacle).norm();
        if(after<std::min(radius,before+.23*d)){unsafe=true;break;}
        if(after<radius+.025) escaped=false;
      }
      if(unsafe) break;
      if(!escaped || !open(world_.cell(p))) continue;
      // The live costmap deliberately marks the start as occupied.
      // Requiring a live route out of that cell here would veto every
      // guarded withdrawal. Use the exact rotating hull against terrain,
      // together with the increasing separation test above, the live
      // endpoint and the caller's exposure and full braking rollout.
      // Never clear a cell or reuse this chord for route planning.
      if(guarded && (!footprint(p) || !footprint(from+.16*velocity+.37*speed*u))) break;
      const double cost=d+.48*(goal-p).norm()-.12*std::min(1.,world_.clear(p));
      if(cost<best && (!allowed || allowed(speed*u))){best=cost;choice=speed*u;}
      break;
    }
  }
  return choice;
}

// Work outwards from the opening in both directions. The upright path
// does not extend the protected passage or move either service position.
std::optional<std::vector<V2>> Planner::levelLane(const V2& a,const V2& b,
                                                 double cost,bool incoming) const {
  const auto& w=world_;
  if(w.clear(a)>.50 || (b-a).squaredNorm()<4.85*4.85 || (!incoming && !pivotClear(a))) return {};
  for(const auto& edge:links_){
    const V2 stop=incoming?edge.entry:edge.exit;
    if(edge.upright() || (a-stop).norm()>.105) continue;
    const V2 u=(incoming?-1.:1.)*edge.dir(),side=.046*normal(u);
    // An incoming diagonal can merge on the open floor with two
    // shallow bends. Do not widen the allowed turn at either vertex.
    const bool departure=cfg_.field_grade && !incoming;
    const double approach=incoming?.91:departure?.84:.964;
    if(u.cwiseAbs().minCoeff()>1.e-6 || (b-a).dot(u)<approach*(b-a).norm()) continue;
    const double z=w.terrain[w.cell(a)].z;
    const auto level=[&](int i){
      return !w.excluded(i) && w.terrain[i].slope<.045 && std::abs(w.terrain[i].z-z)<.020;
    };
    // The base keeps its axial heading during capture. At a bend the
    // centre can still be on the flat with one tyre already on a bank.
    const auto same_floor=[&](const V2& p){
      const int i=w.cell(p);
      if(!open(i) || !level(i)) return false;
      for(double ds:{-.24,.24}) for(double dx:{-.215,.215})
        if(!level(w.cell(p+ds*u+dx*normal(u)))) return false;
      return true;
    };
    const double heading=edge.heading()-(incoming?0.:kPi/2);
    // A level path through a narrow opening can lack full rotation
    // clearance during the last aligned approach. The other chords must
    // always fit the swept disk. Check the confirmed heading with margin.
    double narrow=0.;
    for(double d=0.;d<=std::min(3.8,(b-a).dot(u)-2.45);d+=.05){
      const V2 q=a+d*u;
      if(!same_floor(q)) break;
      if(w.clear(q)<.50) narrow=d;
      if(d<1.65 || narrow<1. || d-narrow>.84) continue;
      if(!spinClear(q)) continue;
      if((!incoming && !spinSegment(a,q)) || !fixedHeading(a+side,q+side,heading) ||
         !fixedHeading(a-side,q-side,heading)) break;
      const double lane=lineCost(a,q);
      if(!std::isfinite(lane)) break;
      // A destination close to the same wall may need an intermediate
      // point on open floor before the line to the goal is suitable.
      // For an oblique entry use the full checked approach length
      // at no more than .26 rad to the axis. The second bend remains
      // on open ground. Prefer the original straight and mild offsets.
      const V2 side_dir=normal(u);
      const double merge=std::copysign(1.40*std::tan(.26),(b-q).dot(side_dir));
      const std::array<V2,4> candidates{b,q+1.70*u+.32*side_dir,q+1.70*u-.32*side_dir,
                                        q+1.40*u+merge*side_dir};
      for(int j=0;j<(incoming?4:3);++j){
        const V2& next=candidates[j];
        const V2 out=(next-q).normalized();
        if(out.dot(u)<.966 || w.clear(q+.80*out)<.54) continue;
        double value=lane+lineCost(q,next,turning);
        if(j!=0){
          if((b-next).norm()<1.3 || out.dot((b-next).normalized())<.960) continue;
          value+=lineCost(next,b,turning);
        }
        if(value>cost*1.08+.005) continue;
        bool safe=true;
        for(double s=.05;s<=1.40;s+=.05){
          const V2 p=q+s*out;
          if(!same_floor(p) || (s>=.46 && w.clear(p)<.49)){safe=false;break;}
        }
        if(!safe) continue;
        if(j==0) return std::vector<V2>{a,q,b};
        return std::vector<V2>{a,q,next,b};
      }
      // An oblique destination beyond a narrow exit needs a straight
      // capture first. Start a tangent arc only on the wider landing.
      // Retain every tyre/side check along the strip and check the full
      // swept disk and map cost of every chord, including the last one.
      if(!departure || w.clear(q+.50*u+std::copysign(.11,merge)*side_dir)<.49) continue;
      constexpr double reach=1.02,cap=2.58;
      const V2 corner=q+reach*u;
      if((b-corner).norm()<reach+1.30) continue;
      const V2 after=(b-corner).normalized();
      const double turn=(after-u).norm();
      if(turn<.14 || turn>1. || cap*cap*turn>4.8*2.*reach*(1.-.25*turn*turn)) continue;
      std::vector<V2> curve{a,q};
      double value=lane;
      constexpr int steps=24;
      for(int j=1;j<=steps;++j){
        const double f=double(j)/steps;
        const V2 z=corner+reach*(f*f*after-(1.-f)*(1.-f)*u);
        if(!same_floor(z) || ((z-q).norm()>=.80 && w.clear(z)<.49)) break;
        value+=lineCost(curve.back(),z,turning);
        if(!std::isfinite(value)) break;
        curve.push_back(z);
      }
      if(curve.size()!=steps+2) continue;
      value+=lineCost(curve.back(),b,turning);
      if(!std::isfinite(value) || value>cost*1.08+.005) continue;
      curve.push_back(b);
      return curve;
    }
  }
  return {};
}

std::vector<Waypoint> Planner::smooth(const std::vector<V2>& raw,bool staging,
                                      std::optional<Plan::Lane>* lane) const {
  const int n=int(raw.size());
  // Accumulate the current terrain and dynamic costs. Building shortcuts
  // from opposite ends can produce very different braking points.
  std::vector<double> cost(raw.size());
  for(int k=1;k<n;++k){
    const int i=world_.cell(raw[k]);
    cost[k]=cost[k-1]+(raw[k]-raw[k-1]).norm()*(walkCost(i)+std::max(0.f,extra_[i]));
  }
  auto prune=[&](bool reverse,int reach,double ratio){
    const auto at=[&](int k){return reverse?n-1-k:k;};
    std::vector<V2> knots{raw[at(0)]};
    for(int i=0;i+1<n;){
      int j=std::min(n-1,i+reach);
      for(;j>i+1;--j){
        if(lineCost(knots.back(),raw[at(j)])<=std::abs(cost[at(j)]-cost[at(i)])*ratio+.009)
          break;
      }
      knots.push_back(raw[at(j)]);
      i=j;
    }
    if(reverse) std::reverse(knots.begin(),knots.end());
    return knots;
  };
  std::vector<Waypoint> best;
  double best_eta=inf;
  // Once a route admits continuous rotation, do not trade away the
  // available field of view for a slightly faster shortcut.
  bool require_spin=false;
  auto assess=[&](const std::vector<V2>& knots,const std::vector<double>& curve_limits={},double lane_length=0.){
    std::vector<Waypoint> path{{knots[0],0.,cfg_.speed}};
    path.reserve(raw.size()+10);
    double penalty=0.;
    bool full_turn=true;
    for(size_t i=0;i+1<knots.size();++i){
      if(!cfg_.shortest && full_turn && !std::isfinite(lineCost(knots[i],knots[i+1],turning))){
        if(require_spin || (!curve_limits.empty() && !(staging && lane_length>0.))) return;
        full_turn=false;
        penalty+=.35;
      }
      const V2 v=knots[i+1]-knots[i];
      const double length=v.norm();
      const bool through=!staging && !dynamic_cost_ && length>=2.50 && cfg_.slope_speed>2.;
      V2 grade_step=V2::Zero();
      if(through) grade_step=(.32/length)*v;
      const int steps=std::max(1,int(std::ceil(length/.055)));
      if(i>0 && path.size()>1 && length>.01){
        const V2 prior=(path.back().p-path[path.size()-2].p).normalized();
        const double turn=(prior-v.normalized()).norm();
        if(!curve_limits.empty() && curve_limits[i]>0.)
          path.back().speed=std::min(path.back().speed,curve_limits[i]);
        else if(turn>.12) path.back().speed=std::min(path.back().speed,.33+.46/turn);
      }
      for(int j=1;j<=steps;++j){
        const V2 p=knots[i]+(double(j)/steps)*v;
        const int idx=world_.cell(p);
        const double ordinary=std::max(.35,speed(idx));
        double speed_limit=ordinary;
        // Require real height change along travel, space to both
        // accelerate and brake, and room for the swept chassis. Leave
        // the normal rate on approaches to protected passages. Changing
        // their arrival speed also changes the last sweep and the force
        // remaining when the vehicle aligns with the walls.
        const double along=length*j/steps;
        if(through && along>=.95 && length-along>=1.55 && idx>=0 &&
           world_.clearance[idx]>.80 && world_.terrain[idx].slope>.055 &&
           world_.terrain[idx].slope<.48){
          const int before=world_.cell(p-grade_step),after=world_.cell(p+grade_step);
          if(!world_.excluded(before) && !world_.excluded(after) &&
             std::abs(world_.terrain[before].z-world_.terrain[after].z)>.055){
            const double grade=std::clamp((world_.terrain[idx].slope-.055)/.16,0.,1.);
            const double room=std::clamp((world_.clearance[idx]-.80)/.35,0.,1.);
            speed_limit=std::lerp(cfg_.speed,std::lerp(2.,cfg_.slope_speed,room),grade);
          }
        }
        // A level straight can use more of the cruise speed between
        // bends. Retain the map cost when comparing paths, the live
        // obstacle limit and both endpoint braking zones.
        if(!dynamic_cost_ && !cfg_.shortest && length>1.55 &&
           idx>=0 && world_.clearance[idx]>.52 && world_.terrain[idx].slope<.038 &&
           along>.20 && length-along>.35){
          // A fully rotatable long straight can also be approached at
          // a higher speed. Keep at least 14 cm beyond the swept radius,
          // space for braking and the ordinary dynamic and grade limits.
          const bool open=full_turn && length>2.6 && along>.25 && length-along>1.45;
          const double margin=std::clamp((world_.clearance[idx]-(open?.485:.52))/.105,0.,1.);
          speed_limit=std::lerp(ordinary,cfg_.speed,margin);
        }
        const bool strip=staging?(i+2==knots.size() || (i+3==knots.size() && length-along<=.46)):
                                 (i==0 || (i==1 && along<=.46));
        if(lane_length>0. && strip)
          speed_limit=std::max(speed_limit,std::min(cfg_.speed,2.58));
        if(idx>=0 && extra_[idx]>.60f)
          speed_limit=std::min(speed_limit,std::max(cfg_.approach_speed,cfg_.speed-1.65*extra_[idx]));
        const double ds=length/steps;
        path.push_back({p,path.back().s+ds,std::min(speed_limit,cfg_.speed)});
        if(idx>=0 && !cfg_.shortest)
          penalty+=ds*(std::max(0.,walkCost(idx)-1./std::min(speed_limit,ordinary))+
                       std::max(0.f,extra_[idx]));
      }
    }
    path.back().speed=0.;
    for(int i=int(path.size())-2;i>=0;--i){
      const auto& next=path[i+1];
      path[i].speed=std::min(path[i].speed,std::sqrt(next.speed*next.speed+
                                               2*cfg_.braking*(next.s-path[i].s)));
    }
    // The backward braking pass alone overvalues short straight sections
    // between bends. Also account for acceleration from rest.
    double speed=0.,eta=penalty;
    for(size_t k=1;k<path.size();++k){
      const double ds=path[k].s-path[k-1].s;
      const double next=std::min(path[k].speed,std::sqrt(speed*speed+2.*cfg_.braking*ds));
      eta+=2.*ds/std::max(.20,speed+next);
      speed=next;
    }
    if(eta<best_eta){best_eta=eta;best=std::move(path);require_spin=full_turn;}
  };
  // Cut long bends with one collision-checked chord. Limiting each cut
  // to less than half the incoming and outgoing edge prevents overlap.
  auto rounded=[&](const std::vector<V2>& route){
    std::vector<V2> result{route.front()};
    for(size_t i=1;i+1<route.size();++i){
      const V2 center=route[i];
      const V2 before=center-route[i-1],after=route[i+1]-center;
      const V2 u=before.normalized(),v=after.normalized();
      const double turn=(u-v).norm();
      bool cut=false;
      if(turn>.14 && turn<1.55){
        const double reach=std::min(.28+1.1*turn,.42*std::min(before.norm(),after.norm()));
        for(double d=reach;d>.09;d*=.5){
          const V2 a=center-d*u,b=center+d*v;
          const double chord=lineCost(a,b);
          if(!std::isfinite(chord)) continue;
          const double old=lineCost(a,center)+lineCost(center,b);
          if(chord>1.035*old+.005) continue;
          result.push_back(a);result.push_back(b);
          cut=true;
          break;
        }
      }
      if(!cut) result.push_back(center);
    }
    result.push_back(route.back());
    return result;
  };

  // Smooth flat, unobstructed bends. Sample the quadratic at short
  // intervals, retaining its incoming and outgoing tangents. The highest
  // curvature occurs at the midpoint of this symmetric construction.
  // Bound the lateral acceleration there, then check every chord with
  // the continuous swept disk before comparing travel time.
  auto curve=[&](const std::vector<V2>& route){
    if(dynamic_cost_ || route.size()<3 || route.size()>18) return;
    std::vector<V2> points{route.front()};
    std::vector<double> caps{0.};
    bool changed=false;
    for(size_t i=1;i+1<route.size();++i){
      const V2 before=route[i]-route[i-1],after=route[i+1]-route[i];
      const V2 u=before.normalized(),v=after.normalized();
      const double turn=(u-v).norm();
      // Cutting less than half an interior edge at each end keeps
      // neighbouring arcs disjoint. End edges have just one bend.
      const double d=std::min({1.15,(i==1?.72:.46)*before.norm(),
                               (i+2==route.size()?.72:.46)*after.norm()});
      constexpr double accel=6.2;
      const double cap=std::sqrt(2.*d*accel*(1.-.25*turn*turn)/std::max(.02,turn));
      if(d<.155 || turn<.14 || turn>1.42 || cap<=.33+.46/turn){
        points.push_back(route[i]);caps.push_back(0.);
        continue;
      }
      const int steps=std::max(4,int(std::ceil(2.*d/.10)));
      const size_t count=points.size();
      for(int j=0;j<=steps;++j){
        const double t=double(j)/steps;
        const V2 x=route[i]+d*(t*t*v-(1.-t)*(1.-t)*u);
        const int idx=world_.cell(x);
        if(world_.excluded(idx) || world_.clearance[idx]<kRadius+.105 ||
           world_.terrain[idx].slope>.045) break;
        points.push_back(x);caps.push_back(cap);
      }
      if(points.size()==count+steps+1) changed=true;
      else {
        points.resize(count);caps.resize(count);
        points.push_back(route[i]);caps.push_back(0.);
      }
    }
    if(!changed) return;
    points.push_back(route.back());caps.push_back(0.);
    assess(points,caps);
  };

  // The bounded pruning window should not introduce an artificial bend
  // on a long clear straight. The shortcut is subject to the full chord
  // and cost checks. Keep the normal pruning for a live obstacle field.
  const auto original=prune(false,145,1.035);
  assess(original);
  if(!cfg_.shortest && original.size()>2){
    assess(rounded(original));
    curve(original);
    for(bool reverse:{false,true}){
      auto path=prune(reverse,196,1.089);
      assess(path);
      assess(rounded(path));
      curve(path);
    }
  }
  if(n>146 && !dynamic_cost_ && lineCost(raw.front(),raw.back())<=cost.back()*1.035+.009){
    if(cfg_.shortest) best_eta=inf;
    assess({raw.front(),raw.back()});
  }
  // Connect a long open floor to a tight lane before or after a portal.
  // Traverse the lane along its axis, bending only on the wider floor.
  // This is an optional candidate, compared under the same travel costs.
  if(lane && !dynamic_cost_ && !cfg_.shortest && cfg_.sweep && n>2){
    const V2 a=staging?raw.back():raw.front(),b=staging?raw.front():raw.back();
    if(auto route=levelLane(a,b,cost.back(),staging)){
      const double previous=best_eta;
      std::vector<double> limits(route->size(),2.58);
      const V2 straight=(*route)[1]-a;
      const double length=straight.norm();
      if(staging) std::reverse(route->begin(),route->end());
      assess(*route,limits,length);
      if(best_eta<previous) *lane=Plan::Lane{(staging?-1.:1.)*straight/length,length,staging};
    }
  }
  return best;
}

std::optional<V2> Planner::yieldPoint(const std::vector<Waypoint>& path,
                                    const std::vector<Track>& tracks,double t) const {
  // A swept reservation alone favours cutting ahead of a crossing car
  // because its *current* position is still blocking the route behind.
  // If the arrival intervals overlap, approach a stop before the conflict
  // and replan on the next scan. Never remove a reserved cell to do this.
  if(tracks.empty() || path.empty()) return {};
  const V2 start=path.front().p,delta=path.back().p-start;
  const double length=delta.norm();
  if(length<1.55 || !spinClear(start)) return {};
  const V2 dir=delta/length,across=normal(dir);
  double advance=length;
  for(const auto& o:tracks){
    if(o.hits<3 || o.surface() || t-o.stamp>.40 || o.parked()) continue;
    const double lateral=o.v.dot(across);
    const double speed=o.v.norm();
    if(std::abs(lateral)<std::max(.48,.80*speed)) continue;
    const V2 r=o.position(t)-start;
    const double arrival=-r.dot(across)/lateral;
    if(arrival<0 || arrival>1.60-(t-o.stamp)) continue;
    const double conflict=(r+arrival*o.v).dot(dir);
    if(conflict<.75 || conflict>std::min(length+.10,3.65)) continue;
    const double guard=o.radius+kRadius+.15;
    if(arrival+guard/std::abs(lateral)<conflict/cfg_.speed ||
       arrival>conflict/1.75+.28) continue;
    auto nearest=std::lower_bound(path.begin(),path.end(),conflict,
                                  [](const Waypoint& p,double d){return p.s<d;});
    // Keep an existing detour that is already going behind.
    if(nearest==path.end() || (nearest->p-start).dot(across)*std::copysign(1.,lateral)<.04)
      continue;
    const double stop=conflict-(guard+.21)*speed/std::abs(lateral);
    if(stop<-.06) continue;
    advance=std::min(advance,std::max(0.,stop));
  }
  if(advance>=length) return {};
  const V2 target=start+advance*dir;
  if(!std::isfinite(lineCost(start,target,turning))) return {};
  return target;
}

// Ignore a distant queue only while choosing a candidate destination.
// Rebuild the full moving reservation before routing to it. An occupied
// final metre can change every scan; only the next safe leg is executed.
Plan Planner::busyApproach(const V2& p,const V2& goal,const std::vector<Track>& tracks,
                           double t,int avoid,double yaw,double target_yaw,double elapsed){
  const int start=world_.cell(p),finish=world_.cell(goal);
  if(!cfg_.field_grade || world_.mode!="adapted" || (p-goal).norm()<1.52 ||
     !standable(start) || !standable(finish) || world_.terrain[finish].slope>.05 ||
     std::none_of(tracks.begin(),tracks.end(),[&](const Track& o){
       return o.id>0 && o.hits>=3 && t>=o.stamp && t-o.stamp<=o.lifetime() &&
              (goal-o.position(t)).norm()<o.radius+1.25;
     })) return {};
  const auto desired=plan(p,goal,{},t,avoid,yaw,target_yaw,elapsed);
  obstacles(p,goal,tracks,t);
  if(!desired.valid() || desired.departure || desired.approach || !open(start)) return {};
  if(desired.crossing){
    // The exit pad is the first mandatory stop. All of the approach,
    // the portal itself and the far pad must pass the normal search
    // with live reservations. Replan from the measured exit pose.
    const auto& link=*desired.crossing;
    const int exit=world_.cell(link.exit);
    if(link.upright() || !open(exit) || extra_[exit]>0. ||
       region_[exit]!=region_[finish] || (link.exit-goal).norm()<1.80) return {};
    obstacles(p,link.exit,tracks,t,goal);
    auto leg=search(p,link.exit,tracks,t,avoid,yaw,link.heading(),elapsed);
    if(!leg.valid() || leg.approach || leg.departure || !leg.crossing ||
       (leg.crossing->entry-link.entry).norm()>.05) return {};
    leg.estimate=std::max(desired.estimate,leg.estimate+(link.exit-goal).norm()/cfg_.speed);
    return leg;
  }
  if(open(finish) || region_[start]!=region_[finish]) return {};
  // On this floor prefer a short final approach around a reserved car.
  // A temporary waiting point can never complete the requested action.
  const V2 toward=(p-goal).normalized();
  V2 stop=goal;
  double best=inf;
  for(double radius:{.65,.90,1.15,1.35,1.65,1.95,2.25}){
    if(radius>(p-goal).norm()-.65) break;
    for(int k=-15;k<=15;++k){
      const V2 q=goal+radius*(std::cos(.20*k)*toward+std::sin(.20*k)*normal(toward));
      const int j=world_.cell(q);
      if(!open(j) || region_[j]!=region_[finish] || world_.terrain[j].slope>.04 ||
         std::abs(world_.terrain[j].z-world_.terrain[finish].z)>.045 ||
         world_.clearance[j]<kRadius+.11 || extra_[j]>.15 || !pivotClear(q)) continue;
      const double cost=(p-q).norm()+2.35*radius+extra_[j]+.035*std::abs(k);
      if(cost<best){best=cost;stop=q;}
    }
  }
  if(!std::isfinite(best)) return {};
  obstacles(p,stop,tracks,t,goal);
  auto route=search(p,stop,tracks,t,avoid,yaw,target_yaw,elapsed);
  if(!route.valid() || route.departure || route.approach || route.crossing) return {};
  route.yielding=true;
  route.lane.reset();
  return route;
}

Plan Planner::crossingStep(const V2& p,const V2& end,const V2& goal,
                           const std::vector<Track>& tracks,double t){
  // This manoeuvre is defined by a single measured, level chord.
  // A lower-cost bend around the vehicle can change which side of the
  // lane the stop is on. Recompute all hard reservations and the speed
  // profile for that exact chord, including any imminent right of way.
  if(!cfg_.field_grade || !CrossingQueue::conflict(tracks,p,end,t) ||
     !p.allFinite() || !end.allFinite() ||
     !goal.allFinite() || !std::isfinite(t) || (end-p).norm()>3.10) return {};
  obstacles(p,end,tracks,t,goal);
  if(!spinSegment(p,end)) return {};
  Plan leg;
  leg.points=smooth({p,end});
  if(!leg.valid() || yieldPoint(leg.points,tracks,t)) return {};
  leg.yielding=true;
  return leg;
}

V2 Plan::bearing(const V2& p,size_t cursor) const {
  if(cursor>=points.size()) return V2::Zero();
  while(cursor+1<points.size() && (points[cursor].p-p).squaredNorm()<.85*.85) ++cursor;
  const V2 step=points[cursor].p-p;
  if(step.norm()>.20) return step.normalized();
  return crossing?crossing->dir():V2::Zero();
}

void RouteMemory::crossed(const Passage& link,double t){
  if(link.upright()) return;
  for(auto& v:visits) if(v.gate==link.gate){
    v={link.gate,v.count+1,link.dir(),t};
    return;
  }
  visits.push_back({link.gate,1,link.dir(),t});
}

double RouteMemory::reverseCost(const Passage& link,double t) const {
  for(const auto& v:visits)
    if(v.gate==link.gate && link.dir().dot(v.direction)<-.5 && t>=v.time)
      return std::min(12.,4.+2.*v.count)*std::clamp(1.-(t-v.time)/24.,0.,1.);
  return 0.;
}

void RouteMemory::observe(double cost,double t){
  if(best<0. || cost<best-.45){
    best=cost;
    improved=t;
    turns=0;
  }
}

void RouteMemory::turned(double t){
  if(last_turn<0. || t-last_turn>8.) turns=0;
  if(last_turn<0. || t-last_turn>.45){++turns;last_turn=t;}
}

void Planner::stabilize(Plan& next,const Plan* previous,size_t cursor,RouteMemory& memory,
                        RouteDecision& d,const V2& p,const V2& goal,
                        const std::vector<Track>& tracks,double t,int avoid,int excluded,
                        double yaw,double goal_yaw,double elapsed){
  d={};
  d.tracks=int(tracks.size());
  d.candidate=next.firstGate();
  d.live=next.valid()?next.estimate:-1.;
  const V2 heading=next.bearing(p);
  if(previous){
    d.old_gate=previous->firstGate();
    d.old_cost=previous->estimate;
    d.reversal=heading.dot(previous->bearing(p,cursor))<-.45;
  }
  if(cfg_.shortest || !cfg_.sweep || world_.mode!="adapted" ||
     next.departure || next.approach || next.yielding ||
     (next.crossing && next.crossing->upright()) ||
     (!next.valid() && next.error!="NO_CONNECTION" && next.error!="GOAL_OCCUPIED") ||
     (goal-p).norm()<1.5) return;
  if(next.crossing) d.penalty=memory.reverseCost(*next.crossing,t);
  if(tracks.empty() && excluded==avoid && d.penalty==0.) return;
  // Compare like-for-like chords on the current grid. Never infer the old
  // remaining cost by subtracting travelled distance from a past A* score.
  // Only a complete, freely rotatable ground route can be retained.
  if(previous && next.valid() && !next.crossing && !previous->crossing &&
     !previous->yielding && !previous->approach && !previous->departure &&
     !previous->lane && !previous->parked && !previous->around_lane &&
     cursor<previous->points.size() && (previous->points[cursor].p-p).norm()<.24 &&
     (previous->points.back().p-goal).norm()<.01 &&
     heading.dot(previous->bearing(p,cursor))<.50){
    auto price=[&](const Plan& route,size_t start,std::vector<V2>* path){
      V2 a=p;
      double cost=0.;
      for(size_t i=start;i<route.points.size();++i){
        const auto& b=route.points[i].p;
        if((a-b).norm()<.10 && i+1<route.points.size()) continue;
        cost+=lineCost(a,b,turning);
        if(!std::isfinite(cost)) break;
        if(path) path->push_back(b);
        a=b;
      }
      return cost;
    };
    std::vector<V2> path{p};
    const double old=price(*previous,cursor,&path);
    if(std::isfinite(old) && path.size()>1){
      d.remaining=old;
      const double fresh=price(next,0,nullptr);
      if(std::isfinite(fresh) && old<fresh+(d.reversal?.85:.40)){
        auto checked=smooth(path);
        if(!checked.empty() && !yieldPoint(checked,tracks,t)){
          next.points=std::move(checked);
          next.estimate=old;
          next.lane.reset();
          d.reason="retain";
          return;
        }
      }
    }
  }
  if(next.valid() && !next.crossing && !d.reversal && d.live<4.) return;

  // A return trip has a bounded switching cost, even when it is the
  // static shortest path. Only one exclusion is supported by the search.
  if(d.penalty>0. && excluded<0){
    auto alt=plan(p,goal,tracks,t,d.candidate,yaw,goal_yaw,elapsed);
    const double other=alt.crossing?memory.reverseCost(*alt.crossing,t):0.;
    if(alt.valid() && alt.estimate+other<d.live+d.penalty){
      next=std::move(alt);d.reason="alternate";return;
    }
  }

  // A second search supplies a price and candidate stops only. The failed
  // gate stays excluded, but a just-cleared gate must not inflate this price.
  const auto reference=plan(p,goal,{},t,avoid,yaw,goal_yaw,elapsed);
  obstacles(p,goal,tracks,t);
  if(!reference.valid() || reference.approach || reference.departure ||
     (reference.crossing && reference.crossing->upright())) return;
  d.base=reference.estimate;
  d.reference=reference.firstGate();
  memory.observe(d.base,t);
  d.idle=t-memory.improved;

  // Compare the price of a topology change against waiting for another
  // exposure. The timeout is anchored to meaningful improvement, never to
  // the new observation, the identity of a track or the last WAIT transition.
  const bool switches=d.candidate!=d.reference;
  const bool back=heading.dot(reference.bearing(p))<-.35;
  const bool loop=memory.turns>=2 && t-memory.last_turn<8.;
  const double turn=(d.reversal || back)?.85:0.;
  const double excess=d.live-d.base+d.penalty+turn;
  if(!switches && next.valid() && !back && !d.reversal && !loop) return;
  // A local bend on the way to the same required portal does not justify
  // marching back toward an occupied static chord. Keep the freshly
  // planned bypass unless it costs more than another mechanism cycle.
  if(!switches && d.candidate>=0 && d.penalty==0. && !loop &&
     d.live-d.base<cfg_.handshake_cost) return;

  // Estimate when a moving disk leaves each affected point along the
  // reference, relative to the earliest arrival there. This is a price
  // signal only. The search and the braking rollout keep the entire mask.
  for(const auto& o:tracks){
    if(o.surface() || o.unseen || o.hits<3 || t<o.stamp || t-o.stamp>.45 ||
       o.v.squaredNorm()<.04) continue;
    const double radius=o.radius+kRadius+.11;
    const V2 center=o.position(t);
    for(const auto& q:reference.points){
      const double arrival=q.s/cfg_.speed;
      const double horizon=1.45-(t-o.stamp);
      if(arrival>horizon) break;
      const V2 delta=q.p-center;
      const double speed2=o.v.squaredNorm();
      const double closest=delta.dot(o.v)/speed2;
      const double chord2=radius*radius-(delta-closest*o.v).squaredNorm();
      if(chord2<=0.) continue;
      const double half=std::sqrt(chord2/speed2);
      if(closest-half>horizon || closest+half<0.) continue;
      const double delay=std::max(0.,std::min(horizon,closest+half)-arrival);
      if(delay>d.conflict){d.conflict=delay;d.blocker=o.id;}
    }
  }
  const double wait_cost=d.conflict+(switches?.85:1.5);
  if(next.valid() && excess<wait_cost) return;
  const double saving=next.valid()?excess:6.;
  // Reserve time for the live alternative before the unchanged task limit.
  d.budget=std::min(std::clamp(.70*saving+(loop?2.:0.),1.,14.),
                    std::max(0.,72.-(elapsed-d.idle)-std::max(0.,d.live)));
  if(d.idle>=d.budget){d.reason="release";return;}

  // A reservation behind a required portal must not send us to a distant
  // entrance. Recheck both pads, the throat and the approach with the
  // original goal's head-on reservations still active.
  if(reference.crossing && d.reference!=excluded && d.reference!=d.candidate){
    const auto& link=*reference.crossing;
    const int exit=world_.cell(link.exit);
    if(open(exit) && extra_[exit]==0. && (goal-link.exit).norm()>1.8){
      auto leg=search(p,link.exit,tracks,t,excluded,yaw,link.heading(),elapsed);
      if(leg.valid() && !leg.approach && !leg.departure && leg.crossing &&
         (leg.crossing->entry-link.entry).norm()<.05 && leg.estimate<=d.base+1.){
        leg.estimate=std::max(leg.estimate,d.base);
        next=std::move(leg);d.reason="gate_leg";return;
      }
    }
  }
  // Find a stopping point on the near side. Do not drive a stale path,
  // skip a reserved cell, or use a partial approach to authorize folding.
  // Leave the ordinary WAIT controller in charge of local escape if no
  // verified forward step remains.
  const auto& w=world_;
  std::optional<V2> stop;
  for(const auto& q:reference.points){
    if(q.s>3.2) break;
    const int i=w.cell(q.p);
    if(!open(i) || !spinSegment(p,q.p)) break;
    if(q.s<.65 || extra_[i]>.12 || w.clearance[i]<kRadius+.10 ||
       w.terrain[i].slope>.055 || (goal-q.p).norm()<.6 ||
       (reference.crossing && (reference.crossing->entry-q.p).norm()<.65)) continue;
    stop=q.p;
  }
  if(stop){
    auto leg=search(p,*stop,tracks,t,excluded,yaw,yaw,elapsed);
    if(leg.valid() && !leg.crossing && !leg.approach && !leg.departure &&
       leg.points.back().s<=1.35*(*stop-p).norm()+.10){
      leg.yielding=true;
      leg.lane.reset();
      leg.estimate=d.base;
      next=std::move(leg);d.reason="stage";return;
    }
  }
  if(next.valid()){
    next={};
    next.error="NO_CONNECTION";
    d.reason="wait";
  }
}

bool ReversingLane::separates(const V2& from,const V2& goal,double t) const {
  const double length=(b-a).norm();
  if(!(stamp>=0. && t>=stamp && t-stamp<=Track::return_time &&
       length>=.82 && length<=2.35) || !from.allFinite() || !goal.allFinite()) return false;
  const V2 axis=(b-a)/length,n=normal(axis),mid=.5*(a+b);
  const double across=n.dot(goal-mid),start=std::copysign(1.,across)*n.dot(from-mid);
  // The near-goal and shared-lane cases still belong to the ordinary
  // crossing and parking logic. Release as soon as we are across.
  return std::abs(across)>=1.55 && std::abs(across)<=3.25 && start<=.05 && start>=-4.85 &&
         std::abs(axis.dot(goal-mid))<.5*length+.36 &&
         std::abs(axis.dot(from-mid))<.5*length+2.65;
}

Plan Planner::plan(const V2& start_pose,const V2& destination,const std::vector<Track>& tracks,double t,
                   int avoid_gate,double start_yaw,double goal_yaw,double elapsed_s,
                   const ReversingLane* lane) {
  obstacles(start_pose,destination,tracks,t);
  const auto route=[&]{return search(start_pose,destination,tracks,t,avoid_gate,start_yaw,goal_yaw,elapsed_s);};
  auto ordinary=route();
  if(!lane || !cfg_.field_grade || !cfg_.prefer_level || cfg_.shortest || !cfg_.sweep ||
     !ordinary.valid() || ordinary.crossing || ordinary.approach || ordinary.departure ||
     !lane->separates(start_pose,destination,t)) return ordinary;
  const auto& w=world_;
  const int start=w.cell(start_pose);
  if(start<0 || w.cell(lane->a)<0 || w.cell(lane->b)<0) return ordinary;
  const auto level=[&](const V2& point){
    const int i=w.cell(point);
    return i>=0 && w.terrain[i].slope<.075 && std::abs(w.terrain[i].z-w.terrain[start].z)<.032;
  };
  if(!level(start_pose) || !level(destination) || !level(lane->a) || !level(lane->b)) return ordinary;
  // Resolve an oscillating route choice using a finite cost per metre
  // close to the measured span. Keep every negative cell blocked, the
  // full live vehicle cost, and the normal temporal yielding check.
  const V2 span=lane->b-lane->a;
  const double inv=1./span.squaredNorm();
  constexpr double outer=kRadius+.48+.42;
  const V2 border=V2::Constant(outer);
  const V2 first=(lane->a.cwiseMin(lane->b)-border-w.origin)/w.res;
  const V2 last=(lane->a.cwiseMax(lane->b)+border-w.origin)/w.res;
  dynamic_cost_=true;
  for(int y=std::max(0,int(first.y()));y<=std::min(w.h-1,int(last.y()));++y)
    for(int x=std::max(0,int(first.x()));x<=std::min(w.w-1,int(last.x()));++x){
      const int i=x+y*w.w;
      if(extra_[i]<0) continue;
      const V2 d=w.center(i)-lane->a;
      const double gap=(d-std::clamp(d.dot(span)*inv,0.,1.)*span).norm();
      extra_[i]=std::max(extra_[i],float(std::min(1.05,(outer-gap)*3.7)));
    }
  auto around=route();
  obstacles(start_pose,destination,tracks,t);
  if(!around.valid() || around.crossing || around.approach || around.departure || around.yielding ||
     around.estimate>ordinary.estimate+2.10 ||
     !std::all_of(around.points.begin(),around.points.end(),[&](const auto& a){return level(a.p);}))
    return ordinary;
  around.around_lane=true;
  around.expanded+=ordinary.expanded;
  return around;
}

Plan Planner::search(const V2& start_pose,const V2& destination,const std::vector<Track>& tracks,double t,
                     int avoid_gate,double start_yaw,double goal_yaw,double elapsed_s) {
  Plan result;
  const auto& w=world_;
  if(needsDock(start_pose,start_yaw)){
    result.departure=dockPivot(start_pose,start_yaw);
    if(!result.departure){result.error="NO_DEPARTURE";return result;}
  }
  if(needsDock(destination,goal_yaw)){
    result.approach=dockPivot(destination,goal_yaw);
    if(!result.approach){result.error="NO_APPROACH";return result;}
  }
  const V2 from=result.departure.value_or(start_pose);
  const V2 to=result.approach.value_or(destination);
  int start=connect(from,true),goal=connect(to,false);
  if(start<0 || goal<0) {result.error=start<0?"START_OCCUPIED":"GOAL_OCCUPIED";return result;}
  const Bounds lower(w,cfg_,links_,region_,regions_,entrances_,goal,avoid_gate,rank_,walks_);
  const double bound=lower.estimate(start);
  if(!std::isfinite(bound)){
    result.error="NO_CONNECTION";
    result.disconnected=cfg_.field_grade && w.mode=="adapted" && avoid_gate<0 &&
        tracks.empty() && !result.departure && !result.approach &&
        start==w.cell(start_pose) && goal==w.cell(destination) &&
        region_[start]>0 && region_[goal]>0 && region_[start]!=region_[goal];
    return result;
  }
  // Keep the local preference for a flat passage after a replan. Spend
  // additional time avoiding a down/up pair only on a short trip. A
  // second crossing must not start a fresh detour allowance. The cached
  // walk costs already include the base grade price, so these nonnegative
  // additions preserve the lower bound. Neither changes the timing model.
  grade_boost_=0.;
  double passage_boost=0.;
  if(region_[start]!=region_[goal] && cfg_.prefer_level && !cfg_.shortest){
    const double local=std::clamp((21.-bound)/4.,0.,1.);
    const double remaining=20.-bound-std::max(0.,elapsed_s);
    const double trip=2.5*std::clamp(remaining/4.,0.,1.);
    // Two isolated platforms can be at the same elevation. The route
    // may have to leave that layer, but a level tunnel can halve the
    // drop and return climb. Fade the extra preference across a noisy
    // height boundary and charge it to the same remaining trip budget.
    const double dz=std::abs(w.terrain[start].z-w.terrain[goal].z);
    const double same_layer=std::clamp((.060-dz)/.035,0.,1.);
    const double level_trip=4.*std::clamp(remaining/5.,0.,1.);
    // A rough survey can contain small height steps. Repricing all grid
    // edges for a second time can turn those into a detour even with
    // exactly the same gate. Apply the trip allowance to the crossing.
    grade_boost_=local;
    passage_boost=std::lerp(std::max(local,trip),std::max({local,trip,level_trip}),same_layer);
  }
  // An unobstructed chord entirely at cruise speed attains the planar
  // lower bound. Check the whole turning envelope, including chords much
  // shorter than a grid cell. Never bypass reservations or a docking move.
  if(tracks.empty() && !cfg_.shortest && !result.departure && !result.approach &&
     start==w.cell(from) && goal==w.cell(to) && region_[start]==region_[goal]){
    const double length=(to-from).norm();
    if(length>.15 && w.clear(from)>.68 && w.clear(to)>.68){
      const double cost=lineCost(from,to,turning);
      if(cost<=length/cfg_.speed+1.e-6){
        result.estimate=cost;
        result.points=smooth({from,to});
        return result;
      }
    }
  }
  std::fill(dist_.begin(),dist_.end(),inf);
  struct Node{
    int i;float g,f;
    bool operator<(const Node& b) const {return f==b.f ? g<b.g : f>b.f;}
  };
  std::priority_queue<Node> frontier;
  dist_[start]=0;
  frontier.push({start,0,0});
  auto relax=[&](int i,int j,float edge,int link){
    const float g=dist_[i]+edge;
    if(g>=dist_[j]) return;
    const double h=lower.estimate(j);
    if(!std::isfinite(h)) return;
    parent_[j]=i; dist_[j]=g; jump_[j]=link;
    frontier.push({j,g,g+float(h)});
  };
  while(!frontier.empty()){
    const auto node=frontier.top(); frontier.pop();
    const int i=node.i;
    if(node.g>dist_[i]) continue;
    ++result.expanded;
    if(i==goal) break;
    neighbours<true>(i,[&](int j,float cost){relax(i,j,cost,-1);});
    const int id=portal_[i];
    if(id<0) continue;
    const auto& link=links_[id];
    if(!link.upright() && link.gate==avoid_gate) continue;
    // A fixed chassis cannot turn into diagonal gaps or narrow portals.
    if(cfg_.fixed_fold && (link.upright() ||
       axialSupport(start_yaw-link.heading())+.015>=.5*w.gates[link.gate].width)) continue;
    const int j=w.cell(link.exit);
    if(!open(j)) continue;
    double length=(link.exit-link.entry).norm();
    bool clear=true;
    for(double d=0;d<length;d+=.04){
      int a=w.cell(link.entry+d*link.dir());
      if(a<0 || extra_[a]<0) {clear=false;break;}
    }
    if(!clear) continue;
    double boost=passage_boost;
    if(boost>grade_boost_ && link.grade_cost>0.){
      const double necessary=link.requiredGrade(w.terrain[start].z,w.terrain[i].z,
                                                w.terrain[j].z,w.terrain[goal].z);
      boost=std::lerp(boost,double(grade_boost_),necessary);
    }
    relax(i,j,cfg_.shortest?length:link.cost(cfg_.handshake_cost,boost),id);
  }
  if(!std::isfinite(dist_[goal])){result.error="NO_CONNECTION";return result;}
  result.estimate=dist_[goal];
  std::vector<V2> raw{to};
  for(int i=goal;i!=start;i=parent_[i]){
    if(jump_[i]>=0){
      result.crossing=links_[jump_[i]];
      raw.assign(1,result.crossing->entry);
    } else if((raw.back()-w.center(i)).squaredNorm()>1e-14) raw.push_back(w.center(i));
  }
  if((raw.back()-w.center(start)).squaredNorm()>1e-14) raw.push_back(w.center(start));
  if(raw.size()==1 || (raw.back()-from).squaredNorm()>1e-14) raw.push_back(from);
  std::reverse(raw.begin(),raw.end());
  result.points=smooth(raw,result.crossing.has_value(),
                       result.departure || result.approach?nullptr:&result.lane);
  if(auto wait=yieldPoint(result.points,tracks,t)){
    result.points=smooth({from,*wait});
    result.yielding=true;
  }
  return result;
}
}  // namespace sentry
