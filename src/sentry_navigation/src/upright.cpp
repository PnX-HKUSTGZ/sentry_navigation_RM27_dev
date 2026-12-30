#include "sentry/planner.hpp"
#include <numeric>

namespace sentry {
namespace {
// A low roof, a cliff and a missing cell are equally unsuitable here.
// These links are only for straight, level, upright travel.
bool obstacle(const World& w,int i,double floor){
  if(w.excluded(i)) return true;
  const auto& c=w.terrain[i];
  return c.headroom<kUpright+.015 || std::abs(c.z-floor)>.025;
}

bool levelContact(const World& w,int k,double floor){
  // The smoothed gradient can include the far side of a wall. Only
  // discard it at that boundary when the actual heights across the
  // entire four-neighbour stencil independently certify level support.
  const auto& cell=w.terrain[k];
  if(cell.slope<=.085) return true;
  if(cell.slope>.16 || std::abs(cell.z-floor)>.005) return false;
  double low=cell.z,high=cell.z;
  int walls=0;
  for(int delta:{-1,1,-w.w,w.w}){
    const int i=k+delta;
    if(i<0 || i>=w.w*w.h || std::abs(i%w.w-k%w.w)>1) return false;
    const double z=w.terrain[i].z;
    if(!std::isfinite(z)) return false;
    low=std::min(low,z);high=std::max(high,z);
    walls+=w.excluded(i);
  }
  return walls==1 && high-low<=.085*w.res;
}

double turnMargin(const World& w,const V2& point){
  const int i=w.cell(point);
  if(i<0) return -1.;
  const int n=std::ceil((kRadius+.10)/w.res)+1;
  double gap=.10;
  for(int y=-n;y<=n;++y) for(int x=-n;x<=n;++x){
    const int j=w.index(i%w.w+x,i/w.w+y);
    const bool blocked=obstacle(w,j,w.terrain[i].z);
    if(!blocked && w.terrain[j].slope<=.085) continue;
    const V2 c=w.center(i)+w.res*V2(x,y);
    const V2 d=((c-point).cwiseAbs().array()-.5*w.res).max(0.);
    // Grade applies to wheel contact, not to overhanging corners.
    // Derivatives close to a wall include heights behind that wall.
    const double radius=blocked?kRadius:.218*std::sqrt(2.)+.015;
    gap=std::min(gap,d.norm()-radius);
    if(gap<.018) return gap;
  }
  return gap;
}
}  // namespace

// Lower bound on clearance over the entire translation, without sampling
// along the line. The translating body is contained in both a swept square
// and a swept disk. Each separating axis gives a valid lower bound. Use
// the better bound per obstacle, then the worst obstacle along the route.
double Planner::uprightMargin(const V2& entry,const V2& exit) const {
  const auto& w=world_;
  const int i=w.cell(entry),j=w.cell(exit);
  const double length=(exit-entry).norm();
  if(i<0 || j<0 || !(length>0.)) return -1.;
  const V2 axis=(exit-entry)/length;
  const double half_diagonal=.5*w.res*std::sqrt(2.);
  const double projection=.5*w.res*axis.cwiseAbs().sum();
  for(const auto& g:w.gates){
    // Exclude the whole wall/roof reservation, even if the drawing
    // contains a hole in its headroom samples.
    const double s=std::clamp((g.center-entry).dot(axis),0.,length);
    const double r=std::hypot(.5*g.width,std::max(g.extent(-1.),g.extent(1.)));
    if((entry+s*axis-g.center).norm()<r+kRadius+.10) return -1.;
  }
  const int pad=std::ceil((kRadius+.10+half_diagonal)/w.res);
  double margin=.10;
  for(int y=std::min(i/w.w,j/w.w)-pad;y<=std::max(i/w.w,j/w.w)+pad;++y)
    for(int x=std::min(i%w.w,j%w.w)-pad;x<=std::max(i%w.w,j%w.w)+pad;++x){
      const int k=w.index(x,y);
      const bool blocked=obstacle(w,k,w.terrain[i].z);
      if(!blocked && w.terrain[k].slope<=.085) continue;
      const V2 d=w.origin+w.res*V2(x+.5,y+.5)-entry;
      const double s=d.dot(axis),along=std::max({0.,-s,s-length});
      const double side=std::abs(d.dot(normal(axis)));
      const double square=std::max(along,side)-projection-(blocked?kHalfWidth:.218+.015);
      const double disk=std::hypot(along,side)-half_diagonal-kRadius;
      margin=std::min(margin,std::max(square,disk));
      if(margin<=0.) return margin;
    }
  return margin;
}

std::optional<V2> Planner::bayLanding(const V2& p) const {
  const auto& w=world_;
  int k=w.cell(p);
  if(!standable(k)) return {};
  for(const auto& edge:links_){
    if(!edge.upright() || (edge.entry-p).squaredNorm()>.72*.72) continue;
    int i=w.cell(edge.entry);
    // A landing planned with the continuous swept disk may be the
    // only pivot in its component. Retain it for departure as well as
    // arrival, even if another turning point could be found nearby.
    if(region_[i]==region_[k] && w.clearance[i]<kRadius+.055) return edge.entry;
  }
  return {};
}

namespace {
bool onApproach(const Passage& edge,const V2& p) {
  const V2 along=edge.dir();
  const V2 offset=p-edge.entry;
  return offset.dot(along)>=-.025 && (p-edge.exit).dot(along)<=.025 &&
         std::abs(offset.dot(normal(along)))<=.10;
}
}  // namespace

std::optional<V2> Planner::gapLanding(const V2& p) const {
  const auto& w=world_;
  const int i=w.cell(p);
  if(w.excluded(i)) return {};
  for(const auto& edge:links_){
    if(!edge.upright() || (edge.entry-p).squaredNorm()>.72*.72 || !onApproach(edge,p)) continue;
    const int side=region_[w.cell(edge.entry)];
    if(standable(i)){
      if(region_[i]==side) return edge.entry;
      continue;
    }
    // The endpoint of an oriented translation can move just over an
    // axial grid seam. It must border the SAME approach, never the
    // other component. This does not add any cells to the A* graph.
    bool near=false,opposite=false;
    for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y){
      const int j=w.index(i%w.w+x,i/w.w+y);
      if(!standable(j)) continue;
      const V2 d=((p-w.center(j)).cwiseAbs().array()-.5*w.res).max(0.);
      if(d.norm()>.035) continue;
      if(region_[j]==side) near=true;
      else opposite=true;
    }
    if(near && !opposite) return edge.entry;
  }
  return {};
}

bool Planner::dockingPose(const V2& p,double yaw) const {
  if(standable(p)) return poseClear(p,yaw);
  return gapLanding(p) && dockMargin(p,p,yaw,false)>=.001;
}

V2 Planner::gapStop(const V2& request,const V2& pivot,double yaw) const {
  const auto& w=world_;
  const int i=w.cell(request);
  const auto room=[&](const V2& q,double reserve,double pad){
    const double into=dockMargin(pivot,q,yaw,false,pad);
    return into<reserve?into:std::min(into,dockMargin(q,pivot,yaw,false,pad));
  };
  // First look for a little extra tyre and wall clearance so the
  // measured stop remains a valid departure after a new registration.
  std::optional<V2> supported;
  double supported_margin=.005;
  for(double pad:{.009,0.}){
    const double reserve=pad>0.?.016:.011;
    if(room(request,reserve,pad)>=reserve) return request;
    for(double radius:{.006,.009,.012,.015,.018,.021,.0239}){
      double best=reserve;
      std::optional<V2> candidate;
      const auto consider=[&](const V2& q){
        if(gapLanding(q)!=pivot || !dockingPose(q,yaw)) return;
        const double gap=room(q,reserve,pad);
        if(gap>=best){best=gap;candidate=q;}
        // In a thin diagonal pocket the stationary pose can fit while
        // a wheel crosses the edge of a grade on the way in. Save a
        // reciprocal chord with extra tyre padding and wall clearance
        // for that case only. Prefer the normal reserves on every ring.
        if(pad==0. && gap>supported_margin && !candidate){
          const double margin=room(q,supported_margin,.0015);
          if(margin>supported_margin){
            supported_margin=margin;
            supported=q;
          }
        }
      };
      const V2 cell=w.center(i);
      const double inset=w.res*.5-.001;
      for(int j=0;j<96;++j){
        const double angle=j*kPi/48.;
        const V2 q=request+radius*V2(std::cos(angle),std::sin(angle));
        consider(q);
        if(w.cell(q)!=i){
          const V2 edge=cell+(q-cell).cwiseMax(-inset).cwiseMin(inset);
          if((edge-request).norm()<=radius) consider(edge);
        }
      }
      if(candidate) return *candidate;
    }
  }
  // Do not move a reachable endpoint for a marginal gain. Both the
  // static arrival and departure must still pass the normal 1 mm test.
  if(supported && room(request,.001,0.)<.001) return *supported;
  return request;
}

bool Planner::needsDock(const V2& p,double yaw) const {
  return (!poseClear(p,0.) || (!pivotClear(p) && gapLanding(p))) && dockingPose(p,yaw);
}

bool wheelContact(const V2& tile,double resolution,const V2& step,double yaw){
  // Frozen wheel cylinders have radial axles of length 65 mm, radius
  // 80 mm. At the level-ground cutoff the contact can move 7 mm in the
  // rolling direction. Add 15 mm in both directions. This test applies
  // to slope only, never to headroom, ledges, walls or moving objects.
  const Eigen::Rotation2Dd rotation(yaw);
  for(double x:{-.218,.218}) for(double y:{-.218,.218}){
    const V2 centre=rotation*V2(x,y);
    const V2 u=centre.normalized(),v=normal(u);
    const V2 d=tile-centre;
    const auto separated=[&](const V2& n){
      const double size=.5*resolution*n.cwiseAbs().sum()+
                        .0475*std::abs(n.dot(u))+.022*std::abs(n.dot(v));
      const double first=n.dot(d),last=n.dot(d-step);
      return std::min(first,last)>size || std::max(first,last)<-size;
    };
    // The tyre patch swept along a segment adds just one pair of
    // parallel edges. No sampling along the motion is necessary.
    if(!separated(V2::UnitX()) && !separated(V2::UnitY()) &&
       !separated(u) && !separated(v) && !separated(normal(step))) return true;
  }
  return false;
}

// A cell centre can be unsafe even though a sliver of the cell belongs
// to a certified diagonal passage. Only for parking on such a landing,
// bound the full, fixed-yaw sweep directly against the terrain. For any
// separating axis the minimum gap to a stationary tile occurs at one of
// the endpoints. A positive bound certifies every intermediate position.
double Planner::dockMargin(const V2& a,const V2& b,double yaw,bool dynamic,double wheel_pad) const {
  const auto& w=world_;
  const int i=w.cell(a),j=w.cell(b);
  if(!std::isfinite(yaw) || i<0 || j<0 || (a-b).squaredNorm()>.72*.72 ||
     w.excluded(i) || w.excluded(j)) return -1.;
  if(std::none_of(links_.begin(),links_.end(),[&](const Passage& link){
       if(!link.upright()) return false;
       const int side=region_[w.cell(link.entry)];
       const auto sameSide=[&](const V2& p,int k){
         if((p-link.entry).squaredNorm()>.72*.72 || !onApproach(link,p)) return false;
         if(standable(k)) return region_[k]==side;
         // An oriented endpoint belongs to its own landing. Testing
         // the reverse edge must not turn it into a shortcut across
         // the gap. Interior sweep samples need no separate landing.
         const auto entry=gapLanding(p);
         return !entry || *entry==link.entry;
       };
       return sameSide(a,i) && sameSide(b,j);
     })) return -1.;
  for(const auto& gate:w.gates) {
    const double keep=std::hypot(.5*gate.width,std::max(gate.extent(1.),gate.extent(-1.)));
    if((gate.center-a).norm()<keep+kRadius+.10+(a-b).norm()) return -1.;
  }
  struct Axis { V2 n; double extent; };
  std::array<Axis,10+8*kSupportKnots.size()> axes;
  size_t count=0;
  auto add=[&](double angle){
    const V2 n(std::cos(angle),std::sin(angle));
    axes[count++]={n,axialSupport(yaw-angle)+.5*w.res*n.cwiseAbs().sum()};
  };
  for(int k=0;k<8;++k) add(k*kPi/4);
  for(const auto& knot:kSupportKnots) for(double sign:{-1.,1.})
    for(int k=0;k<4;++k) add(yaw+sign*std::atan(knot[0])+k*kPi/2);
  const V2 line=b-a;
  if(line.squaredNorm()>1e-12){
    const double direction=std::atan2(line.y(),line.x());
    add(direction-kPi/2);add(direction+kPi/2);
  }
  const int radius=int(std::ceil((kRadius+.10)/w.res))+1;
  const double tile_radius=w.res/std::sqrt(2.);
  double margin=.10;
  for(int y=std::min(i/w.w,j/w.w)-radius;y<=std::max(i/w.w,j/w.w)+radius;++y)
    for(int x=std::min(i%w.w,j%w.w)-radius;x<=std::max(i%w.w,j%w.w)+radius;++x){
      const int k=w.index(x,y);
      const V2 r=w.origin+w.res*V2(x+.5,y+.5)-a;
      const double u=std::clamp(r.dot(line)/std::max(1.e-14,line.squaredNorm()),0.,1.);
      const double distance=(r-u*line).norm()-tile_radius;
      if(distance>kRadius+margin) continue;
      if(dynamic && distance<=0. && (k<0 || extra_[k]<0.)) return -1.;
      if(!obstacle(w,k,w.terrain[i].z)){
        if(distance<.365+1.415*wheel_pad && !levelContact(w,k,w.terrain[i].z) &&
           wheelContact(r,w.res+2.*wheel_pad,line,yaw)) return -1.;
        continue;
      }
      double separation=distance-kRadius;
      for(size_t h=0;h<count && separation<margin;++h){
        const auto& [n,extent]=axes[h];
        separation=std::max(separation,std::min(n.dot(r),n.dot(r-line))-extent);
      }
      margin=std::min(margin,separation);
      if(margin<.001) return margin;
    }
  return margin;
}

bool Planner::dockClear(const V2& a,const V2& b,double yaw) const {
  return fixedHeading(a,b,yaw) || dockMargin(a,b,yaw,true)>=.001;
}

bool ParkedApproach::stationaryHold(const std::vector<Track>& tracks,double t) const {
  // Only the final zero-command dwell may outlast a motion certificate.
  // Reject new obstacles, a departure indication or an expired identity.
  if(tracks.size()!=1) return false;
  const Track& o=tracks.front();
  return id>0 && o.id==id && o.shapeKnown() && !o.unseen && o.box.observations>=5 &&
         o.hits>=8 && o.brake_hint.norm()<=.20 && t-o.stamp>1.65 && t-o.stamp<=o.lifetime();
}

double ParkedApproach::margin(const Track& o,const V2& p,double t) const {
  if(id<=0 || o.id!=id || !o.shapeKnown() || o.unseen || o.box.observations<5 ||
     o.hits<8 || t<o.stamp || t-o.stamp>1.65 || o.brake_hint.norm()>.20 ||
     axis<0 || axis>1 || std::abs(sign)!=1) return -1.;
  const auto span=o.box.high-o.box.low;
  if(!span.allFinite() || span.minCoeff()<.24 || span.maxCoeff()>.85) return -1.;
  double wall=sign>0?o.box.high[axis]:o.box.low[axis];
  if(o.measured.observations>=4 && (o.measured.high-o.measured.low).minCoeff()>.37){
    // Four broad views can supersede up to 70 mm of inferred, unobserved
    // extent. Keep every measured extremum and the full sensor reserve.
    wall=sign>0?std::max(wall-.070,o.measured.high[axis]):
                std::min(wall+.070,o.measured.low[axis]);
  }
  // Preserve the 70 mm measurement allowance. The CAD bound is monotone
  // over this narrow yaw interval. The controller checks another 45 mm
  // throughout its response and braking prediction.
  return sign*(p[axis]-wall)-.070-axialSupport(swept_yaw);
}

double ParkedApproach::goalMargin(const Track& o,const V2& goal,double t) const {
  const double swept=margin(o,goal,t);
  if(swept<0.) return swept;
  return swept+axialSupport(swept_yaw)-axialSupport(yaw_limit);
}

V2 Planner::besideAim(const ParkedApproach& face,const V2& goal,
                      const std::vector<Track>& tracks,double t) const {
  // The stop controller accepts a small disc about the requested point.
  // A measured neighbour can leave only the outside of that disc free
  // under the rolling envelope. Keep all measured extrema. Bias only
  // the braking point and keep every arrival check on the original goal.
  if(!cfg_.field_grade || tracks.size()!=1) return goal;
  const auto& o=tracks.front();
  if(o.id!=face.id || !o.shapeKnown() || o.unseen || o.hits<12 ||
     o.measured.observations<7 || (o.measured.high-o.measured.low).minCoeff()<.38 ||
     t<o.stamp || t-o.stamp>.23 || !o.brake_hint.isZero() || !o.returnSweep(t).isZero() ||
     face.goalMargin(o,goal,t)>=ParkedApproach::stopped) return goal;
  const double away=ParkedApproach::rolling+.002-face.margin(o,goal,t);
  if(!(away>0. && away<.0235)) return goal;
  return goal+away*face.sign*V2::Unit(face.axis);
}

bool Planner::besideClear(const ParkedApproach& face,const V2& from,const V2& goal,
                          const std::vector<Track>& tracks,double t) const {
  const V2 aim=besideAim(face,goal,tracks,t);
  const V2 delta=aim-from;
  if(!delta.allFinite() || delta.norm()>.36 || (goal-from).norm()>.36) return false;
  bool seen=false;
  for(const auto& o:tracks){
    if(o.id==face.id){
      if(seen || face.goalMargin(o,aim,t)<ParkedApproach::stopped ||
         face.margin(o,from,t)<ParkedApproach::rolling) return false;
      seen=true;
    } else {
      // Bound the entire chord against every other track, including its
      // possible movement during the next 0.8 s. No second exception.
      const auto p=o.position(t);
      const double u=std::clamp((p-from).dot(delta)/std::max(1.e-9,delta.squaredNorm()),0.,1.);
      if(!((from+u*delta-p).norm()>kRadius+o.radius+.13+.8*o.v.norm())) return false;
    }
  }
  if(!seen) return false;
  // Only an open, flat landing qualifies. Keep the full rotation disk
  // against the static terrain, plus a cell diagonal and sampling pad.
  const int n=1+int(delta.norm()/.018);
  for(int i=0;i<=n;++i){
    const V2 p=from+(double(i)/n)*delta;
    const int k=world_.cell(p);
    if(!standable(k) || world_.excluded(k) || world_.terrain[k].slope>.045 ||
        world_.clearance[k]<kRadius+1.42*world_.res+.02 || !pivotClear(p)) return false;
  }
  return true;
}

std::optional<ParkedApproach> Planner::beside(const V2& goal,double yaw,
                                             const std::vector<Track>& tracks,double t) const {
  if(!std::isfinite(yaw) || std::abs(std::remainder(yaw,kPi/2))>.025 || !goal.allFinite()) return {};
  for(const auto& o:tracks){
    if(!o.shapeKnown() || o.unseen || (goal-o.p).norm()>kRadius+o.radius+.14) continue;
    // Give a nearby neighbour space to start during the pivot turn.
    // Bias the observed staging point toward our own side of its lane.
    // The requested pose and the 36 cm certificate for the complete
    // fixed-heading chord stay unchanged. Keep the shorter fallbacks.
    if(cfg_.field_grade && o.measured.observations>=5 && o.hits>=8 && tracks.size()==1){
      for(int axis:{0,1}) for(int sign:{-1,1}){
        const V2 n=sign*V2::Unit(axis),side=normal(n);
        const double offset=(goal-o.p).dot(side);
        if(std::abs(offset)<.15 || std::abs(offset)>.54) continue;
        const V2 pivot=goal+.27*n+std::copysign(.165,offset)*side;
        ParkedApproach face{o.id,axis,sign,pivot};
        if(face.goalMargin(o,goal,t)>.19 || o.separation(pivot,t)<kRadius+.12) continue;
        if(besideClear(face,pivot,goal,tracks,t)) return face;
      }
    }
    // Prefer the outermost certified turning point. The extra 80 mm
    // protects the final exposure and braking interval if the car starts.
    for(int axis:{0,1}) for(int sign:{-1,1}) for(double distance:{.225,.20,.175,.145}){
      const V2 pivot=goal+distance*sign*V2::Unit(axis);
      ParkedApproach face{o.id,axis,sign,pivot};
      if(face.goalMargin(o,goal,t)>.19 || o.separation(pivot,t)<kRadius+.12) continue;
      if(besideClear(face,pivot,goal,tracks,t)) return face;
    }
  }
  return {};
}

std::optional<V2> Planner::dockGuide(const V2& pivot,const V2& from,const V2& to,
                                     double yaw,double measured) const {
  // Approaching a diagonal seam, even a centimetre of lateral drift can
  // put a wheel on the neighbouring grade. Aim a short distance along the
  // certified chord so cross-track correction does not decay with range.
  const V2 line=to-pivot;
  const double length=line.norm();
  if(length<.10 || length>.72 || gapLanding(to)!=pivot ||
     !std::isfinite(yaw) || !std::isfinite(measured)) return {};
  const V2 dir=line/length;
  const double progress=std::clamp((from-pivot).dot(dir),0.,length);
  if((from-pivot-progress*dir).norm()>.045) return {};
  // Try rejoining the line before a blocked corner. A step back is
  // permitted only on the same shoulder with both headings verified.
  for(double advance:{.055,.025,0.,-.035,-.070}){
    const double along=std::clamp(progress+advance,0.,length);
    const V2 q=along==length?to:V2(pivot+along*dir);
    if(along<length && (q-from).squaredNorm()<.008*.008) continue;
    if(dockClear(from,q,yaw) && dockClear(q,to,yaw) &&
       dockClear(from,q,measured) && dockClear(q,to,measured)) return q;
  }
  return {};
}

std::optional<V2> Planner::bayStep(const V2& from,const V2& to,double heading) const {
  const auto& w=world_;
  const double length2=(from-to).squaredNorm();
  if(!std::isfinite(heading) || length2>1.10*1.10 ||
     !dockingPose(from,heading) || !dockingPose(to,heading)) return {};
  // A short grade may have no safe turning disk until the level
  // landing. Allow the straight, grid-certified translation to that
  // landing within the turning-point search radius. Never extend
  // two-chord manoeuvres or the off-grid diagonal approach.
  if(length2>.72*.72){
    if((w.terrain[w.cell(from)].slope>.085 || w.terrain[w.cell(to)].slope>.085) &&
       fixedHeading(from,to,heading)) return to;
    return {};
  }
  if(dockClear(from,to,heading)) return to;
  // A tyre can just graze a change of support at the shoulder of a
  // diagonal gap. Search short doglegs on this side of the gap only.
  // Check the complete fixed-heading body along each leg, including
  // the neighbourhood where the regulator hands off at the bend.
  if(auto landing=gapLanding(from);landing && gapLanding(to)==landing && length2>.10*.10){
    const V2 step=to-from;
    const V2 side=normal(step.normalized());
    const auto feasible=[&](const V2& q){
      return dockMargin(from,q,heading,true)>=.010 && dockMargin(q,to,heading,true)>=.010;
    };
    for(double shift:{.024,.042,.060,.075}) for(double fraction:{.5,.3,.7,.2,.8}){
      for(double sign:{-1.,1.}){
        const V2 q=from+fraction*step+sign*shift*side;
        if(!feasible(q)) continue;
        bool robust=true;
        for(double dx:{-.012,.012}) for(double dy:{-.012,.012})
          robust&=feasible(q+V2(dx,dy));
        if(robust) return q;
      }
    }
  }
  // A short lateral step can clear a corner without spinning. Both
  // translations must clear all intervening cells at the same yaw.
  // Search sub-cell positions, preferring space to stop at the bend.
  const int a=w.cell(from),b=w.cell(to);
  const int radius=int(std::ceil(.11/w.res));
  std::optional<V2> best;
  double cost=std::numeric_limits<double>::infinity();
  for(int y=std::min(a/w.w,b/w.w)-radius;y<=std::max(a/w.w,b/w.w)+radius;++y)
    for(int x=std::min(a%w.w,b%w.w)-radius;x<=std::max(a%w.w,b%w.w)+radius;++x){
      const int i=w.index(x,y);
      if(!open(i) || extra_[i]>.2 || w.terrain[i].slope>.085) continue;
      const auto consider=[&](const V2& via){
        if(w.cell(via)!=i) return;
        const double first=(via-from).norm(),last=(via-to).norm();
        if(std::min(first,last)<.012) return;
        const double penalty=.28*std::max(0.,kRadius+.035-w.clearance[i]);
        double score=first+last+penalty;
        const auto feasible=[&](const V2& p){
          return fixedHeading(from,p,heading) && fixedHeading(p,to,heading);
        };
        if(score>=cost || !feasible(via)) return;
        // A bend tangent to an inner corner forces the regulator to
        // settle to submillimetres before it can take the next chord.
        // Prefer a slightly longer bend with a 12 mm capture region.
        for(double dx:{-.012,.012}) for(double dy:{-.012,.012}){
          if(!feasible(via+V2(dx,dy))) score+=.025;
          if(score>=cost) return;
        }
        best=via;cost=score;
      };
      const V2 c=w.center(i);
      for(int dx:{0,-1,1}) for(int dy:{0,-1,1})
        consider(c+.25*w.res*V2(dx,dy));
      // A seam may run between the quarter-cell samples. Also try a
      // translation parallel to the wall at either endpoint's offset.
      for(const auto& point:{from,to}){
        for(int step:{0,-1,1}){
          consider({point.x(),c.y()+.25*w.res*step});
          consider({c.x()+.25*w.res*step,point.y()});
        }
      }
    }
  return best;
}

std::optional<V2> Planner::cornerPivot(const V2& from,const V2& goal,
                                       double initial_yaw,double final_yaw) const {
  // When the opening lies around a corner, neither straight chord to a
  // turning point may exist. Try the best nearby shoulder in each octant
  // before giving up. Bound the number of two-chord checks per update.
  const auto& w=world_;
  const int a=w.cell(from),b=w.cell(goal);
  if(!open(a) || !open(b) || region_[a]!=region_[b] ||
     (goal-from).squaredNorm()>.72*.72 ||
     !poseClear(from,initial_yaw) || !poseClear(goal,final_yaw)) return {};
  struct Candidate { double cost=std::numeric_limits<double>::infinity(); V2 p=V2::Zero(); };
  std::array<Candidate,8> choices{};
  const int span=int(std::ceil(.72/w.res));
  for(int y=-span;y<=span;++y) for(int x=-span;x<=span;++x){
    const int i=w.index(b%w.w+x,b/w.w+y);
    if(!open(i) || region_[i]!=region_[b] || w.clearance[i]<kRadius+.055 ||
       w.terrain[i].slope>.085 || extra_[i]>.2) continue;
    const V2 p=w.center(i),offset=p-goal;
    const double first=(p-from).norm(),last=offset.norm();
    if(first>.72 || last>.72) continue;
    const double cost=first+last+1.5*std::max(0.,.48-w.clearance[i]);
    const int octant=std::lround(std::atan2(offset.y(),offset.x())*(4./kPi));
    auto& candidate=choices[(octant+8)%8];
    if(cost<candidate.cost && tightPivot(p)) candidate={cost,p};
  }
  std::sort(choices.begin(),choices.end(),[](const Candidate& a,const Candidate& b){
    return a.cost<b.cost;
  });
  for(const auto& choice:choices){
    if(!std::isfinite(choice.cost)) break;
    if(bayStep(from,choice.p,initial_yaw) && bayStep(choice.p,goal,final_yaw)) return choice.p;
  }
  return {};
}

std::optional<V2> Planner::dockPivot(const V2& point,double yaw) const {
  // The last short translation uses the parked yaw in both directions.
  // Do not route the wider axial silhouette through this endpoint.
  auto reachable=[&](const std::optional<V2>& p){
    return p && pivotClear(*p) && bayStep(*p,point,yaw) && bayStep(point,*p,yaw);
  };
  const auto landing=gapLanding(point);
  if(reachable(landing)) return landing;
  if(const auto p=bayLanding(point);reachable(p)) return p;
  if(const auto p=turningPoint(point,point,yaw,yaw);reachable(p)) return p;
  // A measured stop a few millimetres off the inbound chord can put
  // the reverse wheel path across a grade. Move the pivot across the
  // same landing, never the measured start. Require a turn on the full
  // disk and reciprocal sweeps, including the pivot capture region.
  if(landing && (point-*landing).norm()>.10){
    const V2 along=(*landing-point).normalized(),side=normal(along);
    const auto supported=[&](const V2& q){
      return gapLanding(q)==landing && dockMargin(point,q,yaw,true)>=.010 &&
             dockMargin(q,point,yaw,true)>=.010;
    };
    for(double shift:{.032,.048,.060,.068,.074,.078,.082,.086}){
      for(double sign:{-1.,1.}) for(double back:{0.,.012,.024}){
        const V2 q=*landing+sign*shift*side-back*along;
        if(!tightPivot(q) || !supported(q) || !fixedHeading(q,*landing,yaw) ||
           !fixedHeading(*landing,q,yaw)) continue;
        bool robust=true;
        for(double dx:{-.012,.012}) for(double dy:{-.012,.012})
          robust&=supported(q+V2(dx,dy));
        if(robust) return q;
      }
    }
  }
  return cornerPivot(point,point,yaw,yaw);
}

void Planner::addDiagonalLinks(){
  const auto& w=world_;
  // First join the ordinary regions connected by protected gates. A new
  // manoeuvre is useful only for a still disconnected component.
  std::vector<int> group(regions_),size(regions_);
  std::iota(group.begin(),group.end(),0);
  for(const auto& edge:links_){
    const int a=group[region_[w.cell(edge.entry)]],b=group[region_[w.cell(edge.exit)]];
    if(a!=b) std::replace(group.begin(),group.end(),b,a);
  }
  for(int r:region_) if(r) ++size[group[r]];
  const int main=std::max_element(size.begin(),size.end())-size.begin();
  struct Candidate {
    V2 a,b;
    double score=-1.,margin=0.;
  };
  std::vector<Candidate> best(regions_);
  const int steps=int(2.20/(w.res*std::sqrt(2.)));
  for(int i=0;i<w.w*w.h;++i){
    if(!standable(i) || portal_[i]>=0) continue;
    const int id=group[region_[i]];
    if(id==main || w.clearance[i]<kRadius || w.terrain[i].slope>.075) continue;
    // Approach from the small component. The four diagonals complement
    // the axial footprint used for ordinary motion. Allow sub-cell staging.
    for(int dx:{-1,1}) for(int dy:{-1,1}){
      int landing=-1;
      for(int n=1;n<=steps;++n){
        const int j=w.index(i%w.w+n*dx,i/w.w+n*dy);
        if(obstacle(w,j,w.terrain[i].z)) break;
        if(standable(j) && group[region_[j]]==main && portal_[j]<0 &&
           w.clearance[j]>kRadius+.10 && spinClear(w.center(j))){
          landing=j;break;
        }
      }
      if(landing<0) continue;
      for(int x:{0,-1,1}) for(int y:{0,-1,1}){
        const V2 shift=.25*w.res*V2(x,y);
        const V2 a=w.center(i)+shift,b=w.center(landing)+shift;
        if(!spinClear(a) || !spinClear(b)) continue;
        const double turn=std::min(turnMargin(w,a),turnMargin(w,b));
        if(turn<.018) continue;
        const double margin=uprightMargin(a,b);
        if(margin<.030) continue;
        const double score=std::min(.06,turn)+std::min(.06,margin)-.009*(a-b).norm();
        if(score>best[id].score) best[id]={a,b,score,margin};
      }
    }
  }
  for(const auto& c:best){
    if(c.score<0. || portal_[w.cell(c.a)]>=0 || portal_[w.cell(c.b)]>=0) continue;
    for(bool reverse:{false,true}){
      Passage edge;
      edge.entry=reverse?c.b:c.a;
      edge.exit=reverse?c.a:c.b;
      edge.margin=c.margin;
      edge.travel_time=(c.a-c.b).norm()/.64+1.55;
      const int i=w.cell(edge.entry);
      portal_[i]=int(links_.size());
      entrances_.push_back(i);
      links_.push_back(edge);
    }
  }
}
}  // namespace sentry
