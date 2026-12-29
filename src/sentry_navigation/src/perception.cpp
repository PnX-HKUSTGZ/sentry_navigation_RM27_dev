#include "sentry/perception.hpp"
#include <bit>
#include <opencv2/imgproc.hpp>

namespace sentry {
namespace {
double quantile(std::vector<float>& v,double q){
  if(v.empty()) return 0;
  size_t n=std::min(v.size()-1,size_t(q*v.size()));
  std::nth_element(v.begin(),v.begin()+n,v.end());
  return v[n];
}

struct Face {
  // One-dimensional consensus in lateral distance. Require a patch with
  // support in height and along the wall. A horizontal landing or end cap
  // next to a ramp cannot qualify on the strength of its return count.
  struct Bin {
    int count=0;
    double sum=0, top=-1, bottom=1;
    uint64_t low=0, high=0;
    void join(const Bin& b){
      count+=b.count;
      sum+=b.sum;
      top=std::max(top,b.top); bottom=std::min(bottom,b.bottom);
      low|=b.low; high|=b.high;
    }
  };
  std::array<Bin,96> bins{};
  void add(double along,double lateral,double height){
    const int i=int(std::abs(lateral)/.007);
    if(i>=int(bins.size())) return;
    const uint64_t cell=uint64_t{1}<<std::clamp(int((along+1.76)/.055),0,63);
    bins[i].join({1,lateral,height,height,height<.14?cell:0,height>=.14?cell:0});
  }
  Bin fit() const {
    Bin best;
    for(size_t i=1;i+1<bins.size();++i){
      Bin b=bins[i];
      b.join(bins[i-1]); b.join(bins[i+1]);
      // An L-shaped intersection can have both height and length. Require
      // a spread along the passage independently at two height bands.
      if(b.count>best.count && b.count>=5 && b.top-b.bottom>.045 &&
         std::popcount(b.low)>=3 && std::popcount(b.high)>=3)
        best=b;
    }
    return best;
  }
};
}

void Perception::clear(){
  tracker_.clear(); occupied_.clear(); detections_.clear(); patches_.clear(); stamp=-1; observed_.fill(-1.);
  apertures_.assign(world_.gates.size(),{});
  widths_.assign(world_.gates.size(),{});
}
void Aperture::compare(const Aperture& old,const Motion& motion,const Gate& gate){
  projected=gate.lateral(motion.base.xy());
  face=sides==2?0:(left>right?-1:1);
  const auto& update=motion.registration;
  const double dt=t-old.relative_t;
  if(!sides || !old.sides || old.face!=face || t!=relative_t ||
     update.from<0. || std::abs(update.from-old.relative_t)>.001 ||
     dt<.065 || dt>.145 || std::abs(motion.omega.z())>.35 ||
     std::abs(rate)>.23 || std::abs(old.rate)>.23 ||
     (sides==1 && std::abs(spacing-old.spacing)>.002)) return;
  // Compare consecutive wall observations to the inertial displacement
  // BEFORE the new map match. Subtract the velocity step applied at the
  // end of that interval. A shift of the global origin is not a side slip.
  const double integrated=gate.lateral(update.predicted)-old.projected;
  const double observed=(relative-old.relative-integrated)/dt;
  const double step=normal(gate.axis).dot(update.velocity_step);
  if(std::abs(observed)>.115 || std::abs(step)>.10 ||
     (old.intervals && std::abs(observed-old.rate_error)>.075)) return;
  rate_error=std::clamp(std::lerp(old.rate_error,observed,old.intervals?.54:1.)-step,-.09,.09);
  intervals=std::min(old.intervals+1,4);
}

void JambWidths::observe(const Aperture& a){
  if(a.sides!=2 || a.paired_t!=a.t || a.t-last_<.065 ||
     std::min(a.left,a.right)<12 || !std::isfinite(a.gap)) return;
  pairs_[next_]=a.gap;
  next_=(next_+1)%int(pairs_.size());
  count_=std::min(count_+1,int(pairs_.size()));
  last_=a.t;
}

double JambWidths::estimate() const {
  if(count_<8) return 0.;
  auto ordered=pairs_;
  std::sort(ordered.begin(),ordered.begin()+count_);
  const int tail=count_/8;
  if(ordered[count_-1-tail]-ordered[tail]>.014) return 0.;
  return .5*(ordered[(count_-1)/2]+ordered[count_/2]);
}

double Perception::spanTrim(int i,const Aperture& a) const {
  // A very sparse, decimated drawing can overstate the spacing on an
  // opening that shows just one wall. Require independent evidence from
  // at least two similar passages. A direct pair at this opening, a
  // distinct size, or disagreement between neighbours vetoes the hint.
  const auto& g=world_.gates[i];
  if(!g.sparse_span || a.sides!=1 || !a.face || a.paired_t>=0. || g.face_spacing<=0.) return 0.;
  double lo=1.e9,hi=0.;
  int seen=0;
  for(int j=0;j<int(widths_.size());++j){
    const auto& other=world_.gates[j];
    if(j==i || std::abs(g.width-other.width)>world_.res+.001 ||
       std::abs(g.length-other.length)>.11 || std::abs(g.clearance-other.clearance)>.020) continue;
    const double width=widths_[j].estimate();
    if(width<=0.) continue;
    lo=std::min(lo,width);hi=std::max(hi,width);++seen;
  }
  if(seen<2 || hi-lo>.010) return 0.;
  const double delta=a.spacing-.5*(lo+hi);
  if(std::abs(delta)<.012 || std::abs(delta)>.032) return 0.;
  return a.face*std::clamp(-.36*delta,-.008,.008);
}

void Perception::measure(const Cloud& points,int i,const Motion& m){
  const double t=m.t;
  // Fit left and right inner faces in a small prism around the expected
  // opening. A single jamb is usable only with an independently known span.
  const auto& g=world_.gates[i];
  const auto& old=apertures_[i];
  const double rate=normal(g.axis).dot(m.velocity.head<2>());
  const double projected=g.lateral(m.base.xy());
  // Once a wall is identified, centre the prism relative to that wall in
  // the scanner frame. A change in the global registration at the crossbeam
  // must not shift thousands of returns out of the association window.
  const double ego_along=g.along(m.base.xy());
  const bool following=old.recent(t) && old.spacing>0. &&
      std::abs(ego_along)<std::max(1.55,g.extent(ego_along)+.9) && std::abs(old.relative)<.18;
  const double predicted=old.relative+.5*(rate+old.rate)*(t-old.relative_t);
  const double anchor=following?std::clamp(projected-predicted,-.21,.21):0.;
  const double half=.5*(following?old.spacing:(g.face_spacing>0?g.face_spacing:g.width));
  Face l,r;
  std::vector<float> roof;
  for(const auto& point:points){
    const V2 p=point.head<2>().cast<double>();
    const double d=g.along(p),s=std::abs(d),u=g.lateral(p)-anchor;
    if(s>std::max(g.length*.5+.43,g.extent(d)+.12) || std::abs(u)>.65) continue;
    double height=point.z()-g.floor;
    if(s<=g.length*.5+.04 && std::abs(u)<.28 && height>.205 && height<.43)
      roof.push_back(height);
    const int j=world_.cell(g.center+d*g.axis);
    if(j>=0 && !world_.terrain[j].blocked) height=point.z()-world_.terrain[j].z;
    if(height<.068 || height>.23 || std::abs(std::abs(u)-half)>.152) continue;
    (u<0?l:r).add(d,u,height);
  }
  const auto neg=l.fit(),pos=r.fit();
  const double left=neg.sum/std::max(1,neg.count),right=pos.sum/std::max(1,pos.count);
  Aperture a{t,.5*(left+right),right-left,quantile(roof,.10),neg.count,pos.count,int(roof.size())};
  a.spacing=t-old.paired_t<15. && old.paired_t>0 ? old.spacing : g.face_spacing;
  a.paired_t=old.paired_t;
  const auto consistent=[&](double relative_shift){
    return std::abs(relative_shift)<(following?.067:.085) &&
           std::abs(anchor+relative_shift)<.21;
  };
  const bool paired=a.jambs() && consistent(a.offset) &&
        a.gap>=g.width-.028 && a.gap<=g.width+.14 &&
        (a.spacing<=0. || std::abs(a.gap-a.spacing)<.072);
  if(paired) {
    a.spacing=old.paired_t>0 && t-old.paired_t<5. ? .74*old.spacing+.26*a.gap : a.gap;
    a.paired_t=t; a.sides=2;
  } else if(a.spacing>0. && std::max(a.left,a.right)>=26 && std::min(a.left,a.right)<5){
    a.offset=a.left>a.right?left+.5*a.spacing:right-.5*a.spacing;
    if(consistent(a.offset)) a.sides=1;
  }
  if(a.sides) {
    a.offset+=anchor;
    a.relative_t=t;
    // Translation of the global frame cancels in this difference. Keep the
    // baseline and the measurement rate in the same scan time frame.
    a.relative=projected-a.offset;
    a.rate=rate;
    a.compare(old,m,g);
    if(world_.mode=="coarse" && std::abs(a.relative)<.12 && std::abs(m.omega.z())<.30){
      widths_[i].observe(a);
      a.trim=spanTrim(i,a);
    }
  } else if(old.recent(t)){
    a.relative_t=old.relative_t; a.relative=old.relative;
    a.rate=old.rate; a.sides=old.sides;a.offset=old.offset;
  }
  apertures_[i]=a;
}

double Perception::blindTime(const V2& d,double t) const{
  int bin=std::lround(std::atan2(d.y(),d.x())*36/kPi);
  // A tracked robot spans several bins. Require the centre and a majority of
  // bearings across the forward corridor. A single stale edge must not veto a
  // fully observed centre line (particularly after unfolding).
  std::array<double,11> ages;
  for(int k=-5;k<=5;++k) ages[k+5]=t-observed_[(72+bin+k)%72];
  const double center=ages[5];
  std::nth_element(ages.begin(),ages.begin()+5,ages.end());
  return std::max(center,ages[5]);
}

double Perception::departureAge(const V2& d,double t) const {
  // Before accelerating from rest, a clear centreline alone is insufficient.
  // A vehicle one corridor width to the side can arrive during the first
  // blind part of the revolution. Require a recent view of both approaches.
  const int bin=std::lround(std::atan2(d.y(),d.x())*36/kPi);
  double age=blindTime(d,t);
  for(int side:{-8,8}){
    const int j=(bin+side+72)%72;
    std::array<double,3> sector{observed_[(j+71)%72],observed_[j],observed_[(j+1)%72]};
    std::sort(sector.begin(),sector.end());
    age=std::max(age,t-sector[1]);
  }
  return age;
}

void Perception::observe(const Cloud& raw,const Motion& motion){
  if(motion.t<=stamp) return;
  const auto& w=world_;
  const auto rotation=motion.sensor.q.toRotationMatrix();
  const V2 ego=motion.base.xy();
  std::array<int,72> low_rays{};
  Cloud local;
  std::vector<V2> foreground;
  std::vector<float> heights;
  beam_returns=0;
  foreground_shape={};
  std::vector<const Gate*> near_gates;
  for(const auto& gate:w.gates)
    if((gate.center-ego).squaredNorm()<7.2*7.2) near_gates.push_back(&gate);
  const double uncertainty=w.mode=="coarse"?.14:.088;
  local.reserve(raw.size()/2);
  for(const auto& v:raw) {
    if(!v.allFinite()) continue;
    const V3 ray=rotation*v.cast<double>();
    // Only returns near the horizon can substantiate visibility of a
    // low vehicle. Count them in scanner azimuth so an entire missing
    // sector cannot be hidden by a change in chassis or turret yaw.
    if(ray.squaredNorm()>.37*.37 && ray.z()*ray.z()<.24*.24*ray.squaredNorm()){
      const int bin=std::lround(std::atan2(v.y(),v.x())*float(36./kPi));
      ++low_rays[(bin+72)%72];
    }
    const V3 p=motion.sensor.p+ray;
    const V2 xy=p.head<2>();
    const double range2=(xy-ego).squaredNorm();
    if(range2<.385*.385 || range2>6.5*6.5) continue;
    if(range2<10) local.push_back(p.cast<float>());
    int i=w.cell(xy);
    if(i<0) continue;
    const auto& cell=w.terrain[i];
    double dz=p.z()-cell.z;
    if(cell.blocked || dz<(w.mode=="coarse"?.095:.055) || dz>.66 ||
       w.clearance[i]<.125 || dz>cell.headroom-.04) continue;
    const auto* ref=w.volume.near(p);
    if(ref) {
      const V3 diff=p-ref->point().cast<double>();
      if(diff.squaredNorm()<uncertainty*uncertainty ||
         (std::abs(diff.dot(ref->direction().cast<double>()))<.035 && diff.squaredNorm()<.18*.18))
        continue;
    }
    // The drawing samples a thin crossbeam only every 5 cm. Its visible top
    // and vertical edge can extend across an adjacent nominally open cell.
    // Keep all lower returns, including targets parked underneath the beam.
    const bool beam=std::any_of(near_gates.begin(),near_gates.end(),[&](const auto* g){
      return std::abs(g->lateral(xy))<.5*g->width+.055 &&
             std::abs(g->along(xy))<.5*g->length+.105 &&
             p.z()-g->floor>=g->clearance-.022 && p.z()-g->floor<.47;
    });
    if(beam){++beam_returns;continue;}
    foreground.push_back(xy);
    heights.push_back(dz);
  }
  // Project the low obstacle band into this exposure, including the
  // sensor offset. Geometric field of view alone cannot release a hold.
  for(int i=0;i<72;++i){
    const double a=i*kPi/36;
    const V3 target=motion.base.p+V3(1.45*std::cos(a),1.45*std::sin(a),.11);
    const V3 ray=rotation.transpose()*(target-motion.sensor.p);
    if(ray.z()<=-.10*ray.norm() || ray.z()>=.80*ray.norm()) continue;
    const int bin=72+std::lround(std::atan2(ray.y(),ray.x())*36./kPi);
    if(low_rays[(bin-1)%72]+low_rays[bin%72]+low_rays[(bin+1)%72]>=4)
      observed_[i]=motion.t;
  }
  for(int i=0;i<int(w.gates.size());++i)
    if((w.gates[i].center-ego).squaredNorm()<2.8*2.8) measure(local,i,motion);
  stamp=motion.t;
  returns=foreground.size();
  std::erase_if(patches_,[&](const auto& it){
    const auto& patch=it.second.obstacle;
    return stamp-patch.stamp>patch.lifetime();
  });
  auto& found=detections_;
  found.clear();
  if(foreground.size()>=4) {
    // Connected components in a bounded sensor-centred grid keep clustering
    // linear in the input size even when a close target fills the scanner.
    constexpr int n=210;
    constexpr double res=.065;
    cv::Mat mask(n,n,CV_8U,cv::Scalar(0)),labels;
    auto cell=[&](const V2& p) {return int((p.y()-ego.y())/res+n/2)*n+int((p.x()-ego.x())/res+n/2);};
    for(const auto& p:foreground) mask.data[cell(p)]=1;
    cv::dilate(mask,mask,cv::Mat());
    const int count=cv::connectedComponents(mask,labels,8,CV_32S);
    struct Group {
      int hits=0,axis=0,parts=1,first=0;
      V2 min=V2::Constant(100),max=V2::Constant(-100);
      double low=99,high=-99;
      void include(const V2& p,double h) {
        ++hits;min=min.cwiseMin(p);max=max.cwiseMax(p);
        low=std::min(low,h);high=std::max(high,h);
      }
    };
    std::vector<Group> groups(count);
    for(size_t k=0;k<foreground.size();++k){
      const auto& p=foreground[k];
      groups[labels.ptr<int>()[cell(p)]].include(p,heights[k]);
    }
    // Partial views of a large structure move the bounding-box centre as
    // the scanner rotates. A velocity extrapolated from those jumps can
    // incorrectly close the start cell. Represent tall, extended components
    // by their observed surfaces. Preserve ordinary tracking for low robots,
    // including two touching robots. A single view expires rapidly.
    constexpr int tile=4;
    const int columns=(w.w+tile-1)/tile;
    std::unordered_map<int,Group> support;
    for(size_t k=0;k<foreground.size();++k){
      const auto& p=foreground[k];
      auto& a=groups[labels.ptr<int>()[cell(p)]];
      if(a.high<.46 || ((a.max-a.min).maxCoeff()<.82 && a.high-a.low<.46 && a.low<.40)) continue;
      if(a.hits>0) {
        if(a.hits>foreground_shape[0]) foreground_shape={double(a.hits),a.low,a.high};
        a.hits=0;
      }
      const int i=w.cell(p);
      const int key=i%w.w/tile+columns*(i/w.w/tile);
      support[key].include(p,heights[k]);
    }
    for(const auto& [key,observed]:support){
      if(observed.hits<3) continue;
      auto& patch=patches_[key];
      auto& o=patch.obstacle;
      // Use the union of observed faces inside this tile. Inflating the
      // entire tile projects empty space behind its edge onto the robot.
      if(o.id==0){
        o.id=-key-1;o.hits=0;o.first=stamp;
        patch.low=observed.min;patch.high=observed.max;
      } else {
        patch.low=patch.low.cwiseMin(observed.min);
        patch.high=patch.high.cwiseMax(observed.max);
      }
      o.p=.5*(patch.low+patch.high);
      o.radius=.5*(patch.high-patch.low).norm()+.032;
      ++o.hits;
      o.stamp=stamp;
    }
    // Neighbouring robots may form one connected component. Bound its
    // extent along the major axis so the circle neither fills the gap in
    // front of the robot nor misses the far end of an extended object.
    int total=count;
    for(auto& a:groups){
      if(a.hits<12) continue;
      const V2 span=a.max-a.min;
      a.axis=span.y()>span.x();
      if(span[a.axis]<.84) continue;
      a.first=total;
      a.parts=std::ceil(span[a.axis]/.79);
      total+=a.parts;
      a.hits=0;
    }
    if(total>count){
      groups.resize(total);
      for(size_t k=0;k<foreground.size();++k){
        const auto& p=foreground[k];
        const auto& a=groups[labels.ptr<int>()[cell(p)]];
        if(a.parts<2) continue;
        const double u=(p[a.axis]-a.min[a.axis])/(a.max[a.axis]-a.min[a.axis]);
        const int piece=std::clamp(int(u*a.parts),0,a.parts-1);
        groups[a.first+piece].include(p,heights[k]);
      }
    }
    for(const auto& a:groups){
      if(a.hits<4) continue;
      const V2 span=a.max-a.min;
      // A beam edge can produce a few isolated returns in front of its row
      // of terrain cells. At close range a vehicle occupies multiple rings.
      if(a.hits<10 && ((a.max+a.min)*.5-ego).squaredNorm()<2.6*2.6 &&
         span.norm()<.42) continue;
      if(span.norm()<.06 && a.hits<12) continue;
      if(a.hits>foreground_shape[0]) foreground_shape={double(a.hits),a.low,a.high};
      V2 center=.5*(a.max+a.min);
      // A visible face underestimates the occupied volume. Extend the box
      // away from the scanner before inflating by the ego footprint.
      const V2 dir=(center-ego).normalized();
      V2 hidden=(V2::Constant(std::clamp(.9*span.maxCoeff(),.16,.48))-span).cwiseMax(0.);
      center+=.5*hidden.cwiseProduct(dir);
      const double radius=std::clamp(.5*(span+hidden).norm()+.07,.20,.88);
      found.push_back({0,1,center,V2::Zero(),radius,stamp,stamp});
      // Opposing-face support must extend in both directions. Preserve
      // the unobserved side of a vehicle just as for the disk above.
      found.back().box={a.min,a.max,0};
      if(a.hits>=8 && span.minCoeff()>.24 && span.maxCoeff()>.34){
        const V2 half=.5*(span+hidden);
        found.back().box={center-half,center+half,1};
      }
    }
  }
  tracker_.match(found,stamp);
  occupied_.observe(w,raw,motion,tracker_.tracks());
}

void OccupancyHistory::observe(const World& world,const Cloud& raw,const Motion& m,
                               const std::vector<Track>& tracks){
  // A last glimpse of a corner often moves sideways as the scanner
  // turns away. Keep the last broad return separately from the motion
  // estimator. It must never create a measurement or alter association.
  for(const auto& o:tracks){
    if(o.stamp!=m.t || o.surface() || o.hits<4 || m.t-o.first<.25 ||
       o.last_extent<.32 || o.last_extent>.68) continue;
    auto found=std::find_if(areas_.begin(),areas_.end(),
                            [&](const auto& a){return a.body.id==o.id;});
    if(found==areas_.end()){
      if(areas_.size()>=24) continue;
      found=areas_.emplace(areas_.end());
    } else if(o.last_extent<found->body.radius-.050 && m.t-found->body.stamp<.34 &&
              (o.p-found->body.p).squaredNorm()<.25*.25){
      found->cleared_at=-1.;
      continue;
    }
    found->body=o;
    // If a confirmed vehicle is approaching our lane, its last stationary
    // footprint cannot protect a retreat. Remember its closing direction
    // for a bounded planning reservation during the next blind arc.
    found->closing.setZero();
    const V2 relative=m.base.xy()-o.p;
    // Even with an immediate stop the drive coasts across part of
    // the incoming lane. Test both ends of that braking chord before
    // the next occluded sector, using the current inertial velocity.
    const V2 brake=relative+(10.2/80.)*m.velocity.head<2>();
    const double side=std::min(std::abs(relative.dot(normal(o.v))),
                               std::abs(brake.dot(normal(o.v))));
    const double speed=o.v.norm();
    if(!o.parked() && o.hits>=6 && m.t-o.first>=.40 && speed>.30 &&
       relative.dot(o.v)>.25*speed && relative.dot(o.v)<3.20*speed &&
       side<(kRadius+o.radius+.18)*speed)
      found->closing=o.v;
    found->body.v.setZero();
    found->body.radius=std::max(.38,o.radius);
    found->body.box={};
    found->body.unseen=true;
    found->cleared_at=-1.;
  }
  const V3 origin=m.sensor.p;
  const auto rotation=m.sensor.q.toRotationMatrix();
  std::erase_if(areas_,[&](Area& a){
    const auto& o=a.body;
    const double age=m.t-o.stamp;
    if(age>o.lifetime()) return true;
    if(age<.15) return false;
    const V2 delta=o.p-origin.head<2>();
    const double range=delta.norm();
    if(range>7.) return true;
    const int cell=world.cell(o.p);
    if(cell<0 || world.terrain[cell].blocked || range<.35) return false;
    // Two distinct exposures must see through the previous body height
    // on both sides of its centre. Sky, floor, stopped-short or absent
    // rays are not proof of vacancy. Count bins, not repeated points.
    const V2 axis=delta/range,across=normal(axis);
    const double z0=origin.z()-world.terrain[cell].z;
    unsigned bins=0;
    for(const auto& point:raw){
      if(!point.allFinite()) continue;
      const V3 ray=rotation*point.cast<double>();
      const double along=ray.head<2>().dot(axis);
      if(along<range+.25) continue;
      const double scale=range/along;
      const double offset=ray.head<2>().dot(across)*scale;
      if(std::abs(offset)>=.12) continue;
      const double height=z0+scale*ray.z();
      if(height<.11 || height>.20) continue;
      bins|=1u<<int((offset+.12)/.04);
      if((bins&3u) && (bins&48u) && (bins&12u)){
        if(a.cleared_at>=0. && m.t-a.cleared_at<=.30) return true;
        a.cleared_at=m.t;
        return false;
      }
    }
    return false;
  });
}

void OccupancyHistory::append(double t,std::vector<Track>& active) const {
  for(const auto& a:areas_){
    if(t-a.body.stamp>a.body.lifetime()) continue;
    if(std::any_of(active.begin(),active.end(),[&](const Track& o){
      return o.id==a.body.id || (o.hits>=3 && (o.p-a.body.p).squaredNorm()<.32*.32);
    })) continue;
    active.push_back(a.body);
    // The measured footprint remains occupied. A new detection supersedes
    // both reservations. These extra disks are never returned by active()
    // or used for association, velocity fitting or survey.
    const double age=t-a.body.stamp;
    if(age<=.80 || age>1.45 || a.closing.isZero()) continue;
    const V2 sweep=std::min(1.45,age+.45)*a.closing;
    const int steps=std::clamp(int(std::ceil(sweep.norm()/.65)),1,5);
    for(int i=1;i<=steps;++i){
      Track reservation=a.body;
      reservation.p+=sweep*(double(i)/steps);
      active.push_back(reservation);
    }
  }
}

void Track::correct(const V2& center,double extent,double t) {
  const double dt=t-stamp;
  if(!(dt>.001)) return;
  const V2 prediction=position(t);
  const V2 delta=center-(hits==1?p:last_measurement);
  const double gate=.075+2.4*dt;
  const double resize=std::abs(extent-(last_extent>0.?last_extent:radius));
  last_extent=extent;
  const bool partial=resize>.043 && delta.norm()<2.55*resize+.04;
  // Even with stable radius a narrow slice can jump between the two
  // visible corners of a car. Require a prior velocity in that direction.
  const bool corner=extent<.30 && delta.norm()>.12 && v.dot(delta)<.015;
  const bool changed=partial || resize>.105 || delta.norm()>gate || corner;
  // A single centroid jump (one visible corner, a split or an occlusion)
  // is weak evidence for translation. Require compatible displacements
  // before extrapolating it through a full braking horizon.
  const bool consecutive=step_dt>0 && step_dt<.25 && dt<.25;
  const bool coherent=consecutive && delta.dot(last_step)>.10*delta.norm()*last_step.norm();
  if(parked()){
    // When the edge of the scanner crosses a stopped vehicle, an isolated
    // corner can appear 10-20 cm from its previous centre. Retain the
    // full-view anchor across an occlusion until the observations show
    // genuine progress away from it, including after a long blind interval.
    const V2 drift=center-anchor;
    const double distance=drift.norm();
    const bool clipped=extent<anchor_radius-.045;
    const bool contained=distance+extent<anchor_radius+.072;
    const V2 prior=last_measurement-anchor;
    const bool aligned=dt<.31 && prior.dot(drift)>.56*prior.norm()*distance;
    departing=distance>.102 && !contained?(aligned?departing+1:1):0;
    const bool receding=coherent && delta.dot(drift)>.025*distance &&
                        prior.norm()>.055 && distance>.10;
    // Repeated, almost identical centroids after one jump are also
    // produced by a single visible face. Require a third observation in
    // that case. A genuinely slow start can still be recognized early by
    // two successive, similarly directed steps from a broad silhouette.
    const bool advancing=aligned && prior.norm()>.055 && delta.dot(drift)>.018*distance;
    const bool steady=coherent && distance>.062 && extent>.345 && resize<.042 &&
        delta.dot(last_step)>.52*delta.norm()*last_step.norm() &&
        delta.norm()>.020 && last_step.norm()>.020 && (delta+last_step).norm()>.075 &&
        std::max(delta.norm(),last_step.norm())<.13 && delta.dot(drift)>.017*distance;
    const bool moving=!clipped && (receding || steady || (departing>=2 && advancing));
    if(departing<3 && !moving){
      if(!clipped && distance<.075){
        anchor+=.14*drift;
        anchor_radius=std::max(extent,.986*anchor_radius);
      }
      p=anchor;v.setZero();
      // Include any part of a displaced view outside the stored envelope.
      radius=std::max(anchor_radius,extent+distance-.045);
      last_measurement=center;last_step=delta;step_dt=dt;
      stamp=t;++hits;
      return;
    }
    // The expanded bound covered both the stationary anchor and a
    // displaced glimpse while the departure was unconfirmed. Once
    // confirmed, use the observed footprint.
    radius=std::max(anchor_radius,extent);
    quiet=departing=0;
  }
  const V2 measured=consecutive?bounded((delta+last_step)/(dt+step_dt),2.8)
                               :bounded(delta/dt,1.8);
  const bool aligned_step=!changed && delta.norm()<=.035+1.6*dt &&
                         delta.norm()>=.036 && resize<.025 && dt<=.22;
  const double weight=changed?.055:(coherent?.61:(hits==1||aligned_step?.35:.26));
  if(dt>.35) v*=.18;
  if(!coherent && hits>1) v*=.68;
  if(partial && extent<radius-.04) v*=.74;
  v=(1.-weight)*v+weight*measured;
  if(v.squaredNorm()<.010 || (consecutive && (delta+last_step).norm()<.024)) v.setZero();
  if(consecutive && !coherent && last_step.norm()>.128 && delta.norm()<.022)
    v*=.30;
  p=prediction+(changed?.51:.77)*(center-prediction);
  radius=std::max(extent,.90*radius);
  // Slow coherent motion can be smaller than centroid noise over one
  // frame. Compare the displacement to the mean time and centre of the
  // current quiet window before declaring a stationary object.
  const V2 trend=quiet>1?bounded((center-anchor)/std::max(.05,t-anchor_time),1.8):V2::Zero();
  const bool translating=quiet>=2 && !changed && std::abs(anchor_radius-extent)<.042 &&
                         (center-first_center).norm()>.042 &&
                         trend.norm()>.16 && trend.dot(delta)>.005*trend.norm() &&
                         (center-first_center).dot(trend)>.032*trend.norm();
  if(translating) v=.40*v+.60*trend;
  if(dt>.25 || changed || !quiet || translating || (center-anchor).norm()>.091 ||
     (consecutive && (delta+last_step).norm()>.088)){
    quiet=1;first_center=anchor=center;anchor_radius=extent;anchor_time=t;
  } else {
    anchor+=(center-anchor)/(quiet+1.);
    anchor_time+=(t-anchor_time)/(quiet+1.);
    anchor_radius=std::max(anchor_radius,extent);
    if(++quiet>=4){
      p=anchor;v.setZero();radius=anchor_radius;
    }
  }
  last_measurement=center;last_step=delta;step_dt=changed?0.:dt;
  stamp=t;++hits;
}

namespace {
std::optional<V2> fragmentOffset(const Track& o,const Track::Bounds& face,double t) {
  // The last returns before a blind arc can be only one moving edge.
  // Its midpoint is not a centre observation. A recent broad contour
  // instead bounds the possible centre on each axis. A hidden axis
  // supplies no velocity innovation while the prediction still fits.
  const double dt=t-o.stamp;
  // A fast track can leave the low sector after just one broad view.
  // A single view has a shorter lifetime and requires stronger motion.
  const bool recent=o.span_count==1 && t-o.span_stamp<.31 && o.v.norm()>.49;
  if(o.parked() || o.surface() || o.hits<4 || (o.span_count<2 && !recent) ||
     t-o.span_stamp>.46 ||
     dt<=.001 || dt>.18 || o.v.squaredNorm()<.32*.32 || face.observations) return {};
  const V2 span=face.high-face.low;
  if(span.squaredNorm()<1.e-7 || (span-o.observed_span).maxCoeff()>.065) return {};
  const V2 half=.5*o.observed_span.cwiseMax(span);
  const V2 prediction=o.position(t);
  const V2 projected=prediction.cwiseMax(face.high-half).cwiseMin(face.low+half);
  const V2 change=projected-prediction;
  if(change.norm()>.06+.55*dt) return {};
  return change;
}
}

bool Track::correctFragment(const Bounds& face,double extent,double t) {
  const auto change=fragmentOffset(*this,face,t);
  if(!change) return false;
  p=position(t)+.85*(*change);
  v=bounded(v+.34*(*change)/(t-stamp),2.8);
  radius=std::max({radius,extent,.5*observed_span.cwiseMax(face.high-face.low).norm()+.055});
  stamp=t;++hits;
  last_step.setZero();step_dt=0.;last_measurement=p;last_extent=extent;
  quiet=departing=0;box={};this->face={};
  return true;
}

void Track::Face::observe(const Bounds& view,double t) {
  if(prior.observations<5 || t<=last) return;
  if(t-last>.22) frames=0;
  if(frames<5 && t-lost>2.1){*this={};return;}
  const V2 span=view.high-view.low;
  const int n=span.x()<span.y()?0:1,u=1-n;
  // Require both ends of the previously measured face. A small corner,
  // an oblique view and a car slipping tangentially cannot re-establish it.
  const bool broad=span[n]>=0. && span[n]<.105 && span[u]>.42 &&
      std::abs(view.low[u]-prior.low[u])<.052 &&
      std::abs(view.high[u]-prior.high[u])<.052;
  const int side=view.high[n]+view.low[n]>prior.high[n]+prior.low[n]?1:-1;
  const double extent=side>0?view.high[n]:-view.low[n];
  const double previous=side>0?prior.high[n]:-prior.low[n];
  if(!broad || std::abs(extent-previous)>.016){
    frames=0;
    return;
  }
  if(!frames || n!=axis || sign!=side){
    axis=n;sign=side;limit=previous;frames=0;
  }
  // Never move the boundary inwards or count duplicate timestamps.
  limit=std::max(limit,extent);
  last=t;++frames;
}

void Track::observeBounds(const Bounds& view) {
  if(view.observations){
    const V2 span=view.high-view.low;
    if(span.minCoeff()>.23 && span.maxCoeff()<.85){
      if(stamp-span_stamp>.46 || (span-observed_span).cwiseAbs().maxCoeff()>.145){
        observed_span=span;span_count=1;
      } else {
        observed_span+=.35*(span-observed_span);
        ++span_count;
      }
      span_stamp=stamp;
    }
  }
  if(!parked()) {box={};face={};return;}
  if(departing){
    if(box.observations>=5) face={box,stamp};
    face.frames=0;
    // A clipped corner can move the inferred centre just as the low
    // sector turns away. While departure is suspected, shapeKnown()
    // disables the box and restores the moving-object disk immediately.
    // Preserve prior evidence only for one cropped glimpse near the
    // measured surface. It cannot count as a new broad observation.
    if(departing!=1 || box.observations<2 || last_extent>=anchor_radius-.045 ||
       (view.low-view.high).isZero() || (box.low-view.low).maxCoeff()>.045 ||
       (view.high-box.high).maxCoeff()>.045){
      box={};
    } else {
      box.low=box.low.cwiseMin(view.low);
      box.high=box.high.cwiseMax(view.high);
    }
    return;
  }
  if(!view.observations && !box.observations){
    face.observe(view,stamp);
    return;
  }
  face={};
  if(!view.observations && (view.low-view.high).isZero()) return;
  if(!box.observations){box=view;return;}
  // Never shrink around a later, partially hidden centroid.
  box.low=box.low.cwiseMin(view.low);
  box.high=box.high.cwiseMax(view.high);
  box.observations+=view.observations;
}

void Tracker::match(std::vector<Track>& detections,double t) {
  // Turning the low sector of this scanner away can hide a car for
  // longer than it is safe to extrapolate. Keep confirmed histories
  // briefly for identity association only. Perception::active still
  // expires the planning obstacle at the original prediction horizon.
  constexpr size_t capacity=48;
  const bool room=tracks_.size()+detections.size()<=capacity;
  std::erase_if(tracks_,[&](const Track& o){
    const double keep=room && o.hits>=6 && !o.parked()?1.75:0.;
    return t-o.stamp>std::max(keep,o.lifetime()+.04);
  });
  if(detections.empty()) return;
  std::sort(detections.begin(),detections.end(),[](const Track& a,const Track& b){
    return a.radius>b.radius;
  });
  // Solve the entire scan before updating any filters. Near a crossing a
  // large partial box may be the only candidate for one of two tracks.
  // Give each track an unmatched option instead of forcing a bad link.
  const int n=tracks_.size(),m=detections.size(),cols=m+n;
  constexpr double unmatched=.70;
  std::vector<double> error(n*m);
  for(int i=0;i<n;++i){
    const auto& o=tracks_[i];
    const auto expected=o.position(t);
    for(int j=0;j<m;++j){
      const auto& d=detections[j];
      // The first view after a blind interval can be near the edge
      // of the stationary association gate. Test a second, consistent
      // view against that tentative measurement as well. Do not use
      // the temporarily inflated safety envelope as an object size.
      const double size=o.parked()?o.anchor_radius:o.radius;
      double cost=(expected-d.p).norm()+.46*std::abs(size-d.radius);
      if(auto change=fragmentOffset(o,d.box,t)){
        // Score the visible edge against the predicted contour. Using
        // the cropped centroid for assignment can transfer the edge
        // to a spurious one-frame track beside the actual vehicle.
        cost=std::min(cost,.055+change->norm()+.18*cost);
      }
      bool allowed=!o.parked() || (o.anchor-d.p).squaredNorm()<=.46*.46;
      if(o.parked() && o.departing>0 && t-o.stamp<.24 &&
         o.last_extent>=size-.045 && d.radius>=size-.045 &&
         (d.p-o.anchor).dot(o.last_measurement-o.anchor)>0.){
        const double next=(d.p-o.last_measurement).norm();
        if(next<.045+1.85*(t-o.stamp)){
          // Prefer a simultaneous observation at the stationary anchor.
          cost=std::min(cost,.15+next+.46*std::abs(o.last_extent-d.radius));
          allowed=true;
        }
      }
      if(t-o.stamp>o.lifetime()+.04){
        // Reject an incompatible extent or reversal across the blind
        // interval. Prefer a fresh track for otherwise equal matches.
        if(std::abs(size-d.radius)>.28 || o.v.dot(d.p-o.p)<-.07) allowed=false;
        cost+=.060;
      }
      const bool possible=t>o.stamp && cost<unmatched && allowed;
      error[i*m+j]=possible?cost:2.;
    }
  }
  // Rectangular shortest augmenting paths. Rows are bounded by the
  // number of active tracks, including in a cluttered scan.
  std::vector<double> u(n+1),v(cols+1),slack(cols+1);
  std::vector<int> owner(cols+1),parent(cols+1);
  std::vector<unsigned char> visited(cols+1);
  for(int i=1;i<=n;++i){
    std::fill(slack.begin(),slack.end(),1.e6);
    std::fill(visited.begin(),visited.end(),0);
    int k=0;
    owner[0]=i;
    do {
      visited[k]=1;
      const int row=owner[k];
      double price=1.e6;
      int next=0;
      for(int j=1;j<=cols;++j) if(!visited[j]){
        const double cost=j<=m?error[(row-1)*m+j-1]:unmatched;
        const double r=cost-u[row]-v[j];
        if(r<slack[j]){slack[j]=r;parent[j]=k;}
        if(slack[j]<price){price=slack[j];next=j;}
      }
      for(int j=0;j<=cols;++j){
        if(visited[j]){u[owner[j]]+=price;v[j]-=price;}
        else slack[j]-=price;
      }
      k=next;
    } while(owner[k]!=0);
    do {
      owner[k]=owner[parent[k]];
      k=parent[k];
    } while(k);
  }
  // A second patch strictly inside an already matched moving contour
  // is still covered by that track. Do not start a competing stationary
  // track from it. A second broad detection or an outside edge is kept.
  std::vector<bool> contained(m+1);
  for(int j=1;j<=m;++j) if(owner[j]){
    const auto& track=tracks_[owner[j]-1];
    const auto shift=fragmentOffset(track,detections[j-1].box,t);
    if(!shift || shift->norm()>.035) continue;
    const V2 predicted=track.position(t);
    for(int k=1;k<=m;++k) if(!owner[k]){
      const auto& part=detections[k-1];
      if(part.radius>.35 || part.box.observations) continue;
      const auto extra=fragmentOffset(track,part.box,t);
      if(!extra || extra->norm()>.020) continue;
      const V2 far=(part.box.low-predicted).cwiseAbs().cwiseMax((part.box.high-predicted).cwiseAbs());
      if(far.norm()<track.radius-.025) contained[k]=true;
    }
  }
  for(int j=1;j<=m;++j){
    auto& d=detections[j-1];
    if(owner[j]) {
      auto& track=tracks_[owner[j]-1];
      const auto& face=d.box;
      const bool fragment=!face.observations && (face.high-face.low).squaredNorm()>1.e-7;
      const bool covered=fragment && track.shapeKnown() &&
          (track.box.low-face.low).maxCoeff()<.022 && (face.high-track.box.high).maxCoeff()<.022;
      if(covered){
        // A single visible face inside an established stationary box
        // confirms occupancy only. Interpreting its inferred centre as
        // displacement makes the object appear to leave as it is occluded.
        // Do not let a succession of such fragments grow the box.
        track.correct(track.anchor,track.anchor_radius,t);
        continue;
      }
      if(fragment && track.correctFragment(face,d.radius,t)) continue;
      // When a new face emerges from behind an edge, an apparently
      // moving midpoint can coexist with one stationary boundary. Dampen
      // only that velocity component in a young track. Never change the
      // measured outline or discard velocity along the other axis.
      V2 reveal=V2::Ones();
      if(face.observations && track.span_count && t-track.span_stamp<=.19 &&
         track.stamp==track.span_stamp && track.hits>1 && t-track.first<.95 && !track.parked()){
        const V2 expansion=face.high-face.low-track.observed_span;
        const V2 shift=d.p-track.last_measurement;
        for(int k=0;k<2;++k){
          const double change=std::abs(shift[k]);
          if(expansion[k]>.070 && std::abs(change-.5*expansion[k])<.026)
            reveal[k]=.28;
        }
      }
      track.correct(d.p,d.radius,t);
      track.v=track.v.cwiseProduct(reveal);
      track.observeBounds(d.box);
    } else if(!contained[j] && tracks_.size()<capacity){
      d.id=++serial_;
      tracks_.push_back(d);
    }
  }
}
std::vector<Track> Perception::active(double t) const {
  std::vector<Track> result;
  result.reserve(tracker_.tracks().size()+patches_.size());
  for(const auto& o:tracker_.tracks()) if(t-o.stamp<=o.lifetime()) result.push_back(o);
  for(const auto& [_,patch]:patches_){
    const auto& o=patch.obstacle;
    if(t-o.stamp<=o.lifetime()) result.push_back(o);
  }
  return result;
}
}  // namespace sentry
