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

// Bounded, scanner-centred grid for the local obstacle layer. Only
// foreground returns within 6.5 m enter this grid. With this range limit
// a one-cell neighbour lookup never touches an image boundary.
struct ForegroundGrid {
  static constexpr int n=210;
  static constexpr double res=.065;
  V2 ego;
  cv::Mat hits,labels;
  int count=0;

  ForegroundGrid(const V2& center,const std::vector<V2>& foreground)
    :ego(center),hits(n,n,CV_8U,cv::Scalar(0)){
    for(const auto& p:foreground){
      auto& value=hits.data[cell(p)];
      if(value<2) ++value;
    }
    label();
  }

  int cell(const V2& p) const {
    return int((p.y()-ego.y())/res+n/2)*n+int((p.x()-ego.x())/res+n/2);
  }
  int component(const V2& p) const {return labels.ptr<int>()[cell(p)];}

  void label(){
    cv::Mat mask;
    cv::dilate(hits,mask,cv::Mat());
    count=cv::connectedComponents(mask,labels,8,CV_32S);
  }

  // Dilation can attach a single range outlier to a dense face. A
  // stationary track retains the outermost echo for its entire life.
  // Delay isolated extensions by one exposure. Keep sparse groups and
  // repeated protrusions. Neither mapping nor registration is filtered.
  size_t filter(std::vector<V2>& foreground,std::vector<float>& heights,
                const std::vector<Track>& tracks,double stamp,
                const std::vector<V3>& previous,std::vector<V3>& lone,bool field){
    if(foreground.size()<24) return 0;
    size_t isolated=0;
    std::vector<int> size(count);
    std::vector<int> head(n*n,-1),next(foreground.size());
    for(int k=0;k<int(foreground.size());++k){
      const int i=cell(foreground[k]);
      ++size[labels.ptr<int>()[i]];
      next[k]=head[i];head[i]=k;
    }
    // Only a previously established, nearby parked surface can justify
    // dense filtering. Do not thin first sightings or moving cars.
    std::vector<V2> parked;
    std::vector<const Track*> frontal;
    for(const auto& o:tracks){
      // A square-on view can contain thousands of returns across the
      // front while hiding both sides. It cannot establish a box. Use
      // the same 3D neighbourhood test only for extensions of that
      // component, after several stopped exposures with no motion cue.
      if(field && o.id>0 && o.parked() && !o.shapeKnown() && !o.departing &&
         !o.unseen && o.split_axis<0 && o.hits>=9 && o.v.isZero() &&
         o.brake_hint.isZero() && o.last_step.norm()<.035 &&
         stamp-o.stamp>=.055 && stamp-o.stamp<=.15 &&
         (o.moving_stamp<0. || o.stamp-o.moving_stamp>.75) &&
         o.strip.observations>=600 && (o.p-ego).squaredNorm()<1.55*1.55){
        const V2 span=o.strip.high-o.strip.low;
        if(span.minCoeff()>.025 && span.minCoeff()<.165 &&
           span.maxCoeff()>.47 && span.maxCoeff()<.80 &&
           (o.p-.5*(o.strip.low+o.strip.high)).norm()<.36) frontal.push_back(&o);
      }
      if(!o.shapeKnown() || stamp-o.stamp>o.lifetime()) continue;
      // Use distance to the observed face for an established, nearby
      // parked car. Its centre can be outside the dense-return region
      // while its visible edge still has hundreds of hits per scan.
      const bool nearby=field && stamp>=o.stamp && !o.unseen && o.measured.observations>=5 &&
          stamp-o.stamp<=.20 && o.hits>=9 && o.radius<=.62 && o.brake_hint.isZero() &&
          (o.measured.high-o.measured.low).maxCoeff()<.85 &&
          (o.measured.low-ego).cwiseMax(ego-o.measured.high).cwiseMax(0.).norm()<1.55;
      if((o.p-ego).norm()<1.55 || nearby) parked.push_back(o.p);
    }
    int budget=1500000;
    const auto supported=[&](int i,int k,int points,bool dense){
      // Adjacent ground cells can hide an isolated echo well above a
      // low edge. For dense nearby faces check actual 3D distances.
      // On exhaustion keep the return. Never certify space by timeout.
      if(!dense && hits.data[i]>1) return true;
      int need=dense?2:1,visits=0;
      for(int step:{0,-1,1,-n,n,-n-1,-n+1,n-1,n+1}){
        for(int j=head[i+step];j>=0;j=next[j]){
          if(k==j) continue;
          if(++visits>2048 || --budget<=0 || points<80) return true;
          const double dz=dense?heights[j]-heights[k]:0.;
          const double radius=dense?.020:.060;
          if((foreground[j]-foreground[k]).squaredNorm()+dz*dz<radius*radius && --need==0)
            return true;
        }
      }
      return false;
    };
    std::vector<bool> remove(foreground.size());
    for(size_t k=0;k<foreground.size();++k){
      const auto& p=foreground[k];
      const int i=cell(p);
      const int points=size[labels.ptr<int>()[i]];
      const bool dense=(points>=360 && std::any_of(parked.begin(),parked.end(),
          [&](const V2& center){return (center-p).squaredNorm()<.78*.78;})) ||
          (points>=600 && std::any_of(frontal.begin(),frontal.end(),[&](const Track* o){
            const auto& s=o->strip;
            return (s.low-p).cwiseMax(p-s.high).maxCoeff()>.020 &&
                   (o->p-p).squaredNorm()<.78*.78 &&
                   component(.5*(s.low+s.high))==labels.ptr<int>()[i];
          }));
      // A dense scan may contain more than 96 isolated echoes. Reserve
      // the remaining bounded work for sparse protrusions near a parked
      // contour. Saturating either budget still keeps the return.
      const size_t capacity=field && dense?256:96;
      if(points>=24 && budget>0 && lone.size()<capacity && !supported(i,int(k),points,dense)){
        const V3 echo{p.x(),p.y(),heights[k]};
        lone.push_back(echo);
        const double repeat=dense?.022:.085;
        if(std::none_of(previous.begin(),previous.end(),
                       [&](const V3& q){return (dense?(q-echo).squaredNorm():
                           (q.head<2>()-p).squaredNorm())<repeat*repeat;})){
          ++isolated;
          remove[k]=true;
        }
      }
    }
    if(isolated){
      size_t kept=0;
      hits.setTo(0);
      for(size_t k=0;k<foreground.size();++k) if(!remove[k]){
        hits.data[cell(foreground[k])]=1;
        foreground[kept]=foreground[k];
        heights[kept++]=heights[k];
      }
      foreground.resize(kept);
      heights.resize(kept);
      label();
    }
    return isolated;
  }
};

// One previous, deskewed exposure may complete a single clipped
// background sector. Reject even one nearby direct return. Evaluate
// directions from the measured lidar origin of that exposure.
bool priorBackground(const Cloud& scan,const Pose& sensor,const V3& point){
  const Eigen::Vector3f echo=(sensor.inverse()*point).cast<float>();
  const float range=echo.norm();
  if(scan.empty() || !(range>.22f && range<.85f)) return false;
  const Eigen::Vector3f ray=echo/range;
  Eigen::Vector3f across=ray.cross(Eigen::Vector3f::UnitZ());
  if(across.squaredNorm()<.04f) return false;
  across.normalize();
  const Eigen::Vector3f up=ray.cross(across);
  int right=0,left=0,above=0,below=0;
  for(const auto& r:scan){
    if((r-echo).squaredNorm()<.08f*.08f) return false;
    const float depth=ray.dot(r);
    if(!(depth>range+.18f)) continue;
    const float x=r.dot(across),y=r.dot(up);
    if(!(x*x+y*y<.046f*.046f*depth*depth)) continue;
    right+=x>.004f*depth;left+=x<-.004f*depth;
    above+=y>.004f*depth;below+=y<-.004f*depth;
  }
  return std::min({right,left,above,below})>=6;
}

// A handful of short ranges projected onto the floor can connect
// across several decimetres. Look for direct counter-evidence in this
// exposure: rays travelling well beyond each echo on BOTH sides in
// azimuth and elevation. A single corroborating pair vetoes deferral.
// This test only concerns the first sighting of sparse, close groups.
bool isolatedInView(const World& w,const Motion& motion,const Cloud& scan,
                    const std::array<Eigen::Vector3f,12>& points,int hits,
                    const Cloud& earlier,const Pose& earlier_pose,double earlier_t){
  if(hits<4 || hits>int(points.size()) || scan.size()<4000 || scan.size()>24000 ||
     !(motion.velocity.norm()<.85 && motion.omega.norm()<1.5)) return false;
  const Pose lidar=motion.sensor.inverse();
  bool clipped=false;
  std::array<Eigen::Vector3f,12> rays;
  for(int i=0;i<hits;++i){
    V3 p=points[i].cast<double>();
    const int cell=w.cell(p.head<2>());
    if(cell<0) return false;
    p.z()+=w.terrain[cell].z;
    rays[i]=(lidar*p).cast<float>();
    if(!(rays[i].norm()>.22f && rays[i].norm()<.85f)) return false;
    for(int j=0;j<i;++j)
      if((rays[i]-rays[j]).squaredNorm()<.050f*.050f) return false;
  }
  for(int i=0;i<hits;++i){
    const float range=rays[i].norm();
    const Eigen::Vector3f ray=rays[i]/range;
    Eigen::Vector3f across=ray.cross(Eigen::Vector3f::UnitZ());
    if(across.squaredNorm()<.04f) return false;
    across.normalize();
    const Eigen::Vector3f up=ray.cross(across);
    int right=0,left=0,above=0,below=0,through=0;
    for(const auto& r:scan){
      const float depth=ray.dot(r);
      if(!(depth>range+.18f)) continue;
      const float x=r.dot(across),y=r.dot(up);
      if(!(x*x+y*y<.046f*.046f*depth*depth)) continue;
      right+=x>.004f*depth;left+=x<-.004f*depth;
      above+=y>.004f*depth;below+=y<-.004f*depth;
      if(++through>=8 && std::min({right,left,above,below})>=2) break;
    }
    if(through<8) return false;
    if(std::min({right,left,above,below})>=2) continue;
    // A group of at least eight mutually isolated points can include
    // one ray on the edge of the current field of view. It still needs
    // direct through-rays in three sectors and a complete background in
    // the last scan. Do not use history to fill a missing view.
    const int sides=(right>=4)+(left>=4)+(above>=4)+(below>=4);
    const double dt=motion.t-earlier_t;
    if(clipped || hits<8 || through<16 || sides!=3 || earlier.empty() ||
       dt<.075 || dt>.135 || (motion.sensor.p-earlier_pose.p).norm()>.12 ||
       motion.sensor.q.angularDistance(earlier_pose.q)>.16 ||
       !priorBackground(earlier,earlier_pose,motion.sensor*rays[i].cast<double>())) return false;
    clipped=true;
  }
  return true;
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
  isolated_last_.clear();isolated=0;
  pending_.clear();sparse_checks=0;sparse_prior_.clear();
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
  if(motion.t-stamp>.22){isolated_last_.clear();pending_.clear();}
  std::vector<V2> pending;
  int budget=2;
  std::vector<V3> lone;
  isolated=0;
  const double prior_t=stamp;
  stamp=motion.t;
  returns=foreground.size();
  std::erase_if(patches_,[&](const auto& it){
    const auto& patch=it.second.obstacle;
    return stamp-patch.stamp>patch.lifetime();
  });
  auto& found=detections_;
  found.clear();
  if(foreground.size()>=4) {
    ForegroundGrid grid(ego,foreground);
    isolated=grid.filter(foreground,heights,tracker_.tracks(),stamp,isolated_last_,lone,field_returns_);
    const int count=grid.count;
    struct Group {
      int hits=0,axis=0,parts=1,first=0,gap=-1,split_axis=-1;
      double cut=0.;
      V2 min=V2::Constant(100),max=V2::Constant(-100);
      double low=99,high=-99;
      std::array<Eigen::Vector3f,12> first_returns;
      void include(const V2& p,double h) {
        if(hits<int(first_returns.size())) first_returns[hits]={float(p.x()),float(p.y()),float(h)};
        ++hits;min=min.cwiseMin(p);max=max.cwiseMax(p);
        low=std::min(low,h);high=std::max(high,h);
      }
      bool hasSurface() const {
        // Dilating in the ground plane can join a chain of unrelated
        // short echoes at different heights into a robot-sized box. A
        // sparse, close component needs a small patch in 3D as well.
        if(hits>int(first_returns.size())) return true;
        for(int i=0;i<hits;++i){
          int neighbours=0;
          for(int j=0;j<hits;++j)
            if(i!=j && (first_returns[i]-first_returns[j]).squaredNorm()<.115f*.115f &&
               ++neighbours>=2) return true;
        }
        return false;
      }
    };
    std::vector<Group> groups(count);
    for(size_t k=0;k<foreground.size();++k){
      const auto& p=foreground[k];
      groups[grid.component(p)].include(p,heights[k]);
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
      auto& a=groups[grid.component(p)];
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
    // A diagonal pair can be wider in the direction across its
    // overlapping faces. Only change the split when individual returns
    // leave a measured gap with substantial support on both sides.
    struct Cut {
      int axis;
      double level,left=-100.,right=100.;
      int low=0,high=0;
      void observe(const V2& p){
        const double v=p[axis];
        if(v<level){left=std::max(left,v);++low;}
        else {right=std::min(right,v);++high;}
      }
    };
    std::vector<Cut> cuts;
    int total=count;
    for(auto& a:groups){
      if(a.hits<12) continue;
      const V2 span=a.max-a.min;
      a.axis=span.y()>span.x();
      if(span[a.axis]<.84) continue;
      a.first=total;
      a.parts=std::ceil(span[a.axis]/.79);
      total+=a.parts;
      a.cut=.5*(a.max[a.axis]+a.min[a.axis]);
      if(a.parts==2 && span.minCoeff()>.56 && span.maxCoeff()<1.28 && a.hits>=24){
        a.gap=int(cuts.size());
        for(int i:{a.axis,1-a.axis}) for(double f:{.5,.42,.58,.34,.66})
          cuts.push_back({i,a.min[i]+f*span[i]});
      }
      a.hits=0;
    }
    if(!cuts.empty()){
      for(const auto& p:foreground){
        const int start=groups[grid.component(p)].gap;
        if(start>=0) for(int k=start;k<start+10;++k) cuts[k].observe(p);
      }
      for(auto& a:groups) if(a.gap>=0){
        double best=.065;
        for(int k=a.gap;k<a.gap+10;++k){
          const auto& c=cuts[k];
          if(std::min(c.low,c.high)<12 || c.right-c.left<=best) continue;
          best=c.right-c.left;
          a.axis=c.axis;
          a.cut=c.level;
        }
      }
    }
    if(total>count){
      groups.resize(total);
      for(size_t k=0;k<foreground.size();++k){
        const auto& p=foreground[k];
        const auto& a=groups[grid.component(p)];
        if(a.parts<2) continue;
        const double u=(p[a.axis]-a.min[a.axis])/(a.max[a.axis]-a.min[a.axis]);
        const int piece=a.parts==2?int(p[a.axis]>=a.cut):std::clamp(int(u*a.parts),0,a.parts-1);
        auto& part=groups[a.first+piece];
        part.include(p,heights[k]);
        if(a.gap>=0) part.split_axis=a.axis;
      }
    }
    for(const auto& a:groups){
      if(a.hits<4) continue;
      const V2 span=a.max-a.min;
      // A beam edge can produce a few isolated returns in front of its row
      // of terrain cells. At close range a vehicle occupies multiple rings.
      if(((a.max+a.min)*.5-ego).squaredNorm()<2.6*2.6 &&
         ((a.hits<10 && span.norm()<.42) || !a.hasSurface())) continue;
      if(span.norm()<.06 && a.hits<12) continue;
      if(field_returns_ && a.hits<=12 && budget>0){
        const V2 patch=.5*(a.max+a.min);
        // Never thin established obstacles. One repeat suffices, even
        // when a moving target has displaced the footprint or a partial
        // view has changed its centre. On budget exhaustion keep it.
        const bool repeated=std::any_of(pending_.begin(),pending_.end(),
            [&](const auto& p){return (p-patch).squaredNorm()<.55*.55;});
        const auto& tracks=tracker_.tracks();
        if(!repeated && (patch-ego).squaredNorm()<1.2*1.2 &&
           std::none_of(tracks.begin(),tracks.end(),[&](const auto& o){
             return (o.p-patch).norm()<o.radius+.65;})){
          --budget;
          if(isolatedInView(w,motion,raw,a.first_returns,a.hits,sparse_prior_,sparse_pose_,prior_t)){
            pending.push_back(patch);
            ++sparse_checks;
            continue;
          }
        }
      }
      if(a.hits>foreground_shape[0]) foreground_shape={double(a.hits),a.low,a.high};
      V2 center=.5*(a.max+a.min);
      // A visible face underestimates the occupied volume. Extend the box
      // away from the scanner before inflating by the ego footprint.
      const V2 dir=(center-ego).normalized();
      V2 hidden=(V2::Constant(std::clamp(.9*span.maxCoeff(),.16,.48))-span).cwiseMax(0.);
      center+=.5*hidden.cwiseProduct(dir);
      const double radius=std::clamp(.5*(span+hidden).norm()+.07,.20,.88);
      found.push_back({0,1,center,V2::Zero(),radius,stamp,stamp});
      found.back().split_axis=a.split_axis;
      if(field_returns_ && a.split_axis<0) found.back().strip={a.min,a.max,a.hits};
      if(field_returns_ && a.parts==1 && a.split_axis<0 && a.hits>=240 &&
         span.maxCoeff()<=.80 && (center-ego).squaredNorm()<1.75*1.75 &&
         &a-groups.data()<count){
        const int label=int(&a-groups.data());
        std::vector<V2> points;
        points.reserve(a.hits);
        for(const auto& q:foreground) if(grid.component(q)==label) points.push_back(q);
        found.back().profile=FaceProfile::measure(points,ego);
      }
      // Opposing-face support must extend in both directions. Preserve
      // the unobserved side of a vehicle just as for the disk above.
      found.back().box={a.min,a.max,0};
      found.back().measured={a.min,a.max,int(a.hits>=12 && span.minCoeff()>.37 &&
                                             span.maxCoeff()>.45)};
      if(a.hits>=8 && span.minCoeff()>.24 && span.maxCoeff()>.34){
        const V2 half=.5*(span+hidden);
        found.back().box={center-half,center+half,1};
      }
    }
  }
  if(field_returns_ && raw.size()>=4000 && raw.size()<=24000 &&
     motion.velocity.norm()<.85 && motion.omega.norm()<1.5){
    sparse_prior_=raw;
    sparse_pose_=motion.sensor;
  } else sparse_prior_.clear();
  pending_=std::move(pending);
  isolated_last_=std::move(lone);
  tracker_.match(found,stamp,field_returns_);
  occupied_.observe(w,raw,motion,tracker_.tracks());
}

void OccupancyHistory::observe(const World& world,const Cloud& raw,const Motion& m,
                               const std::vector<Track>& tracks){
  const V3 origin=m.sensor.p;
  // Two consistent views behind a foreground vehicle may be all that
  // survives a crossing. Protect that patch during the next blind turn
  // without identifying it as parked or extrapolating its speed.
  const auto screened=[&](const Track& o){
    if(o.hits<2 || o.hits>=4 || o.step_dt<.05 || o.step_dt>.18 ||
       o.last_step.norm()>.055 || o.v.norm()>.20 || o.last_extent<.30 ||
       o.last_extent>.60 || o.split_axis>=0) return false;
    const V2 ray=o.p-origin.head<2>();
    const double range=ray.norm();
    if(range<1.1 || range>4.5) return false;
    const V2 axis=ray/range;
    for(const auto& front:tracks){
      if(front.id==o.id || front.surface() || front.unseen || front.hits<4 ||
         m.t<front.stamp || m.t-front.stamp>.18 || front.radius<.30 || front.radius>.68)
        continue;
      const V2 delta=front.position(m.t)-origin.head<2>();
      const double along=delta.dot(axis);
      if(along>.45 && along<range-.55 && std::abs(delta.dot(normal(axis)))<front.radius+.08)
        return true;
    }
    return false;
  };
  // A last glimpse of a corner often moves sideways as the scanner
  // turns away. Keep the last broad return separately from the motion
  // estimator. It must never create a measurement or alter association.
  for(const auto& o:tracks){
    if(o.stamp!=m.t || o.surface() || o.unseen) continue;
    const bool brief=o.hits<4;
    if(brief?!screened(o):(m.t-o.first<.25 || o.last_extent<.32 || o.last_extent>.68))
      continue;
    auto found=std::find_if(areas_.begin(),areas_.end(),
                            [&](const auto& a){return a.body.id==o.id;});
    if(found==areas_.end()){
      if(areas_.size()>=24) continue;
      found=areas_.emplace(areas_.end());
    } else if(found->body.hits>=4 && o.last_extent<found->body.radius-.050 &&
              m.t-found->body.stamp<.34 &&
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
    // A single visible side can displace the centroid by half a car
    // width. Remove this extra reserve once a regular track takes over.
    found->body.radius=std::max(brief?.56:.38,o.radius);
    found->body.box={};
    found->body.unseen=true;
    found->cleared_at=-1.;
  }
  const auto rotation=m.sensor.q.toRotationMatrix();
  std::erase_if(areas_,[&](Area& a){
    const auto& o=a.body;
    const double age=m.t-o.stamp;
    if(age>a.lifetime()) return true;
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
    if(t<a.body.stamp || t-a.body.stamp>a.lifetime()) continue;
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
  brake_hint.setZero();
  if(hits>=5 && consecutive && dt>.045 && step_dt>.045 && extent>=.30 && resize<.080 &&
     delta.norm()<.165 && last_step.norm()<.165){
    // During a departure the centre can jitter transversely as more
    // faces come into view. Require two consistent steps per component.
    for(int k=0;k<2;++k){
      const double a=delta[k]/dt,b=last_step[k]/step_dt;
      if(a*b>0. && std::min(std::abs(a),std::abs(b))>.22 && std::abs(a-b)<.55)
        brake_hint[k]=.5*(a+b);
    }
    brake_hint=bounded(brake_hint,.95);
  }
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
  // On a moving vehicle the tilted scanner can continue to see
  // only one corner after losing the full silhouette. For a short
  // interval keep projecting onto the last broad span, provided the
  // measured edge and the incoming motion still agree. No renewal of
  // the original span or of the last observed translation is implied.
  const auto aligned_edge=[&]{
    if(o.strip.observations<30 || o.span_count<2 || t-o.span_stamp>1.07 ||
       o.moving_stamp<0. || t-o.moving_stamp>1.07 || o.unseen ||
       dt<.055 || dt>.145 || o.hits<9 ||
       o.observed_span.minCoeff()<.38 || o.observed_span.maxCoeff()>.78) return false;
    const int k=std::abs(o.inbound.x())>=std::abs(o.inbound.y())?0:1;
    const int j=1-k;
    const V2 span=face.high-face.low;
    if(std::abs(o.inbound[k])<.48 || std::abs(o.inbound[j])>.18 ||
       std::abs(o.v[j])>.16 || o.inbound[k]*o.v[k]<.20 ||
       span[k]<.095 || span[k]>.80*o.observed_span[k] || span[j]<0. || span[j]>.16) return false;
    const V2 half=.5*o.observed_span,predicted=o.position(t);
    const double ahead=o.v[k]>0.?face.high[k]-half[k]:face.low[k]+half[k];
    return std::abs(ahead-predicted[k])<.080 &&
           std::min(std::abs(face.high[j]-predicted[j]-half[j]),
                    std::abs(face.low[j]-predicted[j]+half[j]))<.052;
  };
  if(o.parked() || o.surface() || o.hits<4 || (o.span_count<2 && !recent) ||
     (t-o.span_stamp>.46 && !aligned_edge()) ||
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
  brake_hint.setZero();
  last_step.setZero();step_dt=0.;last_measurement=p;last_extent=extent;
  quiet=departing=0;box={};measured={};this->face={};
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

V2 Track::Edges::update(const Bounds& sample,const Bounds& history,double t) {
  if(!sample.observations || (sample.high-sample.low).minCoeff()<.37 ||
     (sample.high-sample.low).maxCoeff()>.85 || t<=end){
    *this={};return V2::Zero();
  }
  V2 speed=V2::Zero();
  if(history.observations>=5 && begin>=0. && end-begin>.045 && end-begin<.16 &&
     t-end>.045 && t-end<.16){
    for(int k=0;k<2;++k) for(int sign:{-1,1}){
      const auto near=[&](const Bounds& b){return sign>0?b.high[k]:-b.low[k];};
      const auto far=[&](const Bounds& b){return sign>0?b.low[k]:-b.high[k];};
      const double first=near(previous)-near(older),last=near(sample)-near(previous);
      const double opposite=far(sample)-far(older);
      // Require two forward steps, extension beyond the entire parked
      // outline, and motion of the opposite edge. A larger view of one
      // stationary face or a single outlier must not launch a track.
      if(first<.015 || last<.018 || first+last<.050 || first>.11 || last>.11 ||
         near(sample)-near(history)<.018 || opposite<.012 ||
         std::abs(opposite-first-last)>.045) continue;
      speed[k]=sign*(first+last)/(t-begin);
    }
  }
  older=previous;previous=sample;begin=end;end=t;
  return bounded(speed,1.1);
}

void Track::observeBounds(const Bounds& view,const Bounds* returns) {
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
  if(!parked()) {box={};measured={};face={};edges={};return;}
  const auto motion=edges.update(returns && split_axis<0?*returns:Bounds{},measured,stamp);
  if(!departing && hits>=8 && !unseen && !surface() && last_extent>=anchor_radius-.045 &&
     motion.squaredNorm()>.22*.22 && last_step.dot(motion)>.010*motion.norm() &&
     (last_measurement-anchor).dot(motion)>.024*motion.norm()){
    // The near edge can advance before the centroid leaves the parking
    // filter's dead band. Require agreement with the actual centroid.
    p=last_measurement;v=motion;
    // The parked estimate can use a surviving corner, whereas the
    // first moving measurement uses the midpoint of both visible
    // edges. Do not differentiate that change of origin on the next
    // scan. Require the same dense outside edge, a previously anchored
    // centre and a missing opposite end. Preserve the measured centre,
    // the full disk, the braking hint and both longitudinal steps.
    if(id>0 && hits>=12 && measured.observations>=6 && step_dt>=.055 && step_dt<=.15 &&
       std::min(previous_strip.observations,strip.observations)>=200){
      for(int k:{0,1}){
        if(motion[k]!=0. || std::abs(last_step[k])<.055 ||
           std::abs(p[k]-last_step[k]-anchor[k])>.045) continue;
        const bool low=last_step[k]<0.;
        const auto edge=[&](const Bounds& b){return low?-b.low[k]:b.high[k];};
        const auto far=[&](const Bounds& b){return low?b.high[k]:-b.low[k];};
        const double offset=edge(strip)-(low?-anchor[k]:anchor[k]);
        const double step=edge(strip)-edge(previous_strip);
        if(offset>=.21 && offset<=.39 && std::abs(edge(measured)-edge(strip))<=.035 &&
           far(measured)-far(strip)>=.085 && std::abs(step)<=.012)
          last_step[k]=low?-step:step;
      }
    }
    quiet=0;box={};measured={};face={};edges={};return;
  }
  if(departing){
    measured={};edges={};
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
  // The completed box includes a guess about the hidden side of a
  // cropped scan. Keep the union of actual returns separately. Only
  // broad views build confidence; fragments may still expand the union.
  const Bounds raw=returns && !(returns->high-returns->low).isZero()?*returns:
                   Bounds{view.low,view.high,0};
  if(!box.observations || (measured.high-measured.low).isZero()) measured=raw;
  else {
    measured.low=measured.low.cwiseMin(raw.low);
    measured.high=measured.high.cwiseMax(raw.high);
    measured.observations+=raw.observations;
  }
  if(!box.observations){box=view;return;}
  // Never shrink around a later, partially hidden centroid.
  box.low=box.low.cwiseMin(view.low);
  box.high=box.high.cwiseMax(view.high);
  box.observations+=view.observations;
}

// When a moving vehicle presents only a long thin side, the high
// return from one wheel or a corner can translate the inferred centre
// across the direction of travel. Require a common measured edge on
// both exposures and a coherent displacement along the other axis.
// The current disk can grow but never shrink around the visible points.
static V2 movingStrip(const Track& car,const Track& d,double t,V2 center){
  const double dt=t-car.stamp;
  if(car.id<=0 || car.hits<8 || car.unseen || car.parked() || car.departing ||
     dt<.055 || dt>.15 || car.strip.observations<40 || d.strip.observations<40 ||
     car.v.norm()<.24 || car.v.norm()>1.55 ||
     car.last_extent<.33 || d.radius<.33) return center;
  const V2 size=d.strip.high-d.strip.low,prior=car.strip.high-car.strip.low;
  if(size.maxCoeff()>.83 || prior.maxCoeff()>.83) return center;
  const int k=std::abs(car.v.x())>std::abs(car.v.y())?1:0;
  // A departing vehicle may still have two long sides as the
  // lateral silhouette starts to collapse. A centroid difference
  // would turn a straight departure toward the withdrawing robot.
  // Require both ends to advance along the motion axis, a previously
  // broad view, and the same transverse edge in two dense exposures.
  // Keep the longitudinal measurement, all returns and the full disk.
  const int j=1-k;
  // A sudden width change can invalidate the previous centroid
  // interval. Continue from the edge only for two dense returns
  // with a recent full step on the other axis. Do not reinstate
  // step_dt or use a missing centroid interval to estimate speed.
  const bool cropped=car.step_dt==0. && car.hits>=12 && prior[k]<.56 &&
      std::abs(car.last_step[j])>.038 && std::abs(car.last_step[j])<.115 &&
      std::min(car.strip.observations,d.strip.observations)>=350 &&
      std::abs(car.p[k]-car.last_measurement[k])<.025;
  // When the far side disappears altogether, the box midpoint
  // no longer represents the centre. Retain the transverse centre
  // from the surviving outside edge, only while both longitudinal
  // ends continue advancing and the previous centre is still valid.
  const bool edge=prior[k]>=.20 && prior[k]<.42 && size[k]>=.058 && car.hits>=12 &&
      std::abs(car.last_measurement[k]-car.p[k])<.024 &&
      car.strip.observations>=320 && d.strip.observations>=220;
  // At the onset of motion the filtered speed can lag the last
  // displacement. A narrow, dense strip still has two advancing
  // longitudinal ends. Require both to corroborate that displacement
  // before retaining the measured lateral offset from the near edge.
  const bool starting=edge && car.step_dt>=.055 && car.step_dt<=.15 &&
      std::abs(car.last_step[j])>=.038 && std::abs(car.last_step[k])<.012 &&
      std::abs(car.v[k])<.060 && car.last_step[j]*car.v[j]>0. &&
      std::abs(d.strip.low[j]-car.strip.low[j]-car.last_step[j])<.024 &&
      std::abs(d.strip.high[j]-car.strip.high[j]-car.last_step[j])<.024;
  if(size[j]>=.39 && prior[j]>=.39 && (edge || (size[k]>=.16 && prior[k]>=.42)) &&
     prior[k]-size[k]>.095 && std::min(car.strip.observations,d.strip.observations)>=120 &&
     (cropped || starting || (car.v.norm()>=.30 && car.step_dt>=.055 && car.step_dt<=.15)) &&
     std::abs(car.v[k])<.15 &&
     std::abs(car.last_step[k])<.033 && car.last_step[j]*car.v[j]>.010 &&
     std::abs(car.last_measurement[k]-car.p[k])<.038){
    const V2 low=d.strip.low-car.strip.low,high=d.strip.high-car.strip.high;
    const double common=std::abs(low[k])<std::abs(high[k])?low[k]:high[k];
    const double drift=center[k]-car.last_measurement[k];
    const bool near_low=std::abs(low[k])<std::abs(high[k]);
    const double side=near_low?car.strip.low[k]-car.last_measurement[k]:
                               car.strip.high[k]-car.last_measurement[k];
    const bool consistent=edge?
        (std::abs(side)>.21 && std::abs(side)<.39 && drift*side>0. &&
         std::abs(drift)<.22 && std::abs(common)<.020):
        std::abs(drift-.5*(low[k]+high[k]))<.047;
    if(consistent && std::abs(common)<.030 && std::abs(drift)>.035 &&
       car.v[j]*low[j]>.005 && car.v[j]*high[j]>.005 &&
       std::max(std::abs(low[j]),std::abs(high[j]))<.16 &&
       std::abs(low[j]-high[j])<.046 && (center[j]-car.last_measurement[j])*car.v[j]>.005){
      center[k]=car.last_measurement[k]+common;
      return center;
    }
  }
  if(t-car.moving_stamp>.82 || car.v.norm()<.30) return center;
  if(std::abs(car.v[k])>.21 || std::abs(car.inbound[k])>.24 ||
     size[1-k]<.38 || prior[1-k]<.38 || std::min(size[k],prior[k])>.40 ||
     std::abs(car.last_step[k])>.062 || std::abs(center[k]-car.last_measurement[k])<.030)
    return center;
  const double ahead=(center[1-k]-car.last_measurement[1-k])/dt;
  if(ahead*car.v[1-k]<-.015 || std::abs(ahead-car.v[1-k])>1.2) return center;
  const double lo=d.strip.low[k]-car.strip.low[k],hi=d.strip.high[k]-car.strip.high[k];
  const double common=std::abs(lo)<std::abs(hi)?lo:hi;
  if(std::abs(common)>.024 || std::abs(hi-lo)<.034 ||
     std::abs(car.p[k]-car.last_measurement[k])>.05) return center;
  center[k]=car.last_measurement[k]+common;
  return center;
}

// A chassis can stay still as one end of its silhouette disappears
// out of the scanner's low sector. Measure translation of that axis
// from the *same visible edge* in consecutive views. The other axis,
// all actual extrema (including extensions) and the uncensored strips
// used to recognize a departure are independent of this correction.
static V2 stripCentre(const Track& car,const Track& d,double t){
  const auto& prior=car.strip;
  const auto& now=d.strip;
  if(!car.shapeKnown() || car.measured.observations<5 || car.hits<9 || car.unseen ||
     t-car.stamp<.055 || t-car.stamp>.15 || prior.observations<12 || now.observations<12 ||
     (car.measured.low-now.low).maxCoeff()>.022 || (now.high-car.measured.high).maxCoeff()>.022)
    return d.p;
  const V2 size=car.measured.high-car.measured.low;
  const V2 span=now.high-now.low;
  if(size.minCoeff()<.40 || size.maxCoeff()>.80) return d.p;
  for(int i:{0,1}){
    const int j=1-i;
    if(span[i]<.11 || size[i]-span[i]<.095 || span[j]<.38 ||
       std::abs(size[j]-span[j])>.070 || std::abs(prior.low[j]-now.low[j])>.040 ||
       std::abs(prior.high[j]-now.high[j])>.040) continue;
    const bool near=(now.low[i]-car.measured.low[i])<(car.measured.high[i]-now.high[i]);
    const double edge=near?now.low[i]:now.high[i];
    const double last=near?prior.low[i]:prior.high[i];
    const double reference=near?car.measured.low[i]:car.measured.high[i];
    const double drift=std::max(std::abs(edge-reference),std::abs(last-reference));
    if(std::abs(edge-last)>.015) continue;
    V2 center=d.p;
    if(drift<=.030) center[i]=car.anchor[i]+(edge-reference);
    else {
      // An isolated earlier return can sit outside a densely observed
      // stationary edge. Accept only a crop of the far side, with the
      // same near edge in consecutive dense exposures. Keep the entire
      // measured union for clearance and the raw normal displacement.
      // Lost width is incremental only while the scan is clipping
      // more of the car. Once both sweeps see only the same narrow
      // side, keep using that edge while it is stationary. The last
      // centre must already have been anchored and the far edge must
      // remain well inside the measured car on both exposures.
      const double previous=prior.high[i]-prior.low[i];
      const bool cropped=std::max(span[i],previous)<size[i]-.225 &&
          std::abs(car.last_measurement[i]-car.anchor[i])<.015 &&
          std::abs(edge-last)<.005 && std::abs(car.last_step[i])<.015;
      if(std::min(prior.observations,now.observations)<180 || drift>.046 ||
         std::abs(edge-last)>.006 || (previous-span[i]<.080 && !cropped) ||
         car.measured.observations<8 ||
         std::abs(edge-car.anchor[i])<.225 || std::abs(edge-car.anchor[i])>.37 ||
         (near?edge-reference:reference-edge)<0.) continue;
      center[i]=car.anchor[i]+(edge-last);
    }
    return center;
  }
  return d.p;
}

namespace {
// Near the centre of a crossing, looking squarely at the moving side
// can hide its rear edge. A return in front of that side enlarges the
// footprint but is not a normal velocity measurement. Only replace
// that component if the same densely sampled plane survives, the
// extra depth is sparse and the motion of both ends agrees.
struct MovingSide {
  int axis=-1;
  double position=0.,speed=0.,step=0.;
  void apply(Track& car) const {
    if(axis<0 || car.parked()) return;
    car.p[axis]=car.last_measurement[axis]=position;
    car.last_step[axis]=step;
    car.v[axis]=speed;
    const V2 far=(car.strip.low-car.p).cwiseAbs().cwiseMax((car.strip.high-car.p).cwiseAbs());
    car.radius=std::max(car.radius,far.norm()+.070);
  }
};
MovingSide movingSide(const Track& o,const Track& d,double t){
  const double dt=t-o.stamp;
  const int k=o.profile.axis,sign=o.profile.sign;
  if(k<0 || k>1 || (sign!=1 && sign!=-1) || k!=d.profile.axis || sign!=d.profile.sign ||
     !std::isfinite(o.profile.plane) || !std::isfinite(d.profile.plane) ||
     o.id<=0 || o.hits<9 || o.unseen || o.parked() || o.departing ||
     !(dt>=.055 && dt<=.15) || std::min(o.strip.observations,d.strip.observations)<600 ||
     !o.p.allFinite() || !o.v.allFinite()) return {};
  const int j=1-k;
  const double low=d.strip.low[j]-o.strip.low[j],high=d.strip.high[j]-o.strip.high[j];
  const double far=sign>0?d.strip.high[k]:-d.strip.low[k];
  const double step=sign*(d.profile.plane-o.profile.plane);
  const double face=o.profile.plane-sign*o.p[k];
  if(!(face>.14 && face<.34 && far-d.profile.plane>.095 && far-d.profile.plane<.34 &&
       std::abs(step)<.012 && std::abs(o.v[k])<.14)) return {};
  // A shuttle can come to rest with only the near face visible. One
  // isolated extension then shifts the inferred centre twice and can
  // restart the reversal timer on an axis perpendicular to the lane.
  // Require agreement of the plane, the far edge and both ends during
  // the short transition to rest. Keep the uncensored outline, brake
  // hint and all normal criteria for a stationary track.
  const double back=sign>0?d.strip.low[k]-o.strip.low[k]:d.strip.high[k]-o.strip.high[k];
  const double prior=sign>0?o.strip.high[k]:-o.strip.low[k];
  if(o.quiet>=2 && o.v.isZero() && o.brake_hint.isZero() &&
     o.moving_stamp>=0. && t-o.moving_stamp>=.25 && t-o.moving_stamp<=1.35 &&
     std::abs(o.inbound[k])<.14 && std::abs(o.inbound[j])>.35 &&
     o.step_dt>=.055 && o.step_dt<=.15 && o.last_step.norm()<.025 &&
     o.strip.high[k]-o.strip.low[k]<.16 && o.strip.high[j]-o.strip.low[j]>.46 &&
     std::abs(prior-o.profile.plane)<.055 && std::abs(step)<.009 &&
     std::max({std::abs(back),std::abs(low),std::abs(high)})<.018)
    return {k,o.p[k]+step,.5*step/dt,step};
  if(o.span_count<2 || t-o.span_stamp>.45 || o.observed_span.minCoeff()<.37 ||
     !(std::abs(o.v[j])>.35 &&
       std::abs(o.v[j])<1.30 && low*o.v[j]>.011 && high*o.v[j]>.011 &&
       std::abs(low-high)<.032 && std::abs(.5*(low+high)-dt*o.v[j])<.055)) return {};
  return {k,o.p[k]+step,.5*(o.v[k]+step/dt),step};
}

// A formerly parked car can start moving just as a scanner sweep
// hides its far side. At the transition out of the parked filter the
// midpoint jump would then look like a fast diagonal departure. The
// same visible edge in two dense scans provides an independent lateral
// speed, provided both longitudinal ends and the previous displacement
// agree. Keep the full current footprint and the original brake hint.
struct DepartureEdge {
  int lateral=-1;
  double velocity=0.,advance=0.,offset=0.;
  bool correct(Track& car) const {
    if(lateral<0 || car.parked() || !(car.v[lateral]*offset>0.) ||
       !(std::abs(car.v[lateral])>std::abs(velocity)+.14) ||
       !(car.v[1-lateral]*advance>.005)) return false;
    car.v[lateral]=velocity;
    return true;
  }
};
DepartureEdge departingEdge(const Track& o,const Track& d,double t){
  const double dt=t-o.stamp;
  if(!o.parked() || o.unseen || o.hits<12 || o.id<=0 ||
     !(dt>=.055 && dt<=.15 && o.step_dt>=.055 && o.step_dt<=.15) ||
     !(o.anchor_radius>=.36 && o.anchor_radius<=.60) ||
     std::min(o.strip.observations,d.strip.observations)<200 ||
     !o.anchor.allFinite() || !o.last_step.allFinite() || !d.p.allFinite()) return {};
  const V2 before=o.strip.high-o.strip.low,after=d.strip.high-d.strip.low;
  const V2 low=d.strip.low-o.strip.low,high=d.strip.high-o.strip.high;
  if(!before.allFinite() || !after.allFinite() || !low.allFinite() || !high.allFinite()) return {};
  for(int k:{0,1}){
    const int j=1-k;
    if(before[j]<.39 || after[j]<.39 || std::max(before[j],after[j])>.74 ||
       before[k]<.085 || before[k]>.55 || after[k]<.065 ||
       std::abs(o.last_step[j])<.022 ||
       std::max(std::abs(low[j]),std::abs(high[j]))>.115 ||
       std::abs(low[j]-high[j])>.030 || low[j]*o.last_step[j]<=.0006 ||
       high[j]*o.last_step[j]<=.0006) continue;
    // A departing vehicle can lose its far corner just as an isolated
    // return extends its near one. Require the same edge across three
    // dense views and two complete advances along the other axis.
    // Only the transverse speed can be corrected. The original centre,
    // the braking hint and the radius covering every return remain.
    const auto& prior=o.previous_strip;
    if(d.profile.axis==j && o.departing &&
       std::min({prior.observations,o.strip.observations,d.strip.observations})>=600){
      const V2 u=o.strip.low-prior.low,v=o.strip.high-prior.high;
      for(int i:{0,1}){
        const double x=d.profile.inside[i];
        if(!std::isfinite(x)) continue;
        const double mid=i?o.strip.high[k]:o.strip.low[k];
        const double first=i?prior.high[k]:prior.low[k];
        const double edge=mid-o.anchor[k],shift=d.p[k]-o.anchor[k];
        if((i?edge:-edge)<.21 || std::abs(edge)>.39 || shift*edge<=0. ||
           std::abs(shift)<.085 || std::abs(shift)>.32 ||
           std::abs(x-mid)>.010 || std::abs(mid-first)>.010 || std::abs(x-first)>.012 ||
           (i?low[k]:-high[k])<.020 || (i?high[k]:-low[k])<.035 ||
           std::abs(u[j]-v[j])>.03 || std::max(std::abs(u[j]),std::abs(v[j]))>.115 ||
           u[j]*low[j]<.0006 || v[j]*high[j]<.0006) continue;
        return DepartureEdge{k,(x-first)/(dt+o.step_dt),.5*(low[j]+high[j]),edge};
      }
    }
    const bool left=std::abs(low[k])<std::abs(high[k]);
    const double edge=(left?o.strip.low[k]:o.strip.high[k])-o.anchor[k];
    const double move=left?low[k]:high[k],shift=d.p[k]-o.anchor[k];
    if(std::abs(edge)<.21 || std::abs(edge)>.39 ||
       (left?edge:-edge)>=0. || shift*edge<=0. ||
       std::abs(shift)<.085 || std::abs(shift)>.32) continue;
    if(std::abs(move)<=.012 && before[k]-after[k]>=.044)
      return DepartureEdge{k,move/dt,.5*(low[j]+high[j]),edge};
    // A small step of the surviving corner can coincide with two
    // consecutive crops. In that case measure the edge over both
    // intervals. Both ends must advance twice and the other corner
    // must disappear progressively. Never average a genuine side step.
    const auto& first=o.previous_strip;
    if(!o.departing || std::min({first.observations,o.strip.observations,d.strip.observations})<350 ||
       !first.low.allFinite() || !first.high.allFinite() ||
       before[k]-after[k]<.025 || std::abs(move)>.020) continue;
    const V2 old=first.high-first.low;
    const V2 u=o.strip.low-first.low,v=o.strip.high-first.high;
    const double earlier=left?u[k]:v[k];
    if(old[k]-before[k]<.045 || old[k]-after[k]<.095 || old[k]>.76 ||
       old[j]<.39 || old[j]>.74 || std::abs(earlier)>.015 ||
       std::abs(move+earlier)>.017 || std::abs(u[j]-v[j])>.024 ||
       std::max(std::abs(u[j]),std::abs(v[j]))>.10 ||
       std::min(std::abs(low[j]),std::abs(high[j]))<.035 ||
       std::min(std::abs(u[j]),std::abs(v[j]))<.012 ||
       u[j]*low[j]<=0. || v[j]*high[j]<=0.) continue;
    return DepartureEdge{k,(move+earlier)/(dt+o.step_dt),.5*(low[j]+high[j]),edge};
  }
  return {};
}
} // namespace

// The first complete silhouettes after an occlusion can translate
// together while the filtered speed is still catching up. Two advances
// along the old lane, the second supported by both ends of a broad car,
// prove new movement. Renew only the reverse-lane guard, never the
// measured velocity or the observation time. A cropped corner, a wider
// silhouette or just the passage of time cannot renew the reservation.
static bool resumedLane(const Track& car,const Track& d,double t){
  const double dt=t-car.stamp;
  const double age=t-car.moving_stamp;
  if(car.id<=0 || car.unseen || car.parked() || car.hits<7 || car.moving_stamp<0. ||
     age<.42 || age>2.55 || dt<.055 || dt>.15 || car.inbound.norm()<.38 ||
     car.strip.observations<12 || d.strip.observations<12 ||
     (car.strip.high-car.strip.low).minCoeff()<.37 ||
     (d.strip.high-d.strip.low).minCoeff()<.37) return false;
  const V2 lane=car.inbound.normalized(),low=d.strip.low-car.strip.low,high=d.strip.high-car.strip.high;
  const V2 step=car.last_step;
  if(step.dot(lane)<.024 || step.norm()>.18 || step.dot(lane)<.82*step.norm() ||
     (high-low).norm()>.042 || car.v.dot(lane)<.10) return false;
  // Close to a turn the car slows while the scanner is revealing
  // the far edge again. The two corner speeds can then straddle the
  // movement threshold. On two dense, nearly congruent silhouettes
  // use their mean, still requiring independent forward progress
  // by both corners. This renews a veto, never a velocity estimate.
  const bool dense=std::min(car.strip.observations,d.strip.observations)>=360 &&
      (high-low).norm()<.025 && .5*(low+high).dot(lane)>.36*dt &&
      step.dot(lane)>.038;
  for(const auto& move:{low,high})
    if(move.dot(lane)<std::max(.027,(dense?.27:.34)*dt) || move.norm()>1.65*dt ||
       move.dot(lane)<.82*move.norm()) return false;
  return true;
}

// The edge of the low sector can cut one parked face into two small
// patches. Only combine them after seeing the whole body, possibly
// through one intervening full-width side. Both must still be covered
// by its disk and lie on the same
// previously measured side. Neither patch counts as a broad exposure.
static bool sameParkedSide(const Track& o,const Track& a,const Track& b,double t){
  if(!o.shapeKnown() || o.unseen || o.split_axis>=0 || o.measured.observations<5 ||
     o.hits<10 || !o.brake_hint.isZero() || !(t-o.stamp>=.055 && t-o.stamp<=.145) ||
     o.strip.observations<240 ||
     !(o.radius>=.36 && o.radius<=.60)) return false;
  const V2 span=o.strip.high-o.strip.low;
  const bool whole=span.minCoeff()>=.37;
  if(!whole && !(o.previous_strip.observations>=240 &&
       (o.previous_strip.high-o.previous_strip.low).minCoeff()>=.37 &&
       o.span_count>=2 && t-o.span_stamp>=.11 && t-o.span_stamp<=.25)) return false;
  const auto small=[&](const Track& d){
    if(d.split_axis>=0 || d.box.observations || d.strip.observations<15 ||
       d.strip.observations>180 || d.radius>.27 ||
       !d.box.low.allFinite() || !d.box.high.allFinite()) return false;
    const V2 size=d.box.high-d.box.low;
    const V2 far=(d.box.low-o.p).cwiseAbs().cwiseMax((d.box.high-o.p).cwiseAbs());
    return size.minCoeff()>=0. && size.maxCoeff()<.23 && far.norm()<o.radius-.024 &&
           (o.box.low-d.box.low).maxCoeff()<=.010 && (d.box.high-o.box.high).maxCoeff()<=.010;
  };
  if(!small(a) || !small(b)) return false;
  const V2 low=a.box.low.cwiseMin(b.box.low),high=a.box.high.cwiseMax(b.box.high);
  for(int k:{0,1}){
    const int u=1-k;
    const double gap=std::max(a.box.low[u]-b.box.high[u],b.box.low[u]-a.box.high[u]);
    if(gap<.04 || gap>.34 || high[k]-low[k]>.105 || high[u]-low[u]<.32) continue;
    if(!whole && !(span[u]>=.50 && span[k]<=.14 && low[u]>=o.strip.low[u]-.075 &&
                   high[u]<=o.strip.high[u]+.075)) continue;
    const auto onSide=[&](double x,double y,double edge){
      return std::max(std::abs(x-edge),std::abs(y-edge))<.043;
    };
    if((onSide(a.box.low[k],b.box.low[k],o.measured.low[k]) &&
        (whole || std::abs(o.strip.low[k]-o.measured.low[k])<.035)) ||
       (onSide(a.box.high[k],b.box.high[k],o.measured.high[k]) &&
        (whole || std::abs(o.strip.high[k]-o.measured.high[k])<.035))) return true;
  }
  return false;
}

void Tracker::match(std::vector<Track>& detections,double t,bool remember_motion) {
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
  std::vector<bool> contained(m+1),joined(remember_motion?m+1:0);
  if(remember_motion && m>=2){
    for(int j=1;j<=m;++j) if(owner[j]){
      const auto& track=tracks_[owner[j]-1];
      auto& d=detections[j-1];
      for(int k=1;k<=m;++k) if(!owner[k] && !contained[k] &&
          sameParkedSide(track,d,detections[k-1],t)){
        const auto& patch=detections[k-1].box;
        d.box.low=d.box.low.cwiseMin(patch.low);
        d.box.high=d.box.high.cwiseMax(patch.high);
        joined[j]=contained[k]=true;
        break;
      }
    }
  }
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
      const int split=d.split_axis>=0?d.split_axis:track.split_axis;
      track.split_axis=d.split_axis;
      const V2 center=remember_motion && split<0?movingStrip(track,d,t,stripCentre(track,d,t)):d.p;
      const auto side=remember_motion && split<0?departingEdge(track,d,t):DepartureEdge{};
      const auto plane=remember_motion && split<0?movingSide(track,d,t):MovingSide{};
      if(remember_motion && split<0 && resumedLane(track,d,t)) track.moving_stamp=t;
      if(remember_motion){
        track.previous_strip=split<0 && track.parked()?track.strip:Track::Bounds{};
        track.strip=split<0?d.strip:Track::Bounds{};
        track.profile=split<0?d.profile:FaceProfile{};
      }
      const auto& face=d.box;
      const bool fragment=!face.observations && (face.high-face.low).squaredNorm()>1.e-7;
      const bool covered=fragment && track.shapeKnown() &&
          (track.box.low-face.low).maxCoeff()<.022 && (face.high-track.box.high).maxCoeff()<.022;
      if(covered){
        // A single visible face inside an established stationary box
        // confirms occupancy only. Interpreting its inferred centre as
        // displacement makes the object appear to leave as it is occluded.
        // Do not let a succession of such fragments grow the box.
        track.edges={};
        track.correct(track.anchor,track.anchor_radius,t);
        if(remember_motion && joined[j]){
          track.box.low=track.box.low.cwiseMin(face.low);
          track.box.high=track.box.high.cwiseMax(face.high);
        }
        if(track.measured.observations){
          track.measured.low=track.measured.low.cwiseMin(face.low);
          track.measured.high=track.measured.high.cwiseMax(face.high);
        }
        continue;
      }
      if(fragment && track.correctFragment(face,d.radius,t)){
        plane.apply(track);
        continue;
      }
      // When a new face emerges from behind an edge, an apparently
      // moving midpoint can coexist with one stationary boundary. Dampen
      // only that velocity component in a young track. Never change the
      // measured outline or discard velocity along the other axis.
      V2 reveal=V2::Ones();
      // A shifting partition is not a velocity measurement. Require
      // consecutive, consistent steps to start extrapolating on that
      // axis. Keep the measured footprint and existing motion intact.
      if(split>=0 && std::abs(track.v[split])<.25){
        const double shift=d.p[split]-(track.hits==1?track.p:track.last_measurement)[split];
        const double step=track.last_step[split],dt=t-track.stamp;
        const bool consistent=track.step_dt>0. && track.step_dt<.25 && dt<.25 &&
            step*shift>.0003 && std::abs(shift-step*dt/track.step_dt)<.055;
        if(!consistent) reveal[split]=.28;
      }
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
      // A previously moving body can stop or turn during a blind
      // arc. A broad two-axis reappearance locates its centre much
      // better than the old constant-velocity extrapolation. Keep
      // the existing identity and motion guards across the gap.
      const bool reacquired=remember_motion && split<0 && !track.parked() &&
          !track.unseen && track.hits>=5 && t-track.stamp>.42 &&
          track.v.norm()>.32 && d.strip.observations>=36 && d.measured.observations &&
          (d.measured.high-d.measured.low).minCoeff()>.40 &&
          (d.measured.high-d.measured.low).maxCoeff()<.82;
      const bool anchored=remember_motion && !track.parked() && !center.isApprox(d.p);
      track.correct(center,d.radius,t);
      plane.apply(track);
      const bool cropped_start=side.correct(track);
      if(anchored || cropped_start){
        const V2 corners=(d.strip.low-track.p).cwiseAbs().cwiseMax((d.strip.high-track.p).cwiseAbs());
        track.radius=std::max(track.radius,corners.norm()+.070);
      }
      if(reacquired && !track.parked()) track.p=center;
      track.v=track.v.cwiseProduct(reveal);
      track.observeBounds(d.box,&d.measured);
      if(remember_motion && split<0 && track.hits>=4 && !track.parked() &&
         track.step_dt>.055 && track.step_dt<.16 && track.radius>=.28 &&
         track.v.squaredNorm()>=.38*.38 && track.v.squaredNorm()<=1.8*1.8 &&
         track.last_step.dot(track.v)>.025*track.v.norm() &&
         track.last_step.dot(track.v)>.80*track.last_step.norm()*track.v.norm()){
        track.inbound=track.v;
        track.moving_stamp=t;
      }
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
