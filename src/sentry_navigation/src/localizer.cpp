#include "sentry/localizer.hpp"
#include "sentry/scan_pair.hpp"
#include <Eigen/Cholesky>
#include <array>
#include <bit>
#include <numeric>
#include <random>
#include <stdexcept>
#include <unordered_set>

namespace sentry {
Cloud sampleScan(const Cloud& scan,double resolution,int limit) {
  // Keep the first point of each voxel, exactly in input order. A flat
  // table avoids allocating one node per return; even if every ray is
  // distinct there is always an empty slot. Store key+1, zero is empty.
  // A signed coordinate in [-32,32] m must fit once biased by 4096.
  if(!std::isfinite(resolution) || resolution<32./4096.)
    throw std::invalid_argument("Voxel spacing outside sampleScan bounds");
  if(limit<=0 || scan.empty()) return {};
  const size_t capacity=std::bit_ceil(std::max<size_t>(16,2*scan.size()));
  const int shift=64-std::countr_zero(capacity);
  std::vector<uint64_t> used(capacity);
  Cloud selected;
  selected.reserve(std::min(size_t(limit)*2,scan.size()));
  const float inv=float(1./resolution);
  for(const auto& p:scan){
    if(!p.allFinite() || p.squaredNorm()<.34f*.34f || p.squaredNorm()>32*32) continue;
    const auto i=((p*inv).array().floor().cast<int>()+4096).eval();
    const uint64_t id=(uint64_t(i[0])<<28) | (uint64_t(i[1])<<14) | i[2];
    size_t slot=(id*11400714819323198485ULL)>>shift;
    while(used[slot] && used[slot]!=id+1) slot=(slot+1)&(capacity-1);
    if(used[slot]) continue;
    used[slot]=id+1;
    selected.push_back(p);
  }
  if(int(selected.size())>limit) {
    std::mt19937 rng(613);
    std::shuffle(selected.begin(), selected.end(),rng);
    selected.resize(limit);
  }
  return selected;
}

Match Localizer::align(const Cloud& scan,const Pose& start,bool global,double heading_weight) const {
  using V6 = Eigen::Matrix<double,6,1>;
  using M6 = Eigen::Matrix<double,6,6>;
  Match out;
  auto& pose=out.pose;
  pose=start;
  if(scan.size()<75) return out;
  const bool coarse=world_.mode=="coarse";
  const int max_iter=global?14:5;
  for(int iter=0;iter<max_iter;++iter) {
    const auto rotation=pose.q.toRotationMatrix();
    const bool rough=global && iter<5;
    const double gate=rough?.40:(coarse?.25:.16);
    const double scale=rough?.105:(coarse?.050:.022);
    M6 h=M6::Zero();
    V6 b=V6::Zero();
    int matches=0;
    double quality=0,squared=0;
    for(const auto& v:scan){
      const V3 d=rotation*v.cast<double>();
      const V3 p=pose.p+d;
      const auto* ref=world_.volume.near(p);
      if(!ref) continue;
      const V3 err=p-ref->point().cast<double>();
      const double d2=err.squaredNorm();
      if(d2>gate*gate) continue;
      const V3 n=ref->direction().cast<double>();
      const double e=n.dot(err);
      const double weight=ref->weight/(1.+e*e/(scale*scale));
      V6 j;
      j.head<3>()=n;
      j.tail<3>()=d.cross(n);
      h.selfadjointView<Eigen::Lower>().rankUpdate(j,weight);
      b.noalias()-=j*(weight*e);
      if(rough) {
        // Weak point-to-point attraction during coarse capture, then rely on
        // plane residuals to avoid bias from the discrete map resolution.
        h.diagonal().head<3>().array()+=.04*weight;
        b.head<3>()-=.04*weight*err;
      }
      if(d2<.145*.145 && std::abs(e)<.09) {
        ++matches; squared+=e*e;
        quality+=1./(1.+e*e/.0025+d2/.0256);
      }
    }
    out.matches=matches;
    out.quality=quality/scan.size();
    out.rmse=matches?std::sqrt(squared/matches):1.;
    out.inliers=double(matches)/scan.size();
    out.weak_direction=.5*(h(0,0)+h(1,1)-std::hypot(h(0,0)-h(1,1),2*h(1,0)))/scan.size();
    if(matches<30 || iter==max_iter-1) break;
    const double prior=rough?.5:(coarse?12.:4.);
    h.diagonal().array()+=prior;
    // The IMU provides tilt over short intervals, never absolute yaw.
    const Q diff=(start.q*pose.q.conjugate()).normalized();
    const V3 rot=2.*std::copysign(1.,diff.w())*diff.vec();
    const double tilt=double(scan.size())*(global?.15:(coarse?8.:2.));
    h(3,3)+=tilt; h(4,4)+=tilt;
    b.segment<2>(3)+=tilt*rot.head<2>();
    if(!global) {
      const double heading=double(scan.size())*std::max(heading_weight,coarse?4.:.5);
      h(5,5)+=heading;
      b[5]+=heading*rot.z();
    }
    const V6 step=h.ldlt().solve(b);
    if(!step.allFinite() || step.norm()>.5) {out.matches=0;break;}
    pose.p+=step.head<3>();
    pose.q=(expQ(step.tail<3>())*pose.q).normalized();
    if(step.squaredNorm()<1.e-8 && !rough) break;
  }
  return out;
}

RaySupport Localizer::visibility(const Cloud& scan,const Pose& sensor) const {
  // A match to the far side of a thin wall can have more point-to-plane
  // inliers than the visible face. Count distinct rays contradicted by
  // vertical surfaces just before the return. Sparse or grazing surfels
  // and floors are too uncertain for this veto.
  RaySupport support;
  std::array<int,36> bins{};
  std::array<bool,36> conflict{};
  const auto rotation=sensor.q.toRotationMatrix();
  for(const auto& point:scan){
    const double distance=point.norm();
    if(!(distance>.40 && distance<26.)) continue;
    const int bin=(36+int(std::floor(std::atan2(point.y(),point.x())*18./kPi)))%36;
    ++bins[bin];
    const V3 ray=rotation*point.cast<double>();
    if(ray.z()<=-.19) continue;
    ++support.rays;
    // A coarse drawing can have displaced, omitted or phantom walls.
    // Use only field-of-view evidence until a sensor survey is available.
    if(coarse()) continue;
    const V3 u=ray/distance,end=sensor.p+ray;
    for(double offset:{.14,.20,.26,.32,.38,.44}){
      if(offset>distance-.15) break;
      const auto* surface=world_.volume.near(end-offset*u);
      if(!surface || surface->weight<=.50 || std::abs(surface->n[2])>=.48) continue;
      const V3 normal=surface->direction().cast<double>();
      const double cosine=normal.dot(u);
      if(std::abs(cosine)<.40) continue;
      const V3 delta=end-surface->point().cast<double>();
      const double gap=normal.dot(delta)/cosine;
      if(gap<.09 || gap>.49 || std::abs(gap-offset)>.085 ||
         (delta-gap*u).squaredNorm()>.065*.065) continue;
      ++support.conflicts;conflict[bin]=true;
      break;
    }
  }
  for(int i=0;i<36;++i){
    if(bins[i]>=3) ++support.sectors;
    if(conflict[i]) ++support.conflict_sectors;
  }
  return support;
}

HorizontalSupport Localizer::horizontalSupport(const Cloud& scan,const Pose& pose,
                                               std::optional<double> yaw_error) const{
  // Project out yaw before assessing horizontal observability. One distant
  // patch on a wall can give many inliers while a small yaw change still
  // hides a large translation along the other visible face.
  Eigen::Matrix3d h=Eigen::Matrix3d::Zero();
  const bool check_arc=world_.mode=="real";
  std::array<Eigen::Matrix3d,24> bins;
  if(check_arc) for(auto& x:bins) x.setZero();
  const auto r=pose.q.toRotationMatrix();
  for(const auto& point:scan){
    const V3 d=r*point.cast<double>();
    const V3 p=d+pose.p;
    const auto* ref=world_.volume.near(p);
    if(!ref) continue;
    const V3 n=ref->direction().cast<double>();
    if(std::abs(n.z())>.32) continue;
    const V3 delta=p-ref->point().cast<double>();
    if(delta.squaredNorm()>.145*.145) continue;
    const V3 j(n.x(),n.y(),d.x()*n.y()-d.y()*n.x());
    const double e=n.dot(delta);
    if(!check_arc){
      h.noalias()+=ref->weight/(1.+e*e/.0025)*(j*j.transpose());
      continue;
    }
    const Eigen::Matrix3d term=ref->weight/(1.+e*e/.0025)*(j*j.transpose());
    h+=term;
    const int b=(24+int(std::floor(std::atan2(d.y(),d.x())*12./kPi)))%24;
    bins[b]+=term;
  }
  auto support=HorizontalSupport::fromGeometry(h,int(scan.size()),yaw_error,world_.res);
  if(check_arc){
    // Re-evaluate the weakest direction with each 30 degree arc removed.
    support.after_omission=INFINITY;
    for(size_t i=0;i<bins.size();++i){
      const Eigen::Matrix3d reduced=h-bins[i]-bins[(i+1)%bins.size()];
      const auto remaining=HorizontalSupport::fromGeometry(reduced,0,std::nullopt,0.);
      support.after_omission=std::min(support.after_omission,remaining.observations);
    }
  }
  return support;
}

HorizontalSupport HorizontalSupport::fromGeometry(const Eigen::Matrix3d& h,int points,
                                                std::optional<double> yaw_error,double resolution){
  HorizontalSupport support;
  Eigen::Matrix2d xy=h.topLeftCorner<2,2>();
  const V2 coupling=h.topRightCorner<2,1>();
  // The same residual heading can have little effect between opposing
  // faces and move a one-sided fix by several cells at long range. Solve
  // for the planar displacement that would compensate the independent
  // wall direction. Never apply it as an unverified position correction.
  if(yaw_error){
    const Eigen::Matrix2d damped=xy+Eigen::Matrix2d::Identity();
    support.axis_shift=std::abs(*yaw_error)*damped.ldlt().solve(coupling).norm();
    support.inconsistent=std::abs(*yaw_error)>.024 ||
        (std::abs(*yaw_error)>.003 && support.axis_shift>resolution);
  }
  const double heading=yaw_error && !support.inconsistent?4.*points:0.;
  xy.noalias()-=coupling*coupling.transpose()/std::max(1.e-8,h(2,2)+heading);
  const double gap=std::hypot(xy(0,0)-xy(1,1),2.*xy(1,0));
  // Leave this in effective point counts. Adding hundreds of floor
  // observations cannot change how well a vertical face is resolved.
  support.observations=std::max(0.,.5*(xy.trace()-gap));
  return support;
}

Match Localizer::tiltSeed(const Cloud& raw,const Pose& predicted,double joint) const {
  // A transition between grade and level ground changes roll/pitch much
  // faster than yaw-only correlation can follow in the absence of an IMU.
  // Search a small 3-D rotation lattice at one predicted body position,
  // refine the most promising rotations, then let acquire verify the tilt
  // by performing an independent position and heading search.
  const auto body_to_laser=mount(joint);
  const auto sparse=sampleScan(raw,.115,360);
  const auto& volume=world_.volume;
  if(sparse.size()<75 || volume.scores.empty()) return {};
  struct Seed {int score; Q q;};
  std::vector<Seed> seeds;
  seeds.reserve(225);
  for(int u=-3;u<=3;++u) for(int v=-3;v<=3;++v){
    if(u*u+v*v>11) continue;
    const Q tilted=predicted.q*expQ(V3(.067*u,.067*v,0.));
    for(int h=-2;h<=2;++h){
      const Q q=rz(.075*h)*tilted;
      Pose pose=Pose{predicted.p,q}*body_to_laser;
      const auto r=pose.q.toRotationMatrix();
      int score=0;
      for(const auto& point:sparse){
        const int i=volume.lookup(pose.p+r*point.cast<double>());
        if(i>=0) score+=volume.scores[i];
      }
      seeds.push_back({score,q});
    }
  }
  const auto dense=sampleScan(raw,.072,1050);
  const size_t n=std::min<size_t>(6,seeds.size());
  std::partial_sort(seeds.begin(),seeds.begin()+n,seeds.end(),
                    [](const Seed& a,const Seed& b){return a.score>b.score;});
  Match best;
  for(size_t i=0;i<n;++i){
    auto fit=align(dense,Pose{predicted.p,seeds[i].q}*body_to_laser,true);
    if(fit.valid() && fit.quality>best.quality) best=fit;
    if(best.inliers>.93 && best.quality>.82) break;
  }
  return best;
}

FaceSupport Localizer::faces(const Cloud& scan,const Pose& sensor,const V3& direction) const {
  // Translation along a lane hardly affects the floor or its side walls.
  // Only surfaces with a substantial component along the disputed axis
  // can decide between two nearby, almost equally oriented solutions.
  FaceSupport support;
  std::array<int,36> bins{};
  std::unordered_set<uint64_t> tiles;
  const auto rotation=sensor.q.toRotationMatrix();
  for(const auto& v:scan){
    const V3 p=rotation*v.cast<double>()+sensor.p;
    const auto* surface=world_.volume.near(p);
    if(!surface || surface->weight<.5 || std::abs(surface->n[2])>.45) continue;
    const V3 n=surface->direction().cast<double>();
    if(std::abs(n.dot(direction))<.55) continue;
    const V3 error=p-surface->point().cast<double>();
    if(error.squaredNorm()>.12*.12) continue;
    ++support.nearby;
    if(std::abs(n.dot(error))>.025 || error.squaredNorm()>.08*.08) continue;
    ++support.accurate;
    ++bins[(36+int(std::floor(std::atan2(v.y(),v.x())*18./kPi)))%36];
    const auto x=uint32_t(int(std::floor(3.*p.x())));
    const auto y=uint32_t(int(std::floor(3.*p.y())));
    tiles.insert((uint64_t(x)<<32)|y);
  }
  support.tiles=tiles.size();
  for(int hits:bins) if(hits>=2) ++support.sectors;
  return support;
}

bool Localizer::separatedFaces(const Cloud& scan,const Pose& best,const Pose& other,
                               const V3& axis) const {
  // On a long wall the only non-parallel returns may be seen through two
  // narrow slots. Count independent depths on the disputed axis. A point
  // explained by both poses cannot disambiguate them.
  std::vector<std::pair<double,uint64_t>> witnesses;
  for(const auto& ray:scan){
    const V3 p=best*ray.cast<double>();
    const auto* ref=world_.volume.near(p);
    if(!ref || ref->weight<.5 || std::abs(ref->n[2])>.45) continue;
    const V3 normal=ref->direction().cast<double>();
    const V3 error=p-ref->point().cast<double>();
    if(std::abs(normal.dot(axis))<.60 || error.squaredNorm()>.075*.075 ||
       std::abs(normal.dot(error))>.021) continue;
    const V3 q=other*ray.cast<double>();
    if(const auto* alternate=world_.volume.near(q)){
      const V3 e=q-alternate->point().cast<double>();
      if(e.squaredNorm()<.10*.10 && std::abs(alternate->direction().cast<double>().dot(e))<.035)
        continue;
    }
    const auto x=uint32_t(int(std::floor(3.*p.x())));
    const auto y=uint32_t(int(std::floor(3.*p.y())));
    witnesses.emplace_back(axis.dot(p),(uint64_t(x)<<32)|y);
  }
  if(witnesses.size()<25) return false;
  std::sort(witnesses.begin(),witnesses.end());
  const auto spread=[&](size_t first,size_t last){
    for(size_t j=first+1;j<last;++j)
      if(witnesses[j].second!=witnesses[first].second) return true;
    return false;
  };
  // A single jamb, a single end wall or isolated outliers are insufficient.
  for(size_t i=6;i+6<=witnesses.size();++i)
    if(witnesses[i].first-witnesses[i-1].first>=1.50 &&
       spread(0,i) && spread(i,witnesses.size())) return true;
  return false;
}

void TravelBounds::prepare(const World& w,const V2& origin){
  const int root=w.cell(origin);
  if(root==start_ && steps_.size()==w.terrain.size()) return;
  start_=root;
  steps_.assign(w.terrain.size(),-1);
  if(root<0) return;
  // Treat a cell as free if either side of the field permits it. Do not
  // inflate walls, forbid corner cuts, require an upright turret, charge
  // for gates or enforce direction. Each omission can only reduce travel.
  std::vector<int> queue{root};
  queue.reserve(steps_.size());
  steps_[root]=0;
  for(size_t k=0;k<queue.size();++k){
    const int i=queue[k],x=i%w.w,y=i/w.w;
    for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx){
      const int j=w.index(x+dx,y+dy);
      if(j<0 || steps_[j]>=0) continue;
      if(w.terrain[j].blocked && w.terrain[steps_.size()-1-j].blocked) continue;
      steps_[j]=steps_[i]+1;
      queue.push_back(j);
    }
  }
}

double TravelBounds::lower(const World& w,const V2& position) const {
  const int i=w.cell(position);
  if(i<0 || steps_.size()!=w.terrain.size() || steps_[i]<2) return 0.;
  // Sample any feasible continuous path every grid pitch by arc length.
  // Consecutive samples must occupy adjacent or identical cells. Even
  // diagonals therefore cost only one pitch. Remove the partial last step.
  return (steps_[i]-1)*w.res;
}

double TravelBounds::sectionLower(const World& w,const V2& start,const V2& end,double budget) const{
  if(!start.allFinite() || !end.allFinite() || w.cell(start)!=start_) return 0.;
  const double grid=lower(w,end);
  if(w.mode!="adapted" || grid<=0. || grid>budget || !std::isfinite(budget)) return grid;
  // The grid bound prices a diagonal like an axial step. Tighten it at
  // a long detour without using a planner's (upper bound) route length.
  // Every continuous path crosses these parallel sections in order at
  // least once. Moving freely inside each open interval, and through any
  // obstacles BETWEEN sections, can only shorten such a path.
  const auto delta=(end-start).cwiseAbs().eval();
  const int a=delta.x()>=delta.y()?0:1,b=1-a;
  constexpr int parts=10;
  if(delta[a]<parts*w.res || delta.norm()<.55*budget) return grid;
  struct Interval{double centre,cost;};
  std::vector<Interval> previous{{start[b],0.}},next;
  const int size=b?w.h:w.w;
  next.reserve(size);
  double at=start[a],radius=0.,omitted=std::numeric_limits<double>::infinity();
  // Subdivide each interval without excluding any of it. Free lateral
  // motion across a full cell at every section can otherwise erase the
  // small detour that distinguishes a mirrored location after a gap.
  constexpr int slices=3;
  const double half=.5*w.res/slices;
  for(int k=1;k<parts;++k){
    const double x=std::lerp(start[a],end[a],double(k)/parts);
    const int line=int(std::floor((x-w.origin[a])/w.res));
    const double coordinate=w.origin[a]+(line+.5)*w.res;
    const double step=coordinate-at;
    next.clear();
    for(int piece=0;piece<size*slices;++piece){
      const int row=piece/slices;
      const int i=a?w.index(row,line):w.index(line,row);
      if(i<0) return grid;
      if(w.terrain[i].blocked && w.terrain[w.terrain.size()-1-i].blocked) continue;
      const double y=w.origin[b]+(piece+.5)*w.res/slices;
      const double tail=std::hypot(end[a]-coordinate,std::max(0.,std::abs(end[b]-y)-half));
      const double direct=std::hypot(coordinate-start[a],std::max(0.,std::abs(start[b]-y)-half));
      if(direct+tail>budget){omitted=std::min(omitted,direct+tail);continue;}
      double cost=std::numeric_limits<double>::infinity();
      for(const auto& before:previous){
        const double gap=std::max(0.,std::abs(y-before.centre)-radius-half);
        cost=std::min(cost,before.cost+std::sqrt(step*step+gap*gap));
      }
      if(cost+tail>budget) omitted=std::min(omitted,cost+tail);
      else next.push_back({y,cost});
    }
    previous.swap(next);
    at=coordinate;radius=half;
    if(previous.empty()) break;
  }
  // Include lower bounds on discarded paths, even when all paths
  // exceed the budget. An unknown or disconnected map proves nothing.
  double best=omitted;
  for(const auto& last:previous)
    best=std::min(best,last.cost+std::hypot(end[a]-at,std::max(0.,std::abs(end[b]-last.centre)-radius)));
  return std::isfinite(best)?std::max(grid,best-1.e-8):grid;
}

// Two corners can admit the very same measured planes at unrelated
// bearings. A small difference in reference sampling density then wins
// the usual score even when there is no visible distinguishing landmark.
// Demand several independent non-horizontal patches which agree with the
// winner and geometrically contradict the distant explanation.
bool Localizer::distinctGeometry(const Cloud& scan,const Pose& best,const Pose& other) const {
  struct Vote {
    int samples=0;
    std::unordered_set<int> tiles;
    void add(const V3& p){
      ++samples;
      const int x=int(std::floor(p.x()/.19)),y=int(std::floor(p.y()/.19));
      tiles.insert(x+1024*y);
    }
  } winner,rival;
  const auto compare=[&](const V3& point){
    const auto* plane=world_.volume.near(point);
    if(!plane) return -1;
    const V3 error=point-plane->point().cast<double>();
    const double norm2=error.squaredNorm();
    const double d=std::abs(error.dot(plane->direction().cast<double>()));
    if(norm2>.145*.145 || (d>.082 && plane->weight>.2)) return -1;
    if(norm2<.095*.095 && d<.035 && std::abs(plane->n[2])<.78) return 1;
    return 0;
  };
  const auto a=best.q.toRotationMatrix(),b=other.q.toRotationMatrix();
  for(const auto& v:scan){
    const V3 p=v.cast<double>();
    const int left=compare(best.p+a*p),right=compare(other.p+b*p);
    if(left==1 && right==-1) winner.add(p);
    if(left==-1 && right==1) rival.add(p);
  }
  return winner.samples>=9 && winner.samples>2*rival.samples &&
         winner.tiles.size()>=rival.tiles.size()+3;
}

SearchResult Localizer::acquire(const Cloud& raw,double joint,const Q& level,bool use_cuda,
                                int side,const std::optional<Pose>& previous,
                                const std::optional<HeadingWindow>& heading,Reach reach,
                                bool audit_scores) const {
  return acquireMounted(raw,mount(joint),kAxle,level,use_cuda,side,previous,heading,reach,audit_scores);
}

SearchResult Localizer::acquireMounted(const Cloud& raw,const Pose& base_to_sensor,double base_height,
                                      const Q& level,bool use_cuda,int side,
                                      const std::optional<Pose>& previous,
                                      const std::optional<HeadingWindow>& heading,Reach reach,
                                      bool audit_scores) const {
  using Voxel=Correlation::Voxel;
  SearchResult out;
  auto t=Clock::now();
  const auto& map=world_.volume;
  const auto sensor_to_level=Pose{V3::Zero(),level}*base_to_sensor;
  Cloud objects;
  for(const auto& p:raw) {
    if(!p.allFinite() || p.squaredNorm()<.34f*.34f) continue;
    const V3 v=sensor_to_level*p.cast<double>();
    if(v.z()>-.015 && v.norm()<26) objects.push_back(v.cast<float>());
  }
  const auto rays=sampleScan(objects,.16,384);
  if(rays.size()<60) {out.reason="insufficient non-ground features";return out;}
  constexpr double step=2*kPi/120;
  const int half=heading?std::min(59,int(std::ceil(heading->tolerance/step))):0;
  const int headings=heading && heading->tolerance<kPi-.5*step?2*half+1:120;
  const double begin=heading?heading->yaw-half*step:0.;
  const bool bounded_gap=previous && heading && reach.reject_twin && world_.mode=="adapted";
  if(bounded_gap) gap_bounds_.prepare(world_,previous->xy());
  // Preserve additional tolerance for grid uncertainty, drawing changes
  // and imperfect symmetry. The raw drawing is never used to rule out a side.
  const double travel_limit=reach.radius+.35;
  const auto travel=[&](const V2& xy){
    return reach.sections && previous?
        gap_bounds_.sectionLower(world_,previous->xy(),xy,travel_limit):gap_bounds_.lower(world_,xy);
  };
  const auto allowed=[&](const Pose& p){
    if(world_.clear(p.xy())<.26 || (heading && !heading->includes(p.heading()))) return false;
    if(!previous) return side*p.p.x()>=-.035;
    return (p.xy()-previous->xy()).squaredNorm()<=reach.radius*reach.radius &&
           reach.possibleFromCheck(p.xy()) &&
           (!bounded_gap || travel(p.xy())<=travel_limit) &&
           (heading || std::abs(wrap(p.heading()-previous->heading()))<=1.65);
  };
  std::vector<Voxel> stations,offsets;
  for(int y=0;y<map.dims.y();y+=2) for(int x=0;x<map.dims.x();x+=2){
    const V2 xy=map.origin.head<2>()+map.res*V2(x+.5,y+.5);
    if(!previous && side*xy.x()<0) continue;
    if(previous && (xy-previous->xy()).squaredNorm()>(reach.radius+.45)*(reach.radius+.45)) continue;
    int cell=world_.cell(xy);
    if(cell<0 || world_.clearance[cell]<.21) continue;
    double z=world_.terrain[cell].z+base_height;
    stations.push_back({x,y,int(std::floor((z-map.origin.z())/map.res))});
  }
  if(stations.empty()){out.reason="empty search region";return out;}
  offsets.reserve(headings*rays.size());
  for(int k=0;k<headings;++k){
    const auto rotation=rz(begin+k*step).toRotationMatrix();
    for(const auto& p:rays) {
      const V3 r=rotation*p.cast<double>()/map.res;
      offsets.push_back({int(std::round(r.x())),int(std::round(r.y())),int(std::round(r.z()))});
    }
  }
  Correlation cpu(false);
  if(use_cuda && !gpu_) gpu_=std::make_unique<Correlation>(true,&map);
  auto& scorer=use_cuda?*gpu_:cpu;
  const auto scores=scorer.run(map,stations,offsets,headings);
  out.backend=scorer.backend; out.reason=scorer.reason;
  if(audit_scores){
    if(out.backend!="cuda") throw std::runtime_error("CUDA audit unavailable: "+out.reason);
    if(scores!=cpu.run(map,stations,offsets,headings))
      throw std::runtime_error("CPU and CUDA candidate scores differ");
    out.backend="cuda-checked";
  }
  out.hypotheses=int(scores.size());
  out.search_ms=1e3*elapsed(t);
  t=Clock::now();
  // Only the strongest 800 correlations enter non-maximum suppression.
  // Equal scores favour lower indices, including ties on the last slot.
  const size_t top=std::min<size_t>(scores.size(),800);
  std::vector<int> rank(top);
  std::iota(rank.begin(),rank.end(),0);
  const auto better=[&](int a,int b){
    return scores[a]==scores[b] ? a<b : scores[a]>scores[b];
  };
  std::make_heap(rank.begin(),rank.end(),better);
  for(size_t i=top;i<scores.size();++i){
    if(scores[i]<=scores[rank.front()]) continue;
    std::pop_heap(rank.begin(),rank.end(),better);
    rank.back()=int(i);
    std::push_heap(rank.begin(),rank.end(),better);
  }
  std::sort_heap(rank.begin(),rank.end(),better);
  const auto features=sampleScan(raw,.095,900);
  std::vector<Pose> seeds;
  std::vector<Match> matches;
  for(size_t r=0;r<top && seeds.size()<18;++r){
    const auto& v=stations[rank[r]%stations.size()];
    const double angle=begin+(rank[r]/stations.size())*step;
    const V2 xy=map.origin.head<2>()+map.res*V2(v.x+.5,v.y+.5);
    Pose base{{xy.x(),xy.y(),world_.terrain[world_.cell(xy)].z+base_height},rz(angle)*level};
    bool duplicate=false;
    for(const auto& other:seeds)
      if((xy-other.xy()).norm()<.34 && std::abs(wrap(other.heading()-base.heading()))<.14)
        duplicate=true;
    if(duplicate) continue;
    seeds.push_back(base);
  }
  // Seeds are independent. Reduce in their original deterministic order
  // so a scheduler cannot decide between symmetric global solutions.
  std::vector<Match> refined(seeds.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic,1) num_threads(4) if(seeds.size()>=4)
#endif
  for(int i=0;i<int(seeds.size());++i)
    refined[i]=align(features,seeds[i]*base_to_sensor,true);
  for(const auto& m:refined){
    const Pose recovered=m.pose*base_to_sensor.inverse();
    if(!m.valid() || !allowed(recovered)) continue;
    matches.push_back(m);
  }
  if(!matches.empty()) {
    std::sort(matches.begin(),matches.end(),[](const Match& a,const Match& b){return a.quality>b.quality;});
    // Explicitly refine the 180-degree alternative. The two halves can be
    // nearly indistinguishable, and a truncated score list may omit a twin.
    // A preference induced by incomplete survey coverage is not evidence of
    // field side. A known side or recent trusted pose breaks that symmetry.
    const bool field_boot=world_.mode=="real" && !previous && !heading && !side;
    if(!previous && !side && !heading){
      const auto& candidate=matches.front().pose;
      const V2 centre=fieldCentre();
      Pose other=candidate;
      other.p.head<2>()=2.*centre-candidate.xy();
      other.q=rz(kPi)*candidate.q;
      const auto opposite=align(features,other,true);
      if(opposite.valid()) {
        matches.push_back(opposite);
        out.symmetric=opposite.inliers>.57 && opposite.quality>.42 &&
                      opposite.quality>matches.front().quality-.20 &&
                      (!field_boot || !distinctGeometry(features,matches.front().pose,opposite.pose));
        if(field_boot) std::sort(matches.begin(),matches.end(),
            [](const Match& a,const Match& b){return a.quality>b.quality;});
      }
    }
    // Compare competing hypotheses on exactly the same sample and metric.
    const auto dense=sampleScan(raw,.06,2100);
    const bool guided=heading && heading->tolerance<=1.20 && !reach.reject_twin &&
                      world_.mode=="adapted";
    const bool boot_probe=!previous && !heading && side && world_.mode=="adapted" &&
                          dense.size()>=500;
    const bool check_landmarks=field_boot && !out.symmetric;
    std::vector<Match> competitors;
    auto remember=[&](const Match& item){
      out.alternative=std::max(out.alternative,item.quality);
      if(guided || boot_probe || check_landmarks) competitors.push_back(item);
    };
    out.best=align(dense,matches.front().pose,false);
    if(!out.best.valid() || !allowed(out.best.pose*base_to_sensor.inverse())) out.best=matches.front();
    for(const auto& m:matches)
      if((m.pose.p-out.best.pose.p).norm()>.20 || m.pose.q.angularDistance(out.best.pose.q)>.09){
        const auto runner=align(dense,m.pose,false);
        // Distinct coarse peaks occasionally converge to the same physical
        // pose on a denser cloud. Count only a separate final basin.
        if(!previous && !heading && (side || check_landmarks) && runner.valid() &&
           (runner.pose.p-out.best.pose.p).norm()<=(coarse()?.105:.065) &&
           runner.pose.q.angularDistance(out.best.pose.q)<(coarse()?.055:.035)) continue;
        remember(runner.valid()?runner:m);
        if((!guided && !boot_probe && !check_landmarks) || m.quality<out.best.quality-.12) break;
      }
    // Mostly horizontal returns can hide a lateral local optimum. Probe the
    // nearby basins only during acquisition, never in the 10 Hz tracking loop.
    // In a clipped view even a very high inlier fraction can come from
    // one wall and a single repeated corner. Normalised information is
    // optimistic for those small clouds.
    const bool sparse=dense.size()<500;
    // A high inlier count may belong to the back face of a wall. When
    // several rays would have met an earlier surface, explicitly search
    // the other side. The visibility veto is still applied to the winner.
    const auto initial_view=boot_probe?visibility(raw,out.best.pose):RaySupport{};
    bool same_view=boot_probe;
    const bool shadow=boot_probe && initial_view.conflicts>=8 && initial_view.ratio()>.012;
    // A narrow slice containing many returns from two parallel faces
    // can score highly on either of them. Probe nearby translations even
    // with a well-conditioned Hessian when the runner-up is competitive.
    const bool contested=!previous && !heading && side && !coarse() &&
                         out.best.quality<=out.alternative+.13;
    if(out.best.valid() && (sparse || contested || shadow || out.best.quality<.89 || out.best.weak_direction<.045)){
      const Pose candidate=out.best.pose;
      std::vector<Match> local{out.best};
      // Short arcs can trade translation for rotation about the visible
      // corner. Probe both heading neighbours as well on a sparse cold
      // start. Never use a side prior or this wider yaw search in tracking.
      const bool arc=!previous && !heading && side && sparse && !coarse() &&
                     out.best.quality<.86;
      std::vector<double> angles{0.};
      if(arc) angles={-5.*kPi/180.,0.,5.*kPi/180.};
      else if(shadow && out.best.quality<.90) angles={-.045,0.,.045};
      std::vector<Pose> probes;
      for(double yaw_delta:angles)
      for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy){
        if(dx==0 && dy==0 && !yaw_delta) continue;
        auto shifted=candidate;
        if(yaw_delta) shifted.q=rz(yaw_delta)*shifted.q;
        shifted.p.head<2>()+=((sparse || shadow)?.178:.155)*V2(dx,dy);
        probes.push_back(shifted);
      }
      std::vector<Match> neighbours(probes.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic,1) num_threads(4)
#endif
      for(int i=0;i<int(probes.size());++i)
        neighbours[i]=align(dense,probes[i],false);
      for(const auto& trial:neighbours){
        const auto recovered=trial.pose*base_to_sensor.inverse();
        if(!trial.valid() || !allowed(recovered)) continue;
        local.push_back(trial);
        if(trial.quality>out.best.quality){out.best=trial;same_view=false;}
      }
      for(const auto& m:local)
        if((m.pose.p-out.best.pose.p).norm()>.105 ||
           (angles.size()>1 && m.pose.q.angularDistance(out.best.pose.q)>.070))
          remember(m);
    }
    // In a narrow lane the floor and side walls repeat at every
    // longitudinal offset. Compare only patches facing along the disputed
    // translation. Require evidence against every competitive fit. At boot
    // use stricter limits on viewpoint, orientation, distance and support.
    // Simultaneous sensor loss cannot use this test to resolve a twin.
    const bool cold_faces=boot_probe && out.best.quality>.89 && out.best.inliers>.94;
    if((guided || cold_faces) && out.best.quality>.84 && out.best.inliers>.89 &&
       out.best.quality<=out.alternative+out.separation &&
       out.best.quality>out.alternative+.015){
      Cloud fine;
      const auto distinguish=[&](const Match& other){
        if(out.best.quality>other.quality+out.separation) return true;
        const V3 delta=other.pose.p-out.best.pose.p;
        if(delta.norm()<.09 || delta.norm()>.45 || std::abs(delta.z())>.035 ||
           other.pose.q.angularDistance(out.best.pose.q)>.020) return false;
        const V3 direction=delta.normalized();
        const auto a=faces(dense,out.best.pose,direction), b=faces(dense,other.pose,direction);
        if(!a.dominates(b)){
          // For a fully observed, well-conditioned cold start, two
          // bearings can also be tested against independent surfaces
          // at different ranges. Retain the full visibility check below.
          if(!cold_faces || out.best.quality<=.92 || out.best.inliers<=.98 ||
             out.best.weak_direction<=.014 || a.sectors!=2 || a.tiles<8 ||
             a.tiles<b.tiles+4 || a.accurate<36 || 10*a.accurate<9*a.nearby ||
             a.accurate<=4*b.accurate || delta.norm()>=.32 || std::abs(delta.z())>=.01 ||
             other.pose.q.angularDistance(out.best.pose.q)>=.005) return false;
          if(fine.empty()) fine=sampleScan(raw,.043,5400);
          return separatedFaces(fine,out.best.pose,other.pose,direction);
        }
        return !cold_faces || (a.accurate>=25 && 5*a.accurate>=4*a.nearby && a.tiles>=8 &&
            delta.norm()<.32 && std::abs(delta.z())<.020 &&
            other.pose.q.angularDistance(out.best.pose.q)<.010);
      };
      out.distinct_faces=!competitors.empty() &&
          std::all_of(competitors.begin(),competitors.end(),distinguish);
    }
    if(previous && heading && reach.reject_twin){
      const auto base=out.best.pose*base_to_sensor.inverse();
      if(bounded_gap)
        out.mirror_travel_m=travel(2.*fieldCentre()-base.xy());
      if(reach.admitsTwin(fieldCentre(),*previous,base,*heading) &&
         out.mirror_travel_m<=travel_limit) out.symmetric=true;
    }
    if(!previous && !heading && side && coarse() && out.best.valid()){
      const auto axes=wallAxes(dense,out.best.pose.q);
      out.wall_tiles=axes.supported()?axes.tiles:0;
      out.axis_error=axes.error;
      const double initial_yaw=out.best.pose.heading();
      if(axes.supported() && std::abs(axes.error)>.004 && std::abs(axes.error)<.080){
        Pose seed=out.best.pose;
        seed.q=(rz(-axes.error)*seed.q).normalized();
        const auto fit=align(dense,seed,false,28.);
        if(fit.valid() && allowed(fit.pose*base_to_sensor.inverse()) &&
           fit.quality>out.best.quality-.055 && fit.inliers>out.best.inliers-.07 &&
           (fit.pose.p-out.best.pose.p).norm()<.20) out.best=fit;
      }
      const double mismatch=wrap(out.best.pose.heading()-initial_yaw+axes.error);
      const auto evidence=horizontalSupport(dense,out.best.pose,
                              axes.supported()?std::optional<double>(mismatch):std::nullopt);
      out.horizontal_support=evidence.observations;
      out.axis_shift=evidence.axis_shift;
      // A wall direction that can shift the estimate by half a cell
      // warrants a search for nearby, parallel faces under that direction.
      // Compare these alternatives with the same cloud and score, but do
      // not replace a global fix with a locally seeded pose.
      if(!evidence.inconsistent && axes.supported() && evidence.axis_shift>.5*world_.res){
        for(const V2& shift:{V2(1.,0.),V2(0.,1.)}){
          for(int sign:{-1,1}){
            auto seed=out.best.pose;
            seed.p.head<2>()+=sign*5.*world_.res*shift;
            seed.q=rz(-mismatch)*seed.q;
            const auto other=align(dense,seed,false,28.);
            if(other.valid() && allowed(other.pose*base_to_sensor.inverse()) &&
               (other.pose.p-out.best.pose.p).norm()>.105) remember(other);
          }
        }
      }
      // On a displaced drawing, an uncertain yaw also shifts the wall
      // correspondences. Demand more independent horizontal constraints
      // when both translation and yaw are weak. Support is in effective
      // observations, not a percentage of all ground returns.
      const double minimum=out.best.weak_direction>=.022?4.:
          (axes.supported()?6.+std::min(4.,200.*std::abs(axes.error)):6.);
      out.underconstrained=out.horizontal_support<minimum || evidence.inconsistent;
      if(out.underconstrained) out.reason="insufficient independent lateral support";
    }
    if(check_landmarks && out.best.valid()){
      const auto info=horizontalSupport(dense,out.best.pose,std::nullopt);
      out.horizontal_support=info.observations;
      // The score varies as map voxels are sampled along a blank wall,
      // even at identical point-to-plane error. Require evidence in both
      // horizontal directions after marginalizing the unobserved yaw.
      // A very weak normalized fit can gather several apparent lateral
      // constraints from noisy normals on the same large plane. As the
      // weakest eigenvalue vanishes require the equivalent of three
      // well-measured patches instead of just one.
      const double minimum=4.+8.*std::clamp(1.-out.best.weak_direction/.020,0.,1.);
      if(info.observations<minimum){
        out.underconstrained=true;
        out.reason="insufficient independent lateral support";
      } else if(info.after_omission<2. && out.best.quality<.78){
        out.underconstrained=true;
        out.reason="lateral constraint depends on a single bearing";
      }
    }
    if(!previous && !heading && (side || check_landmarks) && out.best.valid()){
      out.support=same_view?initial_view:visibility(raw,out.best.pose);
      out.separation=out.support.separation();
      // A single wall seen through a narrow opening can also provide
      // many inliers. Keep the wider field-of-view requirement at boot.
      if(out.support.sectors<18 || out.support.ratio()>.08) out.distinct_faces=false;
      if(!out.support.bearingDiversity()){
        // A single clipped corner can match an unrelated wall with a
        // perfect inlier fraction. Wait for a wider exposure at startup.
        out.underconstrained=true;
        out.reason="insufficient bearing diversity";
      } else if(out.support.occluded()){
        out.underconstrained=true;
        out.reason="map predicts an earlier wall return";
      } else if(!out.underconstrained && !out.distinct_faces && out.best.quality<=out.alternative+out.separation){
        out.reason="insufficient separation at observed bearings";
      }
    }
    if(check_landmarks && out.confident()){
      for(const auto& rival:competitors){
        if(!rival.valid() || rival.quality<out.best.quality-.14 ||
           rival.inliers<out.best.inliers-.115) continue;
        if((out.best.pose.p-rival.pose.p).norm()<.52 &&
           out.best.pose.q.angularDistance(rival.pose.q)<.19) continue;
        if(!distinctGeometry(dense,out.best.pose,rival.pose)){
          out.underconstrained=true;
          out.reason="repeated geometry without distinguishing landmarks";
          break;
        }
      }
    }
    if(out.symmetric) out.reason="unresolved field symmetry";
  }
  out.refine_ms=1e3*elapsed(t);
  return out;
}
}  // namespace sentry
