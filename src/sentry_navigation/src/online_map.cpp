#include "sentry/online_map.hpp"
#include <bit>
#include <opencv2/imgproc.hpp>

namespace sentry {
namespace {
uint8_t bearing(double x,double y){
  return uint8_t(1U << ((x>0?1:0) | (y>0?2:0) | (std::abs(x)>std::abs(y)?4:0)));
}
}

OnlineMap::OnlineMap(World& w):world_(w),data_(w.terrain.size()),eligible_(w.terrain.size()),
                             anchored_(w.terrain.size()){
  cv::Mat mask(w.h,w.w,CV_8U),labels;
  for(int i=0;i<w.w*w.h;++i) {
    const auto& cell=w.terrain[i];
    mask.data[i]=cell.blocked!=0;
    // A flat-area update cannot revise the boundary, a landing, a ramp,
    // either row of rails or the clearance below a crossbeam.
    if((!w.perimeter.empty() && w.perimeter[i]) ||
       i%w.w<3 || i%w.w>=w.w-3 || i/w.w<3 || i/w.w>=w.h-3 || cell.slope>.10)
      continue;
    if(!cell.blocked && (w.clearance[i]<.175 || cell.headroom<.60)) continue;
    if(std::any_of(w.gates.begin(),w.gates.end(),[&](const Gate& gate){
      const double s=gate.along(w.center(i));
      return std::abs(s)<gate.extent(s)+.95 && std::abs(gate.lateral(w.center(i)))<.85;
    })) continue;
    eligible_[i]=1;
  }
  const int n=cv::connectedComponents(mask,labels,8,CV_32S);
  std::vector<std::vector<int>> regions(n);
  for(int i=0;i<w.w*w.h;++i){
    const int label=labels.ptr<int>()[i];
    if(label) regions[label].push_back(i);
  }
  for(auto& region:regions){
    if(region.size()<15 || region.size()>650) continue;
    const float level=w.terrain[region.front()].z;
    if(std::all_of(region.begin(),region.end(),[&](int i){
        return eligible_[i] && std::abs(w.terrain[i].z-level)<.045;
    })) isolated_.push_back(std::move(region));
  }
}

void OnlineMap::observe(const Cloud& scan,const Motion& m){
  if(frames_>=1350 || !std::isfinite(m.t) || m.t-last_<.175) return;
  const auto& w=world_;
  ++frames_;
  last_=m.t;
  const auto r=m.sensor.q.toRotationMatrix();
  const V3 origin=m.sensor.p;
  for(size_t k=0;k<scan.size();++k){
    if(!scan[k].allFinite()) continue;
    const V3 ray=r*scan[k].cast<double>();
    const V3 point=origin+ray;
    const double range=ray.head<2>().norm();
    if(range<.43) continue;
    const auto side=bearing(ray.x(),ray.y());
    const int i=w.cell(point.head<2>());
    if(i>=0 && range<7.2){
      auto& d=data_[i];
      const double dz=point.z()-w.terrain[i].z;
      if(std::abs(dz)<.045){
        if(!d.floor.count) ++surveyed_;
        d.floor.see(frames_);
      } else if(dz>.073 && dz<.237) {
        if(!d.body.count){
          if(eligible_[i] && !w.terrain[i].blocked) possible_.push_back(i);
          d.first_hit=m.t;
        }
        d.body.see(frames_);
        d.bearings|=side;
      } else if(dz>=.237 && dz<.410) d.overhang.see(frames_);
      else if(dz>.52 && dz<1.5) d.tall.see(frames_);
    }
    // Count independent exposures at wheel and body height, never the
    // number of points in one scan. Stop short of the measured endpoint.
    if((k+frames_)%3 || range<.68) continue;
    const double end=std::min(7.2,range-.14);
    const V3 step=ray/range;
    const double pitch=std::clamp(.86*w.res,.015,.054);
    for(double s=.48+pitch*((frames_%7)/7.);s<end;s+=pitch){
      const V3 check=origin+s*step;
      const int j=w.cell(check.head<2>());
      if(j<0) break;
      if(!eligible_[j]) continue;
      const double z=check.z()-w.terrain[j].z;
      if(z<=.045 || z>=.405) continue;
      auto& d=data_[j];
      if(z<.138) d.low.see(frames_);
      else if(z<.232) d.high.see(frames_);
      else if(z>.265) d.head.see(frames_);
      else continue;
      d.free_bearings|=side;
    }
  }
}

bool OnlineMap::apply(double time,const V2& body){
  if(frames_==checked_ || time<next_) return false;
  checked_=frames_;
  next_=time+1.2;
  auto& w=world_;
  const int before=added_+cleared_;
  // Eliminate only an entire isolated drawing object. Every cell needs
  // repeated through-rays in both bands and a locally measured support.
  // A small conflict vetoes the whole component instead of carving a hole.
  for(auto& area:isolated_){
    if(area.empty()) continue;
    int floor=0;
    bool clear=true;
    for(int i:area){
      const auto& d=data_[i];
      if(d.body.count || d.overhang.count || d.tall.count || d.head.count<3 ||
         std::min(d.low.count,d.high.count)<4 ||
         std::popcount(d.free_bearings)<2){clear=false;break;}
      floor+=d.floor.count>=2;
      bool support=false;
      for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x){
        int j=i+x+y*w.w;
        if(data_[j].floor.count>=2 && std::abs(w.terrain[j].z-w.terrain[i].z)<.03)
          support=true;
      }
      if(!support){clear=false;break;}
    }
    if(!clear || floor<.75*area.size()) continue;
    for(int i:area){
      auto& cell=w.terrain[i];
      cell.blocked=0;
      if(cell.headroom<.243) cell.headroom=kUpright+.017;
      ++cleared_;
    }
    area.clear();
  }
  // Only persistent structure above the height of nearby low vehicles can
  // change the grid. Compact and transient obstacles remain in the tracker.
  for(int i:possible_){
    auto& cell=w.terrain[i];
    const auto& d=data_[i];
    if(cell.blocked || d.body.count<4 || time-d.first_hit<1.8 ||
       std::popcount(d.bearings)<2 || d.floor.count>=2 || d.low.count>=4 ||
       d.high.count>=4 || (body-w.center(i)).squaredNorm()<.72*.72) continue;
    int support=0,tall=0;
    for(int dy=-2;dy<=2;++dy) for(int dx=-2;dx<=2;++dx){
      const auto& neighbor=data_[i+dx+w.w*dy];
      support+=neighbor.body.count>=3;
      tall+=neighbor.tall.count>=3;
    }
    if(support<4 || tall<3) continue;
    cell.blocked=1;
    ++added_;
    // A tall column may stand on a much wider raised plinth. Mark the
    // region in which independent low returns may extend the footprint.
    // Extensions can never become new seeds or grow across the arena.
    const int span=std::min(16,int(std::ceil(.43/w.res)));
    for(int y=-span;y<=span;++y) for(int x=-span;x<=span;++x){
      const int j=w.index(i%w.w+x,i/w.w+y);
      if(j>=0 && (x*x+y*y)*w.res*w.res<=.43*.43) anchored_[j]=1;
    }
  }
  for(int i:possible_){
    const auto& d=data_[i];
    if(!anchored_[i] || w.terrain[i].blocked || d.floor.count>=2 || d.low.count>=3 ||
       d.body.count<3 || std::popcount(d.bearings)<2 || time-d.first_hit<1.8 ||
       (body-w.center(i)).squaredNorm()<.72*.72) continue;
    int support=0;
    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x){
      const auto& a=data_[i+x+w.w*y];
      support+=a.body.count>=2 && a.floor.count<2 && a.low.count<3;
    }
    if(support<4) continue;
    w.terrain[i].blocked=1;
    ++added_;
  }
  if(added_+cleared_==before) return false;
  ++revisions_;
  w.distances();
  return true;
}
} // namespace sentry
