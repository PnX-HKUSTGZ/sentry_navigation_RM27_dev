#include "sentry/face_motion.hpp"
#include <algorithm>
#include <bit>
#include <vector>

namespace sentry {
namespace {
constexpr std::uint32_t bit(int i){return std::uint32_t{1}<<i;}
}

FaceProfile FaceProfile::measure(std::span<const V2> points,const V2& ego){
  if(points.size()<240 || points.size()>24000 || !ego.allFinite()) return {};
  V2 low=points.front(),high=low;
  for(const auto& p:points){
    if(!p.allFinite()) return {};
    low=low.cwiseMin(p);high=high.cwiseMax(p);
  }
  const V2 delta=ego-.5*(high+low),span=high-low;
  const int k=std::abs(delta.x())>std::abs(delta.y())?0:1,j=1-k;
  if(span.maxCoeff()>.80 || span[j]<.12 ||
     delta.norm()>1.65 || std::abs(delta[k])<.45 || std::abs(low[j])>1000.) return {};
  const bool full=span[k]>=.40;
  const bool side=span[j]>=.44 && points.size()>=600;
  if(!full && !side) return {};
  FaceProfile out;
  out.axis=k;out.sign=delta[k]>0.?1:-1;
  out.first=int(std::floor(low[j]/pitch));
  const double front=out.sign>0?high[k]:-low[k];
  double second_low=high[j],second_high=low[j];
  bool first_low=true,first_high=true;
  std::array<std::vector<float>,columns> bins;
  for(const auto& p:points){
    const int i=int(std::floor(p[j]/pitch))-out.first;
    if(i<0 || i>=columns) return {};
    bins[i].push_back(float(out.sign*p[k]));
    if(p[j]==low[j] && first_low) first_low=false;
    else second_low=std::min(second_low,p[j]);
    if(p[j]==high[j] && first_high) first_high=false;
    else second_high=std::max(second_high,p[j]);
  }
  // A single detached reflection changes the raw span. Before using
  // the next edge for motion, require a dense band on that side and
  // no second return in the gap. Keep both raw extrema for collision
  // checks and for all tests that a stopped vehicle remains stopped.
  if(full && points.size()>=600){
    for(int i:{0,1}){
      const double edge=i?second_high:second_low;
      const double gap=i?high[j]-edge:edge-low[j];
      if(gap<.035 || gap>.19) continue;
      const auto count=std::count_if(points.begin(),points.end(),
                                    [&](const V2& p){return std::abs(p[j]-edge)<.015;});
      if(count>=16) out.inside[i]=float(edge);
    }
  }
  std::array<float,columns> depths;
  int patches=0;
  for(int i=0;i<columns;++i){
    auto& values=bins[i];
    if(values.size()<20) continue;
    auto mid=values.begin()+values.size()/2;
    std::nth_element(values.begin(),mid,values.end());
    // Exclude the trailing face, tangential beams down a side and
    // columns where two different depths have substantial support.
    const auto inliers=std::count_if(values.begin(),values.end(),
                          [&](float v){return std::abs(v-*mid)<.019;});
    if(10*inliers<7*int(values.size())) continue;
    if(side) depths[patches++]=*mid;
    if(!full || front-*mid>.090) continue;
    out.valid|=bit(i);out.distance[i]=*mid;
  }
  // Keep range outliers in the obstacle envelope. They cannot locate
  // the moving side if almost all points and many independent strips
  // lie on a different, coherent plane.
  if(patches>=9){
    auto mid=depths.begin()+patches/2;
    std::nth_element(depths.begin(),mid,depths.begin()+patches);
    const auto votes=std::count_if(depths.begin(),depths.begin()+patches,
                                  [&](float v){return std::abs(v-*mid)<.014;});
    if(5*votes>=4*patches){
      int ahead=0,near=0;
      for(const auto& p:points){
        const double d=out.sign*p[k]-*mid;
        ahead+=d>.075;
        near+=std::abs(d)<.045;
      }
      if(ahead<=2 && 5*near>=4*int(points.size())) out.plane=*mid;
    }
  }
  if(std::popcount(out.valid)>=3 || std::isfinite(out.plane) ||
     std::isfinite(out.inside[0]) || std::isfinite(out.inside[1])) return out;
  return {};
}

double FaceMotion::advance(const FaceProfile& face,const V2& normal,double stamp){
  if(face.axis<0 || face.axis>1 || (face.sign!=1 && face.sign!=-1) ||
     face.first< -25000 || face.first>25000 ||
     !normal.isApprox(face.sign*V2::Unit(face.axis)) ||
     !std::isfinite(stamp) || stamp<0. || std::popcount(face.valid)<3){
    *this={};return 0.;
  }
  if(stamp==last_) return 0.;
  if(stamp-last_<.055 || stamp-last_>.15 || history_.back().axis!=face.axis ||
     history_.back().sign!=face.sign) history_={};
  last_=stamp;
  std::array<double,FaceProfile::columns> shifts;
  int matched=0;
  for(int i=0;i<FaceProfile::columns;++i){
    if(!(face.valid&bit(i))) continue;
    std::array<float,4> old{};
    int n=0;
    for(const auto& prev:history_){
      const int j=face.first+i-prev.first;
      if(j<0 || j>=FaceProfile::columns || !(prev.valid&bit(j))) continue;
      old[n++]=prev.distance[j];
    }
    const int last=face.first+i-history_.back().first;
    if(n<3 || last<0 || last>=FaceProfile::columns ||
       !(history_.back().valid&bit(last))) continue;
    const double step=face.distance[i]-old[n-1];
    if(n==3) old.back()=std::numeric_limits<float>::infinity();
    std::sort(old.begin(),old.end());
    if(old[n-1]-old[0]>.012) continue;
    const double baseline=.5*(old[1]+old[n-2]);
    shifts[matched++]=step>.005?face.distance[i]-baseline:0.;
  }
  std::move(history_.begin()+1,history_.end(),history_.begin());
  history_.back()=face;
  if(matched<3) return 0.;
  auto middle=shifts.begin()+matched/2;
  std::nth_element(shifts.begin(),middle,shifts.begin()+matched);
  if(*middle<.0075 || *middle>.075) return 0.;
  const auto votes=std::count_if(shifts.begin(),shifts.begin()+matched,
                    [&](double d){return d>.005 && std::abs(d-*middle)<.005;});
  return votes>=3 && 3*votes>=2*matched?*middle:0.;
}
} // namespace sentry
