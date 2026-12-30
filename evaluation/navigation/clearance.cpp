// Offline mesh distance kernel. No ROS, simulator transport or navigation linkage.
#include <fcl/geometry/bvh/BVH_model.h>
#include <fcl/math/bv/OBBRSS.h>
#include <fcl/narrowphase/distance.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
using V=fcl::Vector3d;
using T=fcl::Transform3d;
using M=fcl::BVHModel<fcl::OBBRSSd>;

template<typename U> U read(){
  U x{};
  if(!std::cin.read(reinterpret_cast<char*>(&x),sizeof(x)))
    throw std::runtime_error("incomplete clearance input");
  return x;
}
V vertex(){
  auto p=read<std::array<double,3>>();
  V v(p.data());
  if(!v.allFinite()) throw std::runtime_error("nonfinite vertex");
  return v;
}
struct Bounds{
  V low=V::Constant(1e10),high=V::Constant(-1e10);
  void add(const V& v){low=low.cwiseMin(v);high=high.cwiseMax(v);}
  Bounds transform(const T& tf) const {
    const V c=tf*(.5*(low+high)),r=tf.linear().cwiseAbs()*(.5*(high-low));
    return {c-r,c+r};
  }
  double distance2(const Bounds& b) const{
    return (low-b.high).cwiseMax(b.low-high).cwiseMax(0.).squaredNorm();
  }
};
struct Mesh{
  std::unique_ptr<M> model=std::make_unique<M>();
  Bounds bounds;
  uint32_t roof=0,rail=0;
  Mesh(){
    auto n=read<uint32_t>();
    roof=read<uint32_t>();rail=read<uint32_t>();
    if(!n || n>300000) throw std::runtime_error("invalid triangle count");
    model->beginModel(n,3*n);
    for(uint32_t i=0;i<n;++i){
      V a=vertex(),b=vertex(),c=vertex();
      model->addTriangle(a,b,c);
      bounds.add(a);bounds.add(b);bounds.add(c);
    }
    if(model->endModel()!=fcl::BVH_OK) throw std::runtime_error("invalid mesh");
    model->computeLocalAABB();
  }
};
struct Minimum{
  // Report an upper search radius, never a fabricated positive clearance.
  double value=.21;
  int field=-1,part=-1;
  void consider(double gap,int i,int j){
    if(!std::isfinite(gap)) throw std::runtime_error("nonfinite distance");
    if(gap<value) {value=std::max(0.,gap);field=i;part=j;}
  }
  void emit() const{
    const double data[]={value,double(field),double(part)};
    std::cout.write(reinterpret_cast<const char*>(data),sizeof(data));
  }
};
template<bool roof_only> int score(){
  const auto nf=read<uint32_t>(),nt=read<uint32_t>();
  if(nf>5000 || nt>200000 || !nf || !nt) throw std::runtime_error("invalid workload size");
  const V pivot=vertex();
  std::vector<Mesh> field(nf),robot(9);
  fcl::DistanceRequestd request;
  const T fixed=T::Identity();
  for(uint32_t k=0;k<nt;++k){
    const V p=vertex();
    const auto q=read<std::array<double,4>>();
    const double yaw=read<double>(),roll=read<double>();
    const auto gate=read<uint32_t>();
    const bool upright=gate==(1u<<31);
    if(roof_only && (!gate || gate>=(1u<<31)))
      throw std::runtime_error("expected protected roof sample");
    Eigen::Quaterniond rotation(q[3],q[0],q[1],q[2]);
    if(!std::isfinite(rotation.norm()+yaw+roll) || std::abs(rotation.norm()-1.)>.002)
      throw std::runtime_error("invalid state");
    T base=T::Identity();
    base.translation()=p;
    base.linear()=rotation.normalized().toRotationMatrix();
    T turret=base;
    turret.rotate(Eigen::AngleAxisd(yaw,V::UnitZ()));
    T link=turret;
    link.translate(pivot);
    link.rotate(Eigen::AngleAxisd(-roll,V::UnitX()));
    Minimum body,roof,rails;
    for(int j=0;j<int(robot.size());++j){
      // The wheels have intentional rolling contact with the road. Include
      // them against the roof and sides but not in body-vs-ground scores.
      const bool wheel=j>=5;
      if(wheel && !gate) continue;
      const T& tf=j==4?link:(j==2 || j==3?turret:base);
      const auto& part=robot[j];
      auto box=part.bounds.transform(tf);
      for(int i=0;i<int(field.size());++i){
        const auto& object=field[i];
        // Upright gaps are reserved on level ground. Ignore only objects
        // entirely below the lower wheel band (including the road).
        // The ordinary body score still includes the complete scene.
        const bool top=object.roof & gate;
        if(roof_only && !top) continue;
        const bool side=upright ? object.bounds.high.z()>p.z()-.060 : bool(object.rail & gate);
        double limit=(roof_only || wheel)?0.:body.value;
        if(top) limit=std::max(limit,roof.value);
        if(!roof_only && side) limit=std::max(limit,rails.value);
        if(limit<=0. || box.distance2(object.bounds)>=limit*limit) continue;
        fcl::DistanceResultd result;
        const double gap=fcl::distance(part.model.get(),tf,object.model.get(),fixed,request,result);
        if(!roof_only && !wheel) body.consider(gap,i,j);
        if(top) roof.consider(gap,i,j);
        if(!roof_only && side) rails.consider(gap,i,j);
      }
    }
    if(!roof_only) body.emit();
    roof.emit();
    if(!roof_only) rails.emit();
  }
  return std::cin.peek()==std::char_traits<char>::eof() && std::cout.good()?0:2;
}
}
int main(){
  try {
    std::ios::sync_with_stdio(false);
    switch(read<uint32_t>()){
      case 0x52323743u: return score<false>(); // full audit, 9 doubles per pose
      case 0x52323752u: return score<true>();  // height sensitivity, 3 doubles
      default: throw std::runtime_error("invalid header");
    }
  }
  catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
