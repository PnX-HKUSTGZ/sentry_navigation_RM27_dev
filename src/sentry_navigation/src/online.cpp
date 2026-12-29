#include "sentry/online_map.hpp"
#include <bit>
#include <iostream>
#include <nlohmann/json.hpp>

// Replay a bounded keyframe journal in time order, without truth or the
// offline pose refinement. A diagnostic mask is never a navigable map.
int main(int argc,char** argv) try {
  using namespace sentry;
  static_assert(std::endian::native==std::endian::little && sizeof(Eigen::Vector3f)==12);
  if(argc!=3){
    std::cerr<<"usage: tools/nav online MAP_FOLDER OBSERVATIONS.bin\n";
    return 2;
  }
  World world(argv[1]);
  OnlineMap map(world);
  const auto original=world.terrain;
  std::ifstream input(argv[2],std::ios::binary);
  char magic[8];
  if(!input.read(magic,8) || std::string_view(magic,8)!="RM27SV01")
    throw std::runtime_error("bad survey header");
  double last=-1;
  using Json=nlohmann::json;
  Json changes=Json::array();
  std::vector<double> cost;
  while(input.peek()!=EOF) {
    std::array<double,12> a;
    if(!input.read(reinterpret_cast<char*>(a.data()),sizeof(a)) ||
       !std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);}) ||
       a[0]<=last || a[1]<1 || a[1]>5200 || std::floor(a[1])!=a[1] || cost.size()>=1350)
      throw std::runtime_error("invalid keyframe");
    Motion m;
    m.t=last=a[0];
    m.base={{a[2],a[3],a[4]},Q(a[8],a[5],a[6],a[7])};
    if(std::abs(m.base.q.norm()-1.)>.001) throw std::runtime_error("bad rotation");
    m.sensor=m.base*mount(a[9]);
    Cloud cloud(static_cast<size_t>(a[1]));
    if(!input.read(reinterpret_cast<char*>(cloud.data()),cloud.size()*12) ||
       !std::all_of(cloud.begin(),cloud.end(),[](const auto& v){return v.allFinite();}))
      throw std::runtime_error("bad cloud");
    auto begin=Clock::now();
    map.observe(cloud,m);
    if(map.apply(m.t,m.base.xy()))
      changes.push_back({m.t,map.added(),map.cleared()});
    cost.push_back(elapsed(begin)*1.e3);
  }
  if(cost.empty()) throw std::runtime_error("empty journal");
  std::sort(cost.begin(),cost.end());
  std::vector<int> added,removed;
  for(int i=0;i<int(original.size());++i){
    double delta=world.terrain[i].blocked-original[i].blocked;
    if(delta>0.) added.push_back(i);
    if(delta<0.) removed.push_back(i);
  }
  std::cout<<Json{{"frames",cost.size()},{"supported",map.supported()},
    {"added",added},{"removed",removed},{"updates",changes},{"p95_ms",cost[size_t(cost.size()*.95)]},
    {"peak_ms",cost.back()}}.dump()<<"\n";
  return 0;
} catch(const std::exception& e){
  std::cerr<<e.what()<<"\n";return 2;
}
