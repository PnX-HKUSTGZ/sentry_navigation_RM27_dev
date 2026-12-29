#include "sentry/localizer.hpp"
#include "sentry/planner.hpp"
#include "sentry/perception.hpp"
#include <iostream>
#include <nlohmann/json.hpp>

namespace {
int trackReplay(){
  using namespace sentry;
  using Json=nlohmann::json;
  Tracker tracker;
  double stamp=-1.;
  std::string line;
  while(std::getline(std::cin,line)){
    Json input=Json::parse(line,nullptr,false);
    if(!input.is_array() || input.size()!=2 || !input.at(0).is_number() ||
       !input.at(1).is_array() || input.at(1).size()>4096) return 2;
    const double t=input.at(0);
    if(!(t>stamp) || !std::isfinite(t)) return 2;
    stamp=t;
    std::vector<Track> boxes;
    for(const auto& b:input.at(1)){
      if(!b.is_array() || (b.size()!=3 && b.size()!=8) ||
         !std::all_of(b.begin(),b.end(),[](const auto& x){return x.is_number();})) return 2;
      double x=b.at(0),y=b.at(1),r=b.at(2);
      if(!std::isfinite(x+y+r) || r<=0 || r>2) return 2;
      boxes.push_back({0,1,{x,y},V2::Zero(),r,t,t});
      // Three-value records predate contour logging. Replay those as
      // disks without fabricating shape information.
      if(b.size()==8){
        const V2 low(b.at(3).get<double>(),b.at(4).get<double>());
        const V2 high(b.at(5).get<double>(),b.at(6).get<double>());
        if(!low.allFinite() || !high.allFinite() || (low.array()>high.array()).any() ||
           (b.at(7)!=0 && b.at(7)!=1)) return 2;
        boxes.back().box={low,high,b.at(7).get<int>()};
      }
    }
    tracker.match(boxes,t);
    Json tracks=Json::array();
    for(const auto& o:tracker.tracks()) if(o.stamp==t)
      tracks.push_back({o.id,o.p.x(),o.p.y(),o.v.x(),o.v.y(),o.radius,t,o.hits});
    std::cout<<Json{{"scan",t},{"tracks",tracks}}.dump()<<'\n';
  }
  return 0;
}
}

int main(int argc,char**argv) {
  using namespace sentry;
  if(argc==2 && std::string(argv[1])=="tracks") return trackReplay();
  if(argc==2 && std::string(argv[1])=="envelope"){
    std::cout<<nlohmann::json{{"knots",kSupportKnots},{"radius",kRadius}}.dump()<<'\n';
    return 0;
  }
  if(argc<3) {std::cerr<<"sentry_inspect MAP_FOLDER SCAN.xyz [cuda|cpu] [joint_yaw] [side]\n";return 2;}
  World map(argv[1]);
  if(std::string(argv[2])=="routes"){
    PlannerConfig cfg;
    cfg.shortest=argc>3 && std::string(argv[3])=="shortest";
    Planner planner(map,cfg);
    for(int i=0;i<int(map.gates.size());++i){
      const auto& g=map.gates[i];
      std::cerr<<"gate "<<i<<" walls "<<g.extent(-1)<<" / "<<g.extent(1)
               <<" spacing "<<g.face_spacing;
      for(const auto& p:planner.links()) if(p.gate==i && p.dir().dot(g.axis)>0)
        std::cerr<<" from "<<p.entry.transpose()<<" to "<<p.exit.transpose();
      std::cerr<<"\n";
    }
    double x,y,u,v;
    while(std::cin>>x>>y>>u>>v){
      auto t=Clock::now();
      Plan plan=planner.plan({x,y},{u,v},{},0.);
      nlohmann::json path=nlohmann::json::array();
      for(const auto& p:plan.points) path.push_back({p.p.x(),p.p.y(),p.speed});
      std::cout<<nlohmann::json{{"ok",plan.valid()},{"error",plan.error},{"ms",elapsed(t)*1.e3},
        {"expanded",plan.expanded},{"gate",plan.crossing?plan.crossing->gate:-1},
        {"value",plan.estimate},{"path",path}}.dump()<<'\n';
    }
    return 0;
  }
  Localizer localizer(map);
  const bool use_cuda=argc>3 && std::string(argv[3])=="cuda";
  auto localize=[&](const Cloud& points,double joint,int side,const Q& level){
    auto loc=localizer.acquire(points,joint,level,use_cuda,side);
    auto base=loc.best.pose*mount(joint).inverse();
    std::cout<<nlohmann::json{{"ok",loc.confident()},{"backend",loc.backend},{"detail",loc.reason},
       {"n",loc.hypotheses},{"search_ms",loc.search_ms},{"refine_ms",loc.refine_ms},
       {"pose",{base.p.x(),base.p.y(),base.p.z(),base.heading()}},{"inliers",loc.best.inliers},
       {"quality",loc.best.quality},{"alternative",loc.alternative},{"weak_direction",loc.best.weak_direction},
       {"horizontal",loc.horizontal_support},{"wall_tiles",loc.wall_tiles},{"axis_error",loc.axis_error},
       {"axis_shift",loc.axis_shift},
       {"sectors",loc.support.sectors},{"conflict_ratio",loc.support.ratio()},{"separation",loc.separation},
       {"rmse",loc.best.rmse}}.dump()<<'\n';
    return loc.confident();
  };
  if(std::string(argv[2])=="batch"){
    // Each query is independent. No prior pose, odometry, or earlier answer
    // is shared between trials. Only the accelerator context persists.
    double header[6];
    while(std::cin.read(reinterpret_cast<char*>(header),sizeof(header))){
      const double count=header[0];
      if(!(count>=0 && count<=69120 && std::floor(count)==count)) return 2;
      Cloud points(static_cast<size_t>(count));
      static_assert(sizeof(Eigen::Vector3f)==12);
      if(!std::cin.read(reinterpret_cast<char*>(points.data()),12*points.size())) return 2;
      const V3 up(header[3],header[4],header[5]);
      if(!up.allFinite() || std::abs(up.norm()-1.)>.01 || up.z()<.75 ||
         !std::isfinite(header[1]+header[2]) || std::abs(header[2])>1) return 2;
      const Q level=Q(1.+up.z(),up.y(),-up.x(),0.).normalized();
      localize(points,header[1],int(header[2]),level);
    }
    return std::cin.eof() && !std::cin.gcount()?0:2;
  }
  const auto bytes=std::filesystem::file_size(argv[2]);
  auto data=readBinary<float>(argv[2],bytes/sizeof(float));
  if(data.size()%3) return 2;
  Cloud points;
  for(size_t i=0;i<data.size();i+=3) points.emplace_back(data[i],data[i+1],data[i+2]);
  return localize(points,argc>4?std::stod(argv[4]):0,argc>5?std::stoi(argv[5]):-1,Q::Identity())?0:1;
}
