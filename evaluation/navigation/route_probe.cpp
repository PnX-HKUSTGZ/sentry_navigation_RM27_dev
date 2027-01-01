// Offline sensitivity test. Read only the seven-field perception records.
// Run on one continuous, pre-crossing approach to one unchanged goal.
#include "sentry/planner.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <sstream>

using namespace sentry;
int main(int argc,char** argv){
  if(argc!=6){
    std::cerr<<"usage: route_probe MAP X Y START END < traffic.jsonl\n";
    return 2;
  }
  World world(argv[1]);
  Planner planner(world,{});
  const V2 request(std::stod(argv[2]),std::stod(argv[3]));
  const V2 goal=planner.terminal(request,0.).value();
  std::cerr<<"terminal "<<goal.transpose()<<" dock "<<planner.needsDock(goal,0.)<<"\n";
  const double begin=std::stod(argv[4]),end=std::stod(argv[5]);
  RouteMemory memory;
  std::cout<<"t,x,y,phase,old_gate,live,base,selected,action,decisive_tracks\n";
  std::string line;
  while(std::getline(std::cin,line)){
    if(!line.starts_with("[0,")) continue;
    const auto r=nlohmann::json::parse(line);
    if(r.size()!=7 || r[1]<begin || r[1]>end || !r[2].get<bool>() ||
       (r[6]!="DRIVE" && r[6]!="WAIT")) continue;
    const double t=r[1],yaw=r[4][3];
    const V2 p(r[4][0],r[4][1]);
    std::vector<Track> cars;
    for(const auto& a:r[5]){
      Track o;
      o.id=a[0];o.p=V2(a[1],a[2]);o.v=V2(a[3],a[4]);
      o.radius=a[5];o.stamp=a[6];o.hits=a[7];
      cars.push_back(o);
    }
    auto search=[&](const auto& tracks){
      return planner.plan(p,goal,tracks,t,-1,yaw,0.,t-begin);
    };
    auto trial=search(cars);
    RouteDecision d;
    // The old recording cannot tell us which particular path was active.
    // Do not invent an old path, steering state or passage history.
    planner.stabilize(trial,nullptr,0,memory,d,p,goal,cars,t,-1,-1,yaw,0.,t-begin);
    std::cout<<t<<','<<p.x()<<','<<p.y()<<','<<r[6].get<std::string>()<<','
             <<d.candidate<<','<<d.live<<','<<d.base<<','<<trial.firstGate()<<','
             <<d.reason<<',';
    // Removing one archived observation is an offline ablation only.
    if(d.candidate>=0 || d.live<0.){
      for(size_t k=0;k<cars.size();++k){
        auto subset=cars;
        subset.erase(subset.begin()+k);
        const auto other=search(subset);
        if(other.valid() && (d.live<0. || other.estimate<d.live-2.))
          std::cout<<cars[k].id<<' ';
      }
    }
    std::cout<<'\n';
  }
}
