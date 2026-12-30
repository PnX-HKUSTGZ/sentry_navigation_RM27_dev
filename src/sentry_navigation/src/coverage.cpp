#include "sentry/planner.hpp"
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <nlohmann/json.hpp>

namespace {
using namespace sentry;
using Json=nlohmann::json;

struct Components{
  explicit Components(const World& map,const Planner& planner, bool links,bool level=false){
    // The level subgraph is a diagnostic subset. Do not modify the grid
    // consumed by either planner. Include low beams only after checking
    // the grade along their whole protected axis.
    labels.assign(map.w*map.h,-1);
    auto& id=labels;
    const auto eligible=[&](int i) {
      return planner.standable(i) && (!level || map.terrain[i].slope<=.085);
    };
    std::vector<int> through(id.size(),-1);
    if(links) for(const auto& p:planner.links()){
      if(level){
        const int steps=std::max(1,int(std::ceil((p.exit-p.entry).norm()/(.5*map.res))));
        const auto z=map.terrain[map.cell(p.entry)].z;
        int k=0;
        for(;k<=steps;++k){
          const int i=map.cell(p.entry+(double(k)/steps)*(p.exit-p.entry));
          if(map.excluded(i) || map.terrain[i].slope>.085 ||
             std::abs(map.terrain[i].z-z)>.035) break;
        }
        if(k<=steps) continue;
      }
      through[map.cell(p.entry)]=map.cell(p.exit);
    }
    for(int seed=0;seed<int(id.size());++seed){
      if(id[seed]>=0 || !eligible(seed))continue;
      const int n=sizes.size();
      std::vector<int> pending{seed};id[seed]=n;
      auto visit=[&](int v) {
        if(v>=0 && id[v]<0 && eligible(v)) {id[v]=n;pending.push_back(v);}
      };
      // A non-cutting diagonal can be decomposed into two axial moves,
      // so four-connected reachability equals that of the eight-way search.
      for(size_t k=0;k<pending.size();++k){
        const int i=pending[k],x=i%map.w,y=i/map.w;
        visit(map.index(x-1,y));visit(map.index(x+1,y));
        visit(map.index(x,y-1));visit(map.index(x,y+1));visit(through[i]);
      }
      sizes.push_back(pending.size());
      V2 lo=map.center(seed),hi=lo;
      int room=seed;
      for(int i:pending){
        lo=lo.cwiseMin(map.center(i));hi=hi.cwiseMax(map.center(i));
        if(map.clearance[i]>map.clearance[room]) room=i;
      }
      const auto p=map.center(room);
      regions.push_back({{"cells",pending.size()},{"bounds",{lo.x(),lo.y(),hi.x(),hi.y()}},
                         {"widest",{p.x(),p.y(),map.terrain[room].z}},
                         {"max_clearance",map.clearance[room]}});
      if(pending.size()>largest.size()) largest.swap(pending);
    }
    std::sort(sizes.rbegin(),sizes.rend());
  }
  std::vector<int> labels;
  std::vector<size_t> sizes;
  std::vector<int> largest;
  Json regions=Json::array();
};
// Static route audit only. Include the swept route through each portal,
// even when the entrance and exit have identical floor heights.
struct Profile {
  explicit Profile(const World& w):map(w) {}
  const World& map;
  std::vector<float> heights;
  std::vector<int> crossings;
  double slope=0.,passage_slope=0.;
  void sample(const V2& a,const V2& b,bool crossing=false){
    const double length=(b-a).norm();
    const int steps=std::max(1,int(std::ceil(length/(.5*map.res))));
    if(heights.empty()) heights.push_back(map.terrain[map.cell(a)].z);
    for(int j=1;j<=steps;++j){
      const V2 p=a+(double(j)/steps)*(b-a);
      const auto& ground=map.terrain[map.cell(p)];
      if(ground.slope>.085) (crossing?passage_slope:slope)+=length/steps;
      if(heights.back()!=ground.z) heights.push_back(ground.z);
    }
  }
};

struct Trip {
  double eta=0,length=0,planning=0;
  int calls=0,passages=0,folds=0;
  std::string error;
  V2 failed_at=V2::Zero();
  bool narrow=false;
};

// One route may chain a folded tunnel and an upright gap. Only the
// first one incurs the actuator handshake. Keep the two counts separate
// when looking for unusually expensive routes to exercise in simulation.
struct Distribution {
  std::vector<double> times;
  double longest=-1.;
  Json example;
  void add(const Trip& trip,int index,const V2& start,double yaw,const V2& end,double target){
    times.push_back(trip.eta);
    if(trip.eta>longest){
      longest=trip.eta;
      example={{"pair",index},{"from",{start.x(),start.y(),yaw}},
               {"to",{end.x(),end.y(),target}},{"length_m",trip.length}};
    }
  }
  Json summarize(double budget){
    std::sort(times.begin(),times.end());
    const auto rank=[&](double q){return times[size_t(std::ceil(q*times.size()))-1];};
    Json row={{"pairs",times.size()},{"p50_s",rank(.50)},{"p95_s",rank(.95)},
              {"max_s",longest},{"longest",example}};
    if(budget>0.) row["over_budget"]=times.end()-std::upper_bound(times.begin(),times.end(),budget);
    return row;
  }
};

// A position on the main component can admit the requested orientation
// without admitting a turn. Audit local entry AND departure separately
// from the long, axis-aligned part of the journey. This geometric check
// is independent of controller tracking and of simulation scoring.
struct Maneuvers {
  const Planner& planner;
  int turns=0,shoulders=0,landings=0,bends=0,corners=0,oriented=0,failed=0;
  Json examples=Json::array();
  static constexpr double step=.005;

  bool chord(const V2& a,const V2& b,double yaw,bool docking=false) const {
    if(!(docking?planner.dockClear(a,b,yaw):planner.fixedHeading(a,b,yaw))) return false;
    // Independently exercise pose checks between the endpoints of each
    // exact grid traversal, including both endpoints and raster seams.
    const int n=std::max(1,int(std::ceil((b-a).norm()/step)));
    for(int k=0;k<=n;++k){
      const V2 p=a+(b-a)*(double(k)/n);
      if(!planner.poseClear(p,yaw) && !(docking && planner.dockClear(p,p,yaw))) return false;
    }
    return true;
  }
  bool check(const V2& p,double yaw){
    const auto fail=[&](const char* why){
      ++failed;
      if(examples.size()<12) examples.push_back({p.x(),p.y(),yaw,why});
      return false;
    };
    if(!planner.dockingPose(p,yaw)) return fail("POSE");
    if(planner.pivotClear(p)){++turns;return true;}
    if(planner.needsDock(p,yaw)){
      const auto pivot=planner.dockPivot(p,yaw);
      if(!pivot || !planner.pivotClear(*pivot)) return fail("ORIENTED_PIVOT");
      const auto in=planner.bayStep(*pivot,p,yaw),out=planner.bayStep(p,*pivot,yaw);
      if(!in || !out || !chord(*pivot,*in,yaw,true) || !chord(*in,p,yaw,true) ||
         !chord(p,*out,yaw,true) || !chord(*out,*pivot,yaw,true)) return fail("ORIENTED_APPROACH");
      ++oriented;
      return true;
    }
    if(const auto q=planner.bayLanding(p)){
      const auto in=planner.bayStep(*q,p,yaw),out=planner.bayStep(p,*q,yaw);
      if(!in || !out || !planner.pivotClear(*q)) return fail("LANDING");
      if(!chord(*q,*in,yaw) || !chord(*in,p,yaw) ||
         !chord(p,*out,yaw) || !chord(*out,*q,yaw)) return fail("BEND");
      ++landings;
      bends+=*in!=p || *out!=*q;
      return true;
    }
    const auto q=planner.turningPoint(p,p,0.,yaw);
    if(!q){
      const auto pivot=planner.cornerPivot(p,p,0.,yaw);
      if(!pivot || !planner.pivotClear(*pivot)) return fail("PIVOT");
      for(double heading:{0.,yaw}){
        const auto in=planner.bayStep(*pivot,p,heading),out=planner.bayStep(p,*pivot,heading);
        if(!in || !out || !chord(*pivot,*in,heading) || !chord(*in,p,heading) ||
           !chord(p,*out,heading) || !chord(*out,*pivot,heading)) return fail("CORNER");
      }
      ++corners;
      return true;
    }
    if(!planner.pivotClear(*q)) return fail("PIVOT");
    if(!chord(*q,p,yaw) || !chord(p,*q,yaw) ||
       !chord(*q,p,0.) || !chord(p,*q,0.)) return fail("CHORD");
    ++shoulders;
    return true;
  }
  int success() const {return turns+shoulders+landings+corners+oriented;}
  Json report() const {
    return {{"full_turn",turns},{"shoulder",shoulders},{"bay",landings},
            {"bay_with_bend",bends},{"corner",corners},{"oriented",oriented},{"success",success()},
            {"failed",failed},{"examples",examples},{"sample_step_m",step}};
  }
};

Json nearWalls(const World& map,int repeats,const PlannerConfig& cfg){
  Planner planner(map,cfg);
  const Components total(map,planner,true);
  std::vector<bool> main(map.w*map.h);
  for(int i:total.largest) main[i]=true;
  Maneuvers audit{planner};
  constexpr unsigned seed=202712;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> shift(-.499*map.res,.499*map.res),angle(-kPi,kPi);
  int sampled=0,refused=0,isolated=0,projected=0,cells=0,off_grid=0;
  for(int i=0;i<map.w*map.h;++i){
    if(!planner.standable(i) || map.clearance[i]>.48) continue;
    ++cells;
    for(int j=0;j<repeats;++j){
      ++sampled;
      const double dy=shift(rng),dx=shift(rng),yaw=angle(rng);
      const V2 requested=map.center(i)+V2(dx,dy);
      const auto p=planner.terminal(requested,yaw);
      if(!p){++refused;continue;}
      // A terminal in the continuous support strip still belongs to
      // its original approach. Audit it, including both directions.
      const bool outside=!planner.standable(*p);
      if(!main[outside?i:map.cell(*p)]){++isolated;continue;}
      off_grid+=outside;
      projected+=(*p-requested).norm()>1e-8;
      audit.check(*p,yaw);
    }
  }
  return {{"mode",map.mode},{"seed",seed},{"connected",total.sizes},{"near_cells",cells},
          {"per_cell",repeats},{"sampled",sampled},{"refused",refused},{"isolated",isolated},
          {"projected",projected},{"off_grid_endpoints",off_grid},{"attempts",sampled-refused-isolated},
          {"success",audit.success()},{"maneuvers",audit.report()}};
}

Trip travel(Planner& planner,const V2& start,const V2& goal,const PlannerConfig& config,
            bool check_hull,double start_yaw,double goal_yaw,Profile* profile=nullptr) {
  Trip trip;
  V2 p=start;
  while(trip.calls<=int(planner.links().size())){
    const auto begin=Clock::now();
    const auto a=planner.plan(p,goal,{},0.,-1,trip.calls==0?start_yaw:0.,goal_yaw,trip.eta);
    trip.planning+=elapsed(begin)*1000;
    ++trip.calls;
    if(!a.valid()){trip.error=a.error;return trip;}
    auto add_dock=[&](const V2& from,const V2& to,double angle){
      const auto via=planner.bayStep(from,to,angle);
      if(!via) return false;
      const double length=(*via-from).norm()+(to-*via).norm();
      if(profile){profile->sample(from,*via);profile->sample(*via,to);}
      trip.eta+=length/.34;trip.length+=length;
      return true;
    };
    if(a.departure && !add_dock(p,*a.departure,start_yaw)){
      trip.error="DOCK";trip.failed_at=p;return trip;
    }
    trip.length+=a.points.back().s;
    double speed=0;
    for(size_t k=1;k<a.points.size();++k){
      const double ds=a.points[k].s-a.points[k-1].s;
      const double next=std::min(a.points[k].speed,std::sqrt(speed*speed+2.*config.braking*ds));
      trip.eta+=2.*ds/std::max(.20,speed+next);speed=next;
      const auto& x=a.points[k-1].p;
      const auto& y=a.points[k].p;
      if(!planner.segment(x,y)) {trip.error="SEGMENT";trip.failed_at=x;return trip;}
      if(profile) profile->sample(x,y);
      if(check_hull){
        // The planner's grid checks and the continuous chassis envelope
        // are different predicates. Audit chords at <= 1 cm spacing.
        const int samples=std::max(1,int(std::ceil(ds/.01)));
        for(int n=1;n<=samples;++n){
          const V2 point=x+(y-x)*(double(n)/samples);
          if(!planner.poseClear(point,0.)){
            trip.error="HULL";trip.failed_at=point;
            return trip;
          }
          if(!trip.narrow && !planner.spinClear(point)) trip.narrow=true;
        }
      }
    }
    if(!a.crossing){
      if(a.approach && !add_dock(*a.approach,goal,goal_yaw)){
        trip.error="DOCK";trip.failed_at=*a.approach;
      }
      return trip;
    }
    ++trip.passages;
    const auto& edge=*a.crossing;
    trip.folds+=!edge.upright();
    const auto length=(edge.exit-edge.entry).norm();
    if(edge.upright() && (!planner.spinClear(edge.entry) || !planner.spinClear(edge.exit) ||
       planner.uprightMargin(edge.entry,edge.exit)<.030)){
      trip.error="UPRIGHT_CLEARANCE";trip.failed_at=edge.entry;return trip;
    }
    if(profile){
      profile->crossings.push_back(edge.gate);
      profile->sample(edge.entry,edge.exit,true);
    }
    trip.eta+=edge.duration(config.handshake_cost);
    trip.length+=length;
    p=edge.exit;
  }
  trip.error="PORTAL_CYCLE";return trip;
}
// Read paired, reproducible requests from stdin. Both planners use the
// same map, geometry, speed limits, smoothing and protected connections.
// Only the extra cost of graded cells/links is disabled in the control.
int profiles(const World& map,const PlannerConfig& standard){
  auto control=standard;
  control.prefer_level=false;
  Planner planner(map,standard),baseline(map,control);
  const Components level(map,planner,true,true);
  double a,b;
  V2 x,y;
  while(std::cin>>x.x()>>x.y()>>a>>y.x()>>y.y()>>b){
    if(!x.allFinite() || !y.allFinite() || !std::isfinite(a+b)) return 2;
    const auto start=planner.terminal(x,a),goal=planner.terminal(y,b);
    if(!start || !goal){
      std::cout<<Json{{"error","TERMINAL"}}.dump()<<'\n';
      continue;
    }
    const int i=level.labels[map.cell(*start)],j=level.labels[map.cell(*goal)];
    auto test=[&](Planner& driver,const PlannerConfig& cfg){
      Profile profile(map);
      const auto r=travel(driver,*start,*goal,cfg,true,a,b,&profile);
      if(profile.heights.size()==1) profile.heights.push_back(profile.heights.front());
      return Json{{"error",r.error},{"length_m",r.length},{"eta_s",r.eta},{"ms",r.planning},
                  {"calls",r.calls},{"gates",profile.crossings},{"heights",profile.heights},
                  {"grade_m",profile.slope},{"passage_grade_m",profile.passage_slope}};
    };
    auto old=test(baseline,control);
    auto current=test(planner,standard);
    std::cout<<Json{{"level_graph",i>=0 && i==j},{"control",old},{"preferred",current},
                     {"start_offset_m",(*start-x).norm()},{"goal_offset_m",(*goal-y).norm()}}.dump()<<'\n';
  }
  return std::cin.eof()?0:2;
}

Json assess(const World& map,int trials,bool continuous,double budget,const PlannerConfig& cfg){
  auto shortest=cfg;shortest.shortest=true;
  Planner planner(map,cfg),distance(map,shortest);
  const Components walking(map,planner,false),total(map,planner,true);
  if(total.largest.empty()) throw std::runtime_error("no reachable positions");
  std::vector<double> times;
  std::mt19937 seed(27);
  std::uniform_int_distribution<size_t> choose(0,total.largest.size()-1);
  std::uniform_real_distribution<double> offset(-map.res*.499,map.res*.499);
  std::uniform_real_distribution<double> angle(-kPi,kPi);
  int sampled=0,refused=0,projected=0,narrow=0,axis_only=0;
  int time_failed=0,distance_failed=0;
  Maneuvers audit{planner};
  double largest_shift=0.;
  auto location=[&](int i)->std::pair<V2,double>{
    for(int attempt=0;attempt<1000;++attempt){
      ++sampled;
      const V2 cell=map.center(total.largest[choose(seed)]);
      if(!continuous) return {cell,0.};
      const double dx=offset(seed), dy=offset(seed);
      const V2 target=cell+V2(dx,dy);
      const double yaw=i%2?angle(seed):0.;
      const auto accepted=planner.terminal(target,yaw);
      if(!accepted){++refused;continue;}
      if(!planner.dockingPose(*accepted,yaw)) throw std::runtime_error("Invalid terminal pose");
      if(!planner.spinClear(*accepted)) ++axis_only;
      audit.check(*accepted,yaw);
      const double shift=(*accepted-target).norm();
      if(shift>1e-8) ++projected;
      largest_shift=std::max(largest_shift,shift);
      return {*accepted,yaw};
    }
    throw std::runtime_error("Cannot sample any valid continuous target");
  };
  int success=0,quicker=0,slower=0,links=0;
  double time_eta=0,short_eta=0,time_length=0,short_length=0;
  int gained_spin=0,lost_spin=0,slower_with_spin=0;
  std::map<std::pair<int,int>,Distribution> groups;
  double extra_seconds=0.,largest_extra=0.;
  Json worst=nullptr;
  Json failures=Json::array();
  for(int i=0;i<trials;++i){
    const int before=audit.failed;
    const auto [start,start_yaw]=location(i);
    const auto [goal,goal_yaw]=location(i/2);
    auto a=travel(planner,start,goal,cfg,continuous,start_yaw,goal_yaw);
    auto b=travel(distance,start,goal,cfg,continuous,start_yaw,goal_yaw);
    if(!a.error.empty() || !b.error.empty() || before!=audit.failed){
      time_failed+=!a.error.empty();
      distance_failed+=!b.error.empty();
      auto p=a.error.empty()?b.failed_at:a.failed_at;
      if(failures.size()<12) failures.push_back({start.x(),start.y(),goal.x(),goal.y(),a.error,b.error,p.x(),p.y(),
                                                 before!=audit.failed?"MANEUVER":""});
      continue;
    }
    ++success;
    narrow+=a.narrow;
    groups[{a.folds,a.passages-a.folds}].add(a,i,start,start_yaw,goal,goal_yaw);
    links+=a.passages;
    quicker+=a.eta+.025<b.eta;
    slower+=a.eta>b.eta+.025;
    gained_spin+=!a.narrow && b.narrow;
    lost_spin+=a.narrow && !b.narrow;
    if(a.eta>b.eta+.025){
      slower_with_spin+=!a.narrow && b.narrow;
      extra_seconds+=a.eta-b.eta;
      if(a.eta-b.eta>largest_extra){
        largest_extra=a.eta-b.eta;
        worst={{"pair",i},{"from",{start.x(),start.y(),start_yaw}},
               {"to",{goal.x(),goal.y(),goal_yaw}},{"time_model_s",a.eta},
               {"distance_model_s",b.eta}};
      }
    }
    time_eta+=a.eta;short_eta+=b.eta;time_length+=a.length;short_length+=b.length;
    times.push_back(a.planning/a.calls);
  }
  std::sort(times.begin(),times.end());
  Json result{{"mode",map.mode},{"free",std::accumulate(total.sizes.begin(),total.sizes.end(),0u)},
     {"ordinary_components",walking.sizes},{"connected",total.sizes},{"regions",total.regions},
     {"directed_passages",planner.links().size()},
     {"attempts",trials},{"success",success},{"links",links},{"quicker",quicker},{"slower",slower},
     {"time_model_s",time_eta},{"distance_model_s",short_eta},{"time_m",time_length},
     {"distance_m",short_length},{"failures",failures}};
  result["time_failures"]=time_failed;
  result["distance_failures"]=distance_failed;
  auto& durations=result["time_by_passages"]=Json::array();
  for(auto& [counts,timings]:groups){
    auto row=timings.summarize(budget);
    row["folded"]=counts.first;
    row["upright"]=counts.second;
    durations.push_back(std::move(row));
  }
  if(budget>0.) result["leg_budget_s"]=budget;
  result["paired"]={{"tie_tolerance_s",.025},{"tied",success-quicker-slower},
                    {"slower_total_extra_s",extra_seconds},
                    {"slower_max_extra_s",largest_extra},{"worst",worst}};
  auto& gaps=result["upright_links"]=Json::array();
  for(const auto& link:planner.links()) if(link.upright())
    gaps.push_back({{"entry",{link.entry.x(),link.entry.y()}},
                    {"exit",{link.exit.x(),link.exit.y()}},
                    {"heading",link.heading()},{"margin",link.margin}});
  if(continuous){
    result["maneuvers"]=audit.report();
    result["paired"]["gained_spin_clearance"]=gained_spin;
    result["paired"]["lost_spin_clearance"]=lost_spin;
    result["paired"]["slower_with_gained_spin"]=slower_with_spin;
    result["continuous"]={{"sampled",sampled},{"refused",refused},{"projected",projected},
        {"max_projection_m",largest_shift},{"terminals_without_full_turn",axis_only},
        {"paths_without_full_turn",narrow},{"hull_sample_step_m",.01}};
  }
  if(!times.empty()) {
    result["ms_per_plan_median"]=times[times.size()/2];
    result["ms_per_plan_p95"]=times[size_t(times.size()*.95)];
  }
  return result;
}
}
int main(int argc,char** argv) try {
  const auto usage=[](std::ostream& out){
    out<<"sentry_coverage MAP [COUNT [--continuous | --near-walls]] [--drive-estimate-ms N] [--protocol FILE]\n"
          "sentry_coverage MAP --profiles [--drive-estimate-ms N] [--protocol FILE] < queries.txt\n";
  };
  if(argc>1 && (std::string(argv[1])=="--help" || std::string(argv[1])=="-h")){
    usage(std::cout);
    return 0;
  }
  double budget=0.;
  if(argc>=3 && std::string(argv[argc-2])=="--protocol"){
    std::ifstream input(argv[argc-1]);
    if(!input) throw std::runtime_error("cannot open evaluation protocol");
    budget=Json::parse(input).at("leg_sim_s").get<double>();
    if(!(std::isfinite(budget) && budget>0.)) return 2;
    argc-=2;
  }
  sentry::PlannerConfig cfg;
  int estimate=0;
  if(argc>=4 && std::string(argv[argc-2])=="--drive-estimate-ms"){
    size_t n=0;
    estimate=std::stoi(argv[argc-1],&n);
    if(argv[argc-1][n]!='\0' || estimate<0 || estimate>40){usage(std::cerr);return 2;}
    cfg.drive_delay=estimate*.001;
    argc-=2;
  }
  if(argc<2 || argc>4){usage(std::cerr);return 2;}
  if(!std::filesystem::is_regular_file(sentry::Path(argv[1])/"terrain.json"))
    throw std::runtime_error("expected a map folder containing terrain.json");
  if(argc==3 && std::string(argv[2])=="--profiles") return profiles(sentry::World(argv[1]),cfg);
  const bool continuous=argc==4 && std::string(argv[3])=="--continuous";
  const bool walls=argc==4 && std::string(argv[3])=="--near-walls";
  if(argc==4 && !continuous && !walls){usage(std::cerr);return 2;}
  size_t consumed=0;
  const int trials=argc>2?std::stoi(argv[2],&consumed):100;
  if(trials<=0 || (argc>2 && argv[2][consumed]!='\0')){usage(std::cerr);return 2;}
  const sentry::World map(argv[1]);
  auto result=walls?nearWalls(map,trials,cfg):assess(map,trials,continuous,budget,cfg);
  result["drive_estimate_ms"]=estimate;
  std::cout<<result.dump(2)<<"\n";
  return result["attempts"]>0 && result["attempts"]==result["success"]?0:1;
} catch(const std::exception& error){
  std::cerr<<"sentry_coverage failed. "<<error.what()<<'\n';
  return 2;
}
