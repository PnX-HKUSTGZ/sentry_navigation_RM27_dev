#include "sentry/estimator.hpp"
#include "sentry/perception.hpp"
#include <array>
#include <bit>
#include <iostream>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

namespace {
using namespace sentry;
template<size_t N>
std::array<double,N> values(std::istream& file) {
  std::array<double,N> data{};
  if(!file.read(reinterpret_cast<char*>(data.data()),sizeof(data)) ||
     !std::all_of(data.begin(),data.end(),[](double x){return std::isfinite(x);}))
    throw std::runtime_error("invalid sensor sample");
  return data;
}
struct Interval {
  int side=-1;
  double begin=0.,stop=0.,width=0.,centre=0.;
};

// The companion journal contains encoder-centred delayed exposures and
// the first full recovery scans. No pose prior is supplied by the run.
// The estimator has to build its own pre-gap state from sensors.bin.
struct GapReplay {
  struct Record{double t,yaw;Cloud points;std::vector<float> times;};
  std::deque<Record> history,fresh;
  double fix=-1.,first=-1.;
  explicit GapReplay(const Path& path){
    if(std::filesystem::file_size(path)>16*1024*1024)
      throw std::runtime_error("oversized gap journal");
    std::ifstream input(path,std::ios::binary);
    std::array<char,8> magic;
    if(!input.read(magic.data(),8) || (std::string_view(magic.data(),8)!="RM27GAP1" &&
                                      std::string_view(magic.data(),8)!="RM27GAP2"))
      throw std::runtime_error("bad gap journal");
    const bool timed=magic[7]=='2';
    double last=-1.;
    char tag;
    while(input.get(tag)){
      const auto [anchor,t,yaw,count]=values<4>(input);
      if(fix<0.) fix=anchor;
      if((tag!='d' && tag!='f') || (tag=='d' && !fresh.empty()) ||
         anchor<0. || anchor!=fix || t<=anchor || t<=last || count<1. ||
         count>69120. || std::floor(count)!=count || fresh.size()>=4 || history.size()>=1024)
        throw std::runtime_error("invalid gap record");
      Cloud p(static_cast<size_t>(count));
      if(!input.read(reinterpret_cast<char*>(p.data()),12*p.size()) ||
         !std::all_of(p.begin(),p.end(),[](const auto& point){return point.allFinite();}))
        throw std::runtime_error("invalid gap points");
      std::vector<float> times;
      if(timed && tag=='d'){
        times.resize(p.size());
        if(!input.read(reinterpret_cast<char*>(times.data()),times.size()*sizeof(float)) ||
           !std::all_of(times.begin(),times.end(),ExposureEdges::valid))
          throw std::runtime_error("invalid interruption sample times");
      }
      (tag=='d'?history:fresh).push_back({t,yaw,std::move(p),std::move(times)});
      last=t;
    }
    if(!input.eof() || history.empty() || fresh.empty())
      throw std::runtime_error("incomplete gap journal");
    first=fresh.front().t;
  }
  bool merge(Estimator& estimator,double t,Cloud& scan){
    if(fresh.empty() || t<fresh.front().t-1.e-7) return false;
    auto& view=fresh.front();
    if(std::abs(t-view.t)>1.e-7 || (scan!=view.points && sampleScan(view.points,.065,1700)!=scan))
      throw std::runtime_error("recovery scan disagrees with sensor journal");
    while(!history.empty()){
      const auto& h=history.front();
      estimator.replayDelayed(fix,h.t,h.yaw,h.points,h.times);
      history.pop_front();
    }
    scan=std::move(view.points);
    fresh.pop_front();
    return true;
  }
};

void run(const World& map,const Path& journal,bool cuda,bool perception,
         std::optional<Interval> interval,int window=-1,double gap=-1.,double duration=0.,
         const std::string& stream="lidar",bool without_deskew=false,bool without_mask=false,
         const std::vector<double>& restarts={},bool recorded_gap=false,bool field_stops=false){
  const bool cold=interval.has_value();
  const auto [side,begin,stop,width,centre]=interval.value_or(Interval{});
  if(cold && (side< -1 || side>1 || !std::isfinite(begin+stop) || begin<0. || stop<=begin))
    throw std::invalid_argument("invalid side or stationary interval");
  if(!std::isfinite(width+centre) || width<0. || width>=360. || centre<0. || centre>=360.)
    throw std::invalid_argument("invalid stationary sector angles");
  // Match simulation-clock nanoseconds even when begin and stop were
  // reconstructed by summing floating point seconds.
  const auto outside=[&](double t){return cold && (t<begin-.5e-9 || t>=stop-.5e-9);};
  std::ifstream file(journal,std::ios::binary);
  std::array<char,8> magic;
  if(!file.read(magic.data(),8))
    throw std::runtime_error("bad journal header");
  const bool timed=std::string(magic.data(),8)=="RM27TM01";
  if(!timed && std::string(magic.data(),8)!="RM27IN01")
    throw std::runtime_error("bad journal header");
  if(!timed && (without_deskew || without_mask))
    throw std::invalid_argument("ablation requires a timed journal");
  if(timed && cold) throw std::invalid_argument("timed journals require a continuous replay");
  std::optional<GapReplay> views;
  if(recorded_gap){
    if(timed) throw std::invalid_argument("recorded gaps require a compact journal");
    views.emplace(journal.parent_path()/"gap_views.bin");
  }
  const auto drop=[&](const char* sensor,double t){
    return (stream=="all" || stream==sensor) && t>=gap && t<gap+duration;
  };
  Estimator estimator(map,cuda,side,field_stops);
  if(cuda && estimator.backend()!="cuda")
    throw std::runtime_error("CUDA unavailable for replay: "+estimator.fallback());
  Perception scene(map,field_stops);
  double last=-1.;
  int scans=0,logged=0,missed_imu=0,missed_joints=0;
  size_t restart=0;
  char tag;
  while(file.get(tag)){
    if(tag=='i'){
      const auto a=values<7>(file);
      if(outside(a[0])) continue;
      if(drop("imu",a[0])) {++missed_imu;continue;}
      estimator.push(Imu{a[0],V3(a[1],a[2],a[3]),V3(a[4],a[5],a[6])});
    }else if(tag=='j'){
      const auto a=values<5>(file);
      if(outside(a[0])) continue;
      if(drop("joints",a[0])) {++missed_joints;continue;}
      estimator.push(Joints{a[0],a[1],a[2],a[3],a[4]});
    }else if(timed ? tag=='r' : (tag=='s' || tag=='a')){
      const auto a=values<2>(file);
      const double span=timed?values<1>(file)[0]:0.;
      if(timed && !(span>0. && span<=maxExposure))
        throw std::runtime_error("invalid scan duration");
      const double t=a[0]+span;
      if(a[1]<0 || a[1]>69120 || std::floor(a[1])!=a[1] || t<last)
        throw std::runtime_error("bad scan header");
      last=t;
      if(outside(t)){
        // Continue to validate the framing of the full journal, including
        // its terminal record and any indication of a truncated recording.
        file.ignore(12*static_cast<std::streamsize>(a[1]));
        if(file.gcount()!=12*static_cast<std::streamsize>(a[1]))
          throw std::runtime_error("truncated point cloud");
        continue;
      }
      TimedScan exposure{a[0],span,Cloud(static_cast<size_t>(a[1])),{}};
      auto& scan=exposure.points;
      if(!file.read(reinterpret_cast<char*>(scan.data()),12*scan.size()) ||
         !std::all_of(scan.begin(),scan.end(),[](const auto& p){return p.allFinite();}))
        throw std::runtime_error("invalid point cloud");
      if(timed){
        exposure.offsets.resize(scan.size());
        if(scan.empty() || !file.read(reinterpret_cast<char*>(exposure.offsets.data()),4*scan.size()) ||
           !std::all_of(exposure.offsets.begin(),exposure.offsets.end(),
                        [&](float offset){return offset>=0. && offset<=span+1.e-7;}))
          throw std::runtime_error("invalid point timing");
      }
      // A stationary occluder is fixed in the sensor frame across the
      // entire boot. Neither the reference nor an estimated yaw is used.
      if(width>0.){
        const double angle=centre*kPi/180.,half=width*kPi/360.;
        std::erase_if(scan,[&](const auto& p){
          return std::abs(wrap(std::atan2(double(p.y()),double(p.x()))-angle))<=half;
        });
      }
      bool dropped=drop("lidar",t);
      auto start=Clock::now();
      const bool recovered_scan=views && views->merge(estimator,t,scan);
      bool missing=false;
      if(timed && !dropped){
        missing=(!without_mask && !estimator.removeBody(exposure)) ||
                (!without_deskew && !estimator.compensate(exposure));
        dropped=missing;
      }
      const double preprocessing_ms=elapsed(start)*1000.;
      auto estimate=dropped?std::optional<Motion>{}:estimator.correct(t,scan);
      double ms=elapsed(start)*1000.;
      const auto& match=estimator.match;
      // The lidar stamp precedes delivery. Check freshness at the most recent
      // sensor watermark, keeping the pose associated with the exposure time.
      const double now=std::max({t,estimator.jointStamp(),estimator.imuStamp()});
      nlohmann::json result={{"t",t},{"lag",now-t},{"dropped",dropped},{"trusted",estimator.trusted(now)},
        {"reason",estimator.reason},{"ms",ms},{"score",match.quality},{"weak",match.weak_direction},
        {"backend",estimator.backend()},{"full_scan",tag!='s' || recovered_scan},
        {"acquisitions",estimator.acquisitions},{"tilt_retries",estimator.tilt_retries},
        {"axis_updates",estimator.axis_updates},
        {"slow_checks",estimator.slow_checks},{"slow_updates",estimator.slow_updates},
        {"relative_updates",estimator.relative_updates},{"gyro_bias",estimator.gyroBias().norm()},
        {"innovation",estimator.innovation},
        {"inliers",match.inliers},{"count",scan.size()},{"input_count",int(a[1])},
        {"missed_imu",missed_imu},{"missed_joints",missed_joints}};
      if(field_stops) result["stacked_updates"]=estimator.stacked_updates;
      if(timed){
        result["exposure_ms"]=1000.*span;
        result["preprocessing_ms"]=preprocessing_ms;
        result["missing_motion"]=missing;
      }
      if(estimator.acquisitions!=logged) {
        logged=estimator.acquisitions;
        const auto& a=estimator.acquisition;
        result["search"]={{"score",a.best.quality},{"alternate",a.alternative},
          {"symmetric",a.symmetric},{"mirror_travel_m",a.mirror_travel_m},
          {"distinct_faces",a.distinct_faces},
          {"inliers",a.best.inliers},{"weak",a.best.weak_direction},
          {"accepted",a.confident()},{"hypotheses",a.hypotheses},{"reason",a.reason}};
        const auto& p=estimator.pair;
        if(p.pairs)
          result["relative"]={{"support",p.support},{"residual",p.residual},{"planar",p.planar},
             {"angle",p.pose.q.angularDistance(a.best.pose.q)},{"shift",(a.best.pose.p-p.pose.p).norm()}};
      }
      if(estimate){
        auto& m=*estimate;
        result["pose"]={m.base.p.x(),m.base.p.y(),m.base.p.z(),m.base.heading()};
        result["sensor_q"]={m.sensor.q.x(),m.sensor.q.y(),m.sensor.q.z(),m.sensor.q.w()};
        result["velocity"]={m.velocity.x(),m.velocity.y(),m.velocity.z()};
        // 'a' and 'r' records contain all input points. Keep the sampled
        // detector diagnostic separate. The parent scorer owns actor data.
        if(perception){
          const auto before=Clock::now();
          scene.observe(scan,m);
          if(field_stops) result["sparse_checks"]=scene.sparse_checks;
          result["perception_ms"]=elapsed(before)*1000.;
          result["scan"]=t;
          auto& detections=result["detections"]=nlohmann::json::array();
          for(const auto& d:scene.detections())
            detections.push_back({d.p.x(),d.p.y(),d.radius,d.box.low.x(),d.box.low.y(),
                                  d.box.high.x(),d.box.high.y(),d.box.observations});
          auto& tracks=result["tracks"]=nlohmann::json::array();
          for(const auto& o:scene.obstacles(t)){
            if(o.unseen)
              result["unseen_areas"].push_back({o.id,o.p.x(),o.p.y(),o.radius,o.stamp});
            else if(!o.surface())
              tracks.push_back({o.id,o.p.x(),o.p.y(),o.v.x(),o.v.y(),o.radius,o.stamp,o.hits,
                                o.quiet,o.departing,o.box.observations});
          }
        }
      }
      if(views && t>=views->first-1.e-7){
        result["gap_fix"]=views->fix;
        result["reviewed"]=estimator.delayed_checks;
        result["gap_exposure"]=recovered_scan;
        result["continuity_searches"]=estimator.continuity_searches;
        result["timed_links"]=estimator.timedChecks();
        result["late_searches"]=estimator.late_searches;
        result["gap_bound_s"]=estimator.gap_bound_s;
        result["inclined_checks"]=estimator.inclinedChecks();
      }
      if(window>=0) result["window"]=window;
      if(!restarts.empty()){
        // A restart marker refers to the last exposure delivered before
        // a service request. No pose, ledger of outcomes, or ground truth
        // is ingested. Use only the sensor watermark for freshness checks.
        result["anchored_searches"]=estimator.anchored_searches;
        result["anchored_fixes"]=estimator.anchored_fixes;
        result["request_view"]=estimator.needsStationView(now);
        result["restarts"]=restart;
        if(restart<restarts.size() && t>=restarts[restart]-.5e-9){
          if(std::abs(t-restarts[restart])>.5e-9) throw std::invalid_argument("missing restart exposure");
          estimator.restartAtRest(now);
          ++restart;
          result["reset_after"]=true;
        }
      }
      ++scans;
      std::cout<<result.dump()<<'\n';
    }else if(tag=='!') throw std::runtime_error("journal reached recording limit");
    else throw std::runtime_error("unknown record");
  }
  if(!file.eof() || !scans) throw std::runtime_error("no complete scans");
  if(restart!=restarts.size()) throw std::invalid_argument("restart outside journal");
  if(views && !views->fresh.empty()) throw std::runtime_error("missing recovery scan");
  if(cuda && estimator.backend()!="cuda")
    throw std::runtime_error("CUDA failed during replay: "+estimator.fallback());
}

int replay(int argc,char** argv){
  static_assert(std::endian::native==std::endian::little);
  bool cuda=false,perception=false,without_deskew=false,without_mask=false,field_stops=false;
  while(argc>3){
    const std::string option=argv[argc-1];
    if(option=="--cuda") cuda=true;
    else if(option=="--field-stops") field_stops=true;
    else if(option=="--perception") perception=true;
    else if(option=="--without-deskew") without_deskew=true;
    else if(option=="--without-mask") without_mask=true;
    else break;
    --argc;
  }
  const bool batch=argc==4 && std::string(argv[3])=="--windows";
  const bool restart=argc==4 && std::string(argv[3])=="--restarts";
  const bool views=argc==4 && std::string(argv[3])=="--gap-views";
  const bool series=argc==4 && std::string(argv[3])=="--series";
  const bool mask=argc==10 && std::string(argv[7])=="--mask";
  const bool cold=(argc==7 || mask) && std::string(argv[3])=="--stationary";
  if(field_stops && (cold || series || batch))
    throw std::invalid_argument("field stops require continuous, restart or recorded gap replay");
  if((batch || cold || restart || series || views) && (without_deskew || without_mask))
    throw std::invalid_argument("ablation requires continuous replay");
  if(!batch && !cold && !restart && !series && !views && argc!=3 && argc!=5 && argc!=6)
    throw std::invalid_argument("sentry_retrack MAP sensors.bin [gap_start gap_duration [lidar|imu|joints|all] | --stationary side start stop [--mask width_deg centre_deg] | --windows | --restarts | --series | --gap-views] [--cuda] [--perception] [--field-stops]");
  const World map(argv[1]);
  if(views){
    run(map,argv[2],cuda,perception,std::nullopt,-1,-1.,0.,"lidar",false,false,{},true,field_stops);
  }else if(series){
    // The parent rewrites its private scratch file only between requests.
    // Keep the immutable map and device context, never an estimator, sensor
    // history, candidate, or previously computed pose. No extra file paths
    // or scoring feedback may be passed through the control pipe.
    const Correlation context(cuda);
    std::string token;
    for(int index=0;std::getline(std::cin,token);++index){
      if(index>=4096 || token!="run") throw std::invalid_argument("invalid replay request");
      run(map,argv[2],cuda,perception,std::nullopt);
      std::cout<<".\n"<<std::flush;
      if(!std::cout) throw std::runtime_error("replay pipe closed");
    }
  }else if(restart){
    const auto requests=nlohmann::json::parse(std::cin);
    if(!requests.is_array() || requests.empty() || requests.size()>4096)
      throw std::invalid_argument("expected restart timestamps");
    std::vector<double> stamps;
    for(const auto& request:requests){
      if(!request.is_number()) throw std::invalid_argument("expected restart timestamp");
      const double t=request.get<double>();
      if(!std::isfinite(t) || t<0. || (!stamps.empty() && t<=stamps.back()))
        throw std::invalid_argument("invalid restart order");
      stamps.push_back(t);
    }
    run(map,argv[2],cuda,perception,std::nullopt,-1,-1.,0.,"lidar",false,false,stamps,false,field_stops);
  }else if(batch){
    // Retain only the immutable map and driver context. Each call creates
    // its own estimator, sensor queues, global matcher and object tracker.
    const auto requests=nlohmann::json::parse(std::cin);
    if(!requests.is_array() || requests.empty() || requests.size()>4096)
      throw std::invalid_argument("invalid number of stationary intervals");
    const Correlation context(cuda);
    int index=0;
    for(const auto& req:requests){
      if(!req.is_array() || req.size()!=5 || !req[0].is_number_integer() ||
         req[0]<-1 || req[0]>1 ||
         !std::all_of(req.begin(),req.end(),[](const auto& x){return x.is_number();}))
        throw std::invalid_argument("expected [side,start,stop,width,centre]");
      Interval interval{req[0].get<int>(),req[1].get<double>(),req[2].get<double>(),
                        req[3].get<double>(),req[4].get<double>()};
      run(map,argv[2],cuda,perception,interval,index++);
    }
  }else if(cold){
    const int side=std::stoi(argv[4]);
    if(std::to_string(side)!=argv[4]) throw std::invalid_argument("invalid side");
    Interval interval{side,std::stod(argv[5]),std::stod(argv[6]),
                      mask?std::stod(argv[8]):0.,mask?std::stod(argv[9]):0.};
    run(map,argv[2],cuda,perception,interval);
  }else{
    const double gap=argc>=5?std::stod(argv[3]):-1.;
    const double duration=argc>=5?std::stod(argv[4]):0.;
    const std::string stream=argc==6?argv[5]:"lidar";
    if(!std::isfinite(gap+duration) || (argc>=5 && (gap<0 || duration<=0)) ||
       (stream!="lidar" && stream!="imu" && stream!="joints" && stream!="all"))
      throw std::invalid_argument("invalid fault interval or input stream");
    run(map,argv[2],cuda,perception,std::nullopt,-1,gap,duration,stream,without_deskew,without_mask,
        {},false,field_stops);
  }
  return 0;
}
}
int main(int argc,char** argv){
  // Small occupancy grids do not justify a second pool of worker
  // threads. Keep parallel search and scan registration independent.
  cv::setNumThreads(1);
  try{return replay(argc,argv);}
  catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
