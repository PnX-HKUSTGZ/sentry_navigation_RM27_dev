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

void run(const World& map,const Path& journal,bool cuda,bool perception,
         std::optional<Interval> interval,int window=-1,double gap=-1.,double duration=0.,
         const std::string& stream="lidar"){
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
  if(!file.read(magic.data(),8) || std::string(magic.data(),8)!="RM27IN01")
    throw std::runtime_error("bad journal header");
  const auto drop=[&](const char* sensor,double t){
    return (stream=="all" || stream==sensor) && t>=gap && t<gap+duration;
  };
  Estimator estimator(map,cuda,side);
  if(cuda && estimator.backend()!="cuda")
    throw std::runtime_error("CUDA unavailable for replay: "+estimator.fallback());
  Perception scene(map);
  double last=-1.;
  int scans=0,logged=0,missed_imu=0,missed_joints=0;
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
    }else if(tag=='s' || tag=='a'){
      const auto a=values<2>(file);
      const double t=a[0];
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
      Cloud scan(static_cast<size_t>(a[1]));
      if(!file.read(reinterpret_cast<char*>(scan.data()),12*scan.size()) ||
         !std::all_of(scan.begin(),scan.end(),[](const auto& p){return p.allFinite();}))
        throw std::runtime_error("invalid point cloud");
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
      auto estimate=dropped?std::optional<Motion>{}:estimator.correct(t,scan);
      double ms=elapsed(start)*1000.;
      const auto& match=estimator.match;
      // The lidar stamp precedes delivery. Check freshness at the most recent
      // sensor watermark, keeping the pose associated with the exposure time.
      const double now=std::max({t,estimator.jointStamp(),estimator.imuStamp()});
      nlohmann::json result={{"t",t},{"lag",now-t},{"dropped",dropped},{"trusted",estimator.trusted(now)},
        {"reason",estimator.reason},{"ms",ms},{"score",match.quality},{"weak",match.weak_direction},
        {"backend",estimator.backend()},{"full_scan",tag=='a'},
        {"acquisitions",estimator.acquisitions},{"tilt_retries",estimator.tilt_retries},
        {"axis_updates",estimator.axis_updates},
        {"innovation",estimator.innovation},
        {"inliers",match.inliers},{"count",scan.size()},{"input_count",int(a[1])},
        {"missed_imu",missed_imu},{"missed_joints",missed_joints}};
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
        // Only 'a' records contain all input points. Keep the sampled
        // detector diagnostic separate. The parent scorer owns actor data.
        if(perception){
          const auto before=Clock::now();
          scene.observe(scan,m);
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
      if(window>=0) result["window"]=window;
      ++scans;
      std::cout<<result.dump()<<'\n';
    }else if(tag=='!') throw std::runtime_error("journal reached recording limit");
    else throw std::runtime_error("unknown record");
  }
  if(!file.eof() || !scans) throw std::runtime_error("no complete scans");
}

int replay(int argc,char** argv){
  static_assert(std::endian::native==std::endian::little);
  bool cuda=false,perception=false;
  while(argc>3){
    const std::string option=argv[argc-1];
    if(option=="--cuda") cuda=true;
    else if(option=="--perception") perception=true;
    else break;
    --argc;
  }
  const bool batch=argc==4 && std::string(argv[3])=="--windows";
  const bool mask=argc==10 && std::string(argv[7])=="--mask";
  const bool cold=(argc==7 || mask) && std::string(argv[3])=="--stationary";
  if(!batch && !cold && argc!=3 && argc!=5 && argc!=6)
    throw std::invalid_argument("sentry_retrack MAP sensors.bin [gap_start gap_duration [lidar|imu|joints|all] | --stationary side start stop [--mask width_deg centre_deg] | --windows] [--cuda] [--perception]");
  const World map(argv[1]);
  if(batch){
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
    run(map,argv[2],cuda,perception,std::nullopt,-1,gap,duration,stream);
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
