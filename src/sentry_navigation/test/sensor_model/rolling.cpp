#include "rolling.hpp"
#include "sentry/body_echo.hpp"
#include "sentry/localizer.hpp"
#include "sentry/scan_pair.hpp"

namespace sentry::fixture {
Conditions Conditions::profile(const std::string& name){
  // Rates and packet periods are anchored in historical diagnostics. Noise,
  // obstruction, calibration error and losses are *test hypotheses*.
  if(name=="rolling")
    return {12288,.20,0,0,0,0,0,0,0,0,0,0,0,false};
  if(name=="field")
    return {12288,.25,.20,.012,.00065,.0005,.004,.055,.005,.00015,.003,.005,0,true};
  if(name=="centered"){
    auto c=profile("field");
    c.centered=true;
    return c;
  }
  if(name=="driver"){
    // Historical PC2 and IMU conventions. The encoder is a test assumption,
    // since no synchronous joint captures exist in the archived diagnostics.
    auto c=profile("centered");
    c.returns=18432;
    c.encoder_period=.010;
    c.encoder_delay=.008;
    return c;
  }
  if(name=="sparse"){
    // A reduced lidar, 100 Hz encoder test. Applying a 60 cm range mask
    // to ALL consumers is deliberately harsher than a LIO-only filter.
    auto c=profile("centered");
    c.returns=4096;
    c.blind_m=.60;
    c.encoder_delay=.010;
    c.encoder_period=.010;
    return c;
  }
  if(name=="stress")
    return {7680,.32,.56,.024,.00125,.002,.012,.15,.025,.0006,.032,.012,53,true};
  throw std::invalid_argument("unknown rolling scanner profile");
}

std::optional<Imu> InertialSensor::measure(const Imu& input){
  if(!conditions_.calibrated) return input;
  const double dt=previous_ ? input.t-previous_->t : 0.;
  const auto prev=previous_;
  previous_=input;
  if(dt<=.0001 || dt>.03 || std::generate_canonical<double,32>(random_)<conditions_.imu_loss) return {};
  // Perturb the nominal calibration in the runner. The adapter only knows
  // the nominal values. Inject residual biases in the raw IMU basis.
  const V3 lever(.012,.0418,-.0261);
  const Q inverse=(rz(.0254)*Eigen::AngleAxisd(-.0213,V3::UnitY())*
                   Eigen::AngleAxisd(.0124,V3::UnitX())).conjugate();
  const V3 alpha=(input.omega-prev->omega)/dt;
  const V3 force=input.acc+alpha.cross(lever)+input.omega.cross(input.omega.cross(lever));
  Imu out{input.t+.0023+conditions_.clock_jitter*std::clamp(noise_(random_),-2.,2.),
          inverse*input.omega+V3(.0015,-.001,.003),inverse*force+V3(.030,-.020,.025)};
  for(int i=0;i<3;++i){
    out.omega[i]+=conditions_.gyro_std*noise_(random_);
    out.acc[i]+=conditions_.acc_std*noise_(random_);
  }
  out.acc/=9.81;
  return out;
}

namespace {
struct Sample {
  double t;
  Pose sensor;
};
// Integrate relative motion starting at rest. A single fitted velocity
// below enforces the position of the second scan without warping rotation.
std::vector<Sample> curve(double start,double end,const V3& up,
                          std::span<const Imu> imu,V3& dv){
  if(imu.empty() || imu.front().t>start+1.e-7 || imu.back().t<end-1.e-7) return {};
  std::vector<Sample> path{{0.,{}}};
  dv.setZero();
  for(size_t i=1;i<imu.size();++i){
    const auto& a=imu[i-1];
    const auto& b=imu[i];
    const double span=b.t-a.t;
    const double lo=std::max(start,a.t),hi=std::min(end,b.t);
    const double dt=hi-lo;
    if(dt<1.e-9) continue;
    if(!(span>0. && span<=.017)) return {};
    const double f=(.5*(lo+hi)-a.t)/span;
    const V3 omega=(1.-f)*a.omega+f*b.omega;
    const V3 acc=(1.-f)*a.acc+f*b.acc;
    Pose sensor=path.back().sensor;
    const Q half=expQ(omega*(.5*dt));
    const V3 world_acc=(sensor.q*half)*acc-9.81*up;
    sensor.q=(sensor.q*half*half).normalized();
    sensor.p+=dt*(dv+(.5*dt)*world_acc);
    dv+=dt*world_acc;
    path.push_back({hi-start,sensor});
  }
  if(path.size()<2 || std::abs(path.back().t-(end-start))>1.e-6) return {};
  return path;
}
}

std::optional<Exposure> RollingScanner::add(TimedScan frame,std::span<const Imu> imu,Head head,Head end,
                                           EndReader read_end){
  if(read_end && !conditions_.centered) throw std::invalid_argument("pipelining needs centered exposure");
  TimedScan first=std::move(last_);
  last_=std::move(frame);
  Cloud source=std::move(reference_);
  const Head previous=head_;
  head_=head;
  const BodyEcho first_body(previous.yaw,previous.roll),last_body(head.yaw,head.roll);
  reference_=sampleScan(last_.points,.065,2350);
  std::erase_if(reference_,[&](const auto& p){return last_body.identify(p,.003)!=Echo::outside;});
  const double T=last_.start-first.start;
  if(first.points.empty() || T<.075 || T>.1199){
    velocity_.setZero();
    return {};
  }
  V3 dv;
  auto path=curve(first.start,last_.start,up_,imu,dv);
  if(path.empty()){
    velocity_.setZero();
    return {};
  }
  const Pose finish=path.back().sensor;
  Pose seed=finish;
  seed.p+=velocity_*T;
  const PairMatch fit=registerPair(source,{},reference_,seed);
  Exposure output;
  output.fit_residual=fit.residual;
  output.paired=fit.valid() && fit.pose.q.angularDistance(seed.q)<.04 &&
      (fit.pose.p-seed.p).norm()<.18 && fit.pose.p.norm()<.55;
  V3 v0=velocity_;
  if(output.paired){
    v0+=(fit.pose.p-seed.p)*(.83/T);
    rejected_=0;
  }else if(++rejected_>3){
    velocity_.setZero();
    rejected_=0;
    return {};
  }
  for(auto& knot:path) knot.sensor.p+=knot.t*v0;
  velocity_=finish.q.conjugate()*(v0+dv);
  up_=finish.q.conjugate()*up_;
  const Pose last=path.back().sensor;
  output.distance=last.p.norm();
  output.rotation=last.q.angularDistance(Q::Identity());
  auto& scan=output.scan;
  auto& c=conditions_;
  // The alternative timing model centres a 100 ms sweep on one measured
  // snapshot. Wait for *measured* IMU and encoders through the second half.
  // It samples moving objects at the midpoint instead of two endpoints.
  const double offset=c.centered?T-(.100-c.after_snapshot):0.;
  scan.start=first.start+offset;
  scan.duration=c.centered?.100:T;
  const size_t middle_index=path.size();
  auto append_tail=[&](std::span<const Imu> samples,double duration){
    V3 delta;
    auto tail=curve(last_.start,last_.start+duration,up_,samples,delta);
    if(tail.empty()) return false;
    path.resize(middle_index);
    for(size_t i=1;i<tail.size();++i){
      tail[i].sensor.p+=tail[i].t*velocity_;
      path.push_back({T+tail[i].t,last*tail[i].sensor});
    }
    return true;
  };
  // Only the log-driven profile pipelines resampling with acquisition.
  const double available=read_end?c.after_snapshot-pipeline_lead:c.after_snapshot;
  if(c.centered && !append_tail(imu,available)) return {};
  // Sample without replacement from the nearer exposure. Rolling a lone
  // endpoint over a whole scan doubles moving-occluder errors at the front.
  std::shuffle(first.points.begin(),first.points.end(),random_);
  std::shuffle(last_.points.begin(),last_.points.end(),random_);
  size_t visible=last_.points.size();
  if(c.select_visible){
    // A ray already inside the simulated blind zone should not consume
    // the transmitter's useful packet budget. Never sample twice or
    // invent a ray from behind an occluding link.
    const auto good=std::partition(last_.points.begin(),last_.points.end(),[&](const auto& p){
      return p.squaredNorm()>=c.blind_m*c.blind_m;
    });
    visible=good-last_.points.begin();
  }
  output.visible=visible;
  const size_t n=c.centered?std::min<size_t>(visible,c.returns)/2:
      std::min<size_t>({first.points.size(),last_.points.size(),c.returns/2});
  if(n<80) return {};
  scan.points.reserve(n*2);
  scan.offsets.reserve(n*2);
  // Self returns follow the corresponding link. Freezing them in the
  // world would invent a second robot behind the moving chassis.
  std::vector<BodyEcho> bodies;
  const auto add_bodies=[&](int last_bin,const Head& start_head,const Head& end_head,
                            double t0,double duration){
    for(int i=int(bodies.size());i<=last_bin;++i){
      const double t=offset+.01*i*scan.duration;
      const auto& a=t>T?start_head:previous;
      const auto& b=t>T?end_head:head;
      const double f=t>T?(t-T-t0)/duration:t/T;
      bodies.emplace_back(a.yaw+f*wrap(b.yaw-a.yaw),std::lerp(a.roll,b.roll,f));
    }
  };
  add_bodies(read_end?int(std::lround(100.-1000.*pipeline_lead)):100,head,end,0.,available);
  size_t k=1;
  std::uniform_real_distribution<double> unit(0.,1.);
  for(size_t i=0;i<2*n;++i){
    const double fraction=(i+unit(random_))/(2*n);
    const double t=offset+scan.duration*fraction;
    if(read_end && t>=T+available){
      auto finish=read_end();
      if(!finish || finish->imu.empty()) return {};
      // The frozen centered-difference IMU cannot publish a sample until
      // the next 5 ms tick. A bounded zero-order hold may cover the final
      // fraction of the OPTICAL simulation only. Never send it to the
      // estimator, fill an outage, or change the measurement timestamp.
      auto held=finish->imu.back();
      const double gap=last_.start+c.after_snapshot-held.t;
      if(gap>1.e-7){
        if(gap>c.optical_hold+1.e-7) return {};
        output.held=gap;
        held.t=last_.start+c.after_snapshot;
        finish->imu.push_back(held);
      }
      if(!append_tail(finish->imu,c.after_snapshot)) return {};
      add_bodies(100,end,finish->head,available,pipeline_lead);
      read_end={};
    }
    while(k+1<path.size() && path[k].t<t) ++k;
    const auto& a=path[k-1];
    const auto& b=path[k];
    const double f=std::clamp((t-a.t)/(b.t-a.t),0.,1.);
    const bool use_first=!c.centered && i<n;
    const auto& source_point=use_first?first.points[i]:last_.points[c.centered?i:i-n];
    const BodyEcho& body=use_first?first_body:last_body;
    const Echo echo=body.identify(source_point,.003);
    V3 point=source_point.cast<double>();
    if(echo==Echo::outside){
      const V3 origin=(1.-f)*a.sensor.p+f*b.sensor.p;
      if(!use_first) point=last*point;
      point=a.sensor.q.slerp(f,b.sensor.q).conjugate()*(point-origin);
    }else{
      point=body.carry(point,echo,bodies[size_t(fraction*100.+.5)]);
      ++output.attached;
    }
    const double range=point.norm();
    if(range<c.blind_m || range>31.9 || point.z() < -.126*range || point.z()>.822*range ||
       (c.sector_rad>0. && std::abs(wrap(std::atan2(point.y(),point.x())+1.57))<.5*c.sector_rad))
      continue;
    if(c.range_std>0.){
      point*=1.+c.range_std*noise_(random_)/range;
      V3 jitter;
      for(int j=0;j<3;++j) jitter[j]=c.angular_std*noise_(random_);
      point+=jitter.cross(point);
      if(unit(random_)<c.spurious) point*=.25+.65*unit(random_);
    }
    scan.points.push_back(point.cast<float>());
    scan.offsets.push_back(float(scan.duration*fraction));
  }
  if(scan.points.size()<100) return {};
  return output;
}
} // namespace sentry::fixture
