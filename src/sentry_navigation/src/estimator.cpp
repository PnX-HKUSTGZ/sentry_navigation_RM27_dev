#include "sentry/estimator.hpp"
#include "sentry/body_echo.hpp"

namespace sentry {
void Estimator::push(const Imu& input,std::optional<double> bracket_receipt){
  Imu m=input;
  m.omega-=gyro_bias_;
  if(!std::isfinite(m.t) || m.t<=imuStamp() || !m.acc.allFinite() || !m.omega.allFinite()) return;
  Q q=Q::Identity();
  const double dt=m.t-imuStamp();
  bool bracketed=false;
  if(dt>maxImuGap && bracket_receipt && !imu_.empty() && state_ && joint() &&
     m.t-last_sparse_>.5 && m.t-lastScan()<.16 && trusted(*bracket_receipt) &&
     ImuBracket::usable(imu_.back(),m,*bracket_receipt,state_->velocity.norm(),joint()->dyaw)){
    bracketed=true;
    ++bounded_intervals;
    bounded_max_s=std::max(bounded_max_s,dt);
  }
  if(dt>.012) last_sparse_=m.t;
  if(imu_.empty() || (dt>maxImuGap && !bracketed)) {
    gyro_break_=m.t;
    streak_=0;
    clearStops();calibration_view_.reset();
  }
  else q=(imu_.back().accumulated*expQ(.5*dt*(m.omega+imu_.back().omega))).normalized();
  imu_.push_back({m,q,bracketed});
  while(imu_.size()>2120 || imu_.front().t<m.t-10.2) imu_.pop_front();
}
std::optional<Q> Estimator::accumulated(double t) const {
  if(imu_.empty() || t<imu_.front().t || t>imuStamp() || t<gyro_break_) return {};
  auto b=std::lower_bound(imu_.begin(),imu_.end(),t,[](const auto& s,double ts){return s.t<ts;});
  if(b==imu_.begin() || t==b->t) return b->accumulated;
  const auto a=std::prev(b);
  return a->accumulated.slerp((t-a->t)/(b->t-a->t),b->accumulated);
}
void Estimator::push(const Joints& m){
  if(!std::isfinite(m.t+m.yaw+m.roll+m.dyaw+m.droll) || m.t<=jointStamp()) return;
  // A newly resumed encoder is an absolute angle, but cannot validate
  // exposures made while the angle was unknown.
  if(m.t-jointStamp()>=.06) {
    streak_=0;
    clearStops();calibration_view_.reset();
  }
  joints_.push_back(m);
  while(joints_.size()>3000 || joints_.front().t<m.t-2.8) joints_.pop_front();
}
void Estimator::reset(bool forget){
  manual_anchor_=station_scan_=-1.;
  station_rivals_=0;
  anchored_candidate_.reset();
  clearStops();
  calibration_view_.reset();
  lidar_hint_.reset();
  distant_candidate_.reset();
  boot_candidate_.reset();
  rest_scan_.reset();
  first_obscured_=last_obscured_=last_start_scan_=-1.;
  if(forget) {
    pending_fix_=-1.;
    last_sparse_=-1.;
    delayed_={};
    coast_={};
    continuity_={};
    gyro_bias_.setZero();
    previous_.reset();
    reference_scan_.clear();
    previous_t_=gyro_break_=-1;
    imu_.clear(); joints_.clear();
  }
  next_search_=-1;
  state_.reset();
  streak_=misses_=0;
  reason="RELOCALIZING";
}
bool Estimator::trusted(double now) const {
  return state_ && gyro_break_<=state_->t && streak_>=3 && !misses_ &&
         now-state_->t<.36 && now-state_->t>=-.03 &&
         now-imuStamp()<.06 && now-imuStamp()>=-.03 &&
         now-jointStamp()<.06 && now-jointStamp()>=-.03;
}
std::optional<Joints> Estimator::sample(double t) const{
  if(joints_.empty() || t<joints_.front().t || t>joints_.back().t+.012) return {};
  auto upper=std::lower_bound(joints_.begin(),joints_.end(),t,
     [](const auto& j,double t){return j.t<t;});
  if(upper==joints_.end()) return joints_.back();
  if(upper==joints_.begin()) return *upper;
  const Joints& b=*upper;
  const Joints& a=*std::prev(upper);
  if(b.t-a.t>.030) return {};
  const double f=(t-a.t)/(b.t-a.t);
  return Joints{t,a.yaw+wrap(b.yaw-a.yaw)*f,a.roll+(b.roll-a.roll)*f,
                a.dyaw+(b.dyaw-a.dyaw)*f,a.droll+(b.droll-a.droll)*f};
}

std::optional<Q> Estimator::gravity(double t,double joint) const {
  V3 average=V3::Zero(),integral=V3::Zero();
  double first=-1.,last=-1.,peak=0.,sum2=0.;
  double begin=t-.32;
  if(!previous_){
    // A head returning to centre can stop part way through the window.
    // Average only after it settled. The same 45 independent IMU samples
    // and vibration tests are still required on this shorter tail.
    for(auto it=joints_.rbegin();it!=joints_.rend() && it->t>begin;++it){
      if(it->t>t) continue;
      if(std::abs(it->dyaw)>.12 || std::abs(wrap(it->yaw-joint))>.012){
        begin=it->t;
        break;
      }
    }
  }
  const Sample *impulse=nullptr,*rebound=nullptr;
  bool vibrating=false,continuous=true;
  int n=0;
  for(const auto& a:imu_) if(a.t>begin && a.t<=t) {
    const double rate=a.omega.norm(),error=std::abs(a.acc.norm()-9.81);
    if(rate>.40 || error>3.2) return {};
    if(error>2.0){
      if(rebound || (impulse && a.t-impulse->t>.006)) return {};
      if(!impulse) impulse=&a;
      else rebound=&a;
    }
    vibrating=vibrating || rate>.12 || error>1.4;
    if(!n) first=a.t;
    else {
      const double dt=a.t-last;
      continuous=continuous && dt<.015;
      integral+=a.omega*dt;
      peak=std::max(peak,integral.norm());
    }
    last=a.t;
    average+=a.acc;sum2+=a.acc.squaredNorm();++n;
  }
  if(n<45 || std::abs(average.norm()/n-9.81)>.25) return {};
  if(vibrating){
    // Alternating wheel vibration can exceed the single-sample angular
    // threshold while the integrated displacement stays small. Only use
    // this test at boot, with a continuous window and low force variance.
    const double variance=(sum2-average.squaredNorm()/n)/n;
    if(previous_ || !continuous || peak>.032 || variance>.55*.55 ||
       integral.norm()>.095*(last-first)) return {};
    if(impulse){
      // A wheel can unload and recontact the floor over two consecutive
      // IMU ticks. Only accept a cancelling pair within one tick of each
      // other. Retain both in the mean and variance. A sustained bump,
      // an unpaired acceleration or a gap still prevents acquisition.
      const V3 mean=average/n;
      const V3 first_impulse=impulse->acc-mean;
      const bool cancelled=std::any_of(imu_.begin(),imu_.end(),[&](const Sample& other){
        if(rebound && rebound!=&other) return false;
        if(other.t<=begin || other.t>t || std::abs(other.t-impulse->t)>.006) return false;
        const V3 second=other.acc-mean;
        return second.dot(first_impulse)<0. && (second+first_impulse).norm()<1.;
      });
      if(!cancelled) return {};
    }
  }
  // Only gravity is observed while stationary. Resolve yaw by map matching.
  V3 up=(mount(joint).q*average).normalized();
  if(up.z()<.75) return {};
  return Q(1.+up.z(),up.y(),-up.x(),0).normalized();
}

// Keep just one upright exposure while waiting for gravity at boot. Relative
// alignment can veto a search, never seed a map pose or confer trust.
std::optional<Q> Estimator::restGravity(double t,const Joints& joint,const Cloud& scan,
                                         const std::optional<Q>& level){
  auto upright=[](const Joints& j){
    return std::abs(j.roll-kPi/2)<.003 && std::abs(j.droll)<.15 && std::abs(j.dyaw)<.12;
  };
  if(!upright(joint) || scan.size()<400 || scan.size()>64000){
    rest_scan_.reset();
    return {};
  }
  auto old=std::move(rest_scan_);
  rest_scan_=BootScan{t,joint.yaw,scan};
  if((level && next_search_>=0.) || !old || t-old->t<.08 || t-old->t>.14 ||
     std::abs(wrap(joint.yaw-old->yaw))>.012) return {};
  const auto before=accumulated(old->t),now=accumulated(t);
  if(!before || !now) return {};
  const Pose first=mount(old->yaw),second=mount(joint.yaw);
  const Q rotation=first.q*before->conjugate()*(*now)*second.q.conjugate();
  const auto still=[&](bool precapture){
    auto a=sampleScan(old->points,.065,1700),b=sampleScan(scan,.065,1700);
    const auto fit=registerPair(a,first,b,Pose{V3::Zero(),rotation}*second);
    const Pose delta=fit.pose*second.inverse();
    if(precapture) return fit.pairs>=600 && fit.support>.65 && fit.planar>.015 &&
        fit.residual<.009 && delta.p.norm()<.004 && delta.q.angularDistance(rotation)<.003;
    return fit.pairs>=400 && fit.support>.43 && fit.planar>.023 && fit.residual<.013 &&
        delta.p.norm()<.007 && delta.q.angularDistance(rotation)<.005;
  };
  // The first reliable gravity window may include an earlier exposure.
  // Propagate its vertical back with the gyro and do a separate unseeded
  // search in that scan. Neither search uses a pose from the other.
  if(level){
    if(t-gyro_break_<.30 || old->t-gyro_break_<.19 ||
       rotation.angularDistance(Q::Identity())>.021 || boot_candidate_) return {};
    double last=old->t;
    for(const auto& s:imu_) if(s.t>=old->t && s.t<=t){
      auto j=sample(s.t);
      if(!j || !upright(*j) || s.t-last>.007 || s.omega.norm()>.30 ||
         std::abs(s.acc.norm()-9.81)>1.4 || s.accumulated.angularDistance(*now)>.026) return {};
      last=s.t;
    }
    if(t-last>.007 || !still(true)) return {};
    const V3 up=rotation*(level->conjugate()*V3::UnitZ());
    if(up.z()<.75) return {};
    const Q tilt=Q(1.+up.z(),up.y(),-up.x(),0).normalized();
    ++acquisitions;
    const auto result=matcher_.acquire(old->points,old->yaw,tilt,cuda_,side_);
    if(result.confident()) boot_candidate_=BootFix{old->t,result.best.pose*first.inverse()};
    return {};
  }
  // At rest on a ramp successive wheel recontacts can invalidate the
  // single-impact test. Require alternating forces, a quiet integral
  // across the whole window and a second independent stationary scan.
  auto start=std::upper_bound(imu_.begin(),imu_.end(),t-.32,[](double x,const Sample& s){return x<s.t;});
  V3 mean=V3::Zero();
  double last=0.;
  int n=0;
  for(auto i=start;i!=imu_.end() && i->t<=t;++i){
    const auto encoder=sample(i->t);
    if(!encoder || !upright(*encoder) || std::abs(wrap(encoder->yaw-joint.yaw))>.012 ||
       (n && (i->t-last<.0045 || i->t-last>.0055)) || i->omega.norm()>.40 ||
       i->accumulated.angularDistance(*now)>.032) return {};
    mean+=i->accumulated*i->acc;
    last=i->t;
    ++n;
  }
  if(n<45 || t-last>.006) return {};
  mean/=n;
  if(std::abs(mean.norm()-9.81)>.15) return {};
  V3 integral=V3::Zero();
  double spread=0.,positive=0.,negative=0.;
  const V3 vertical=mean.normalized();
  for(auto i=start;i!=imu_.end() && i->t<=t;++i){
    const V3 residual=i->accumulated*i->acc-mean;
    integral+=.005*residual;
    if(residual.norm()>8. || integral.norm()>.073) return {};
    spread+=residual.squaredNorm();
    positive=std::max(positive,residual.dot(vertical));
    negative=std::min(negative,residual.dot(vertical));
  }
  if(positive<1.6 || negative> -1.6 || spread>n*1.7*1.7) return {};
  if(!still(false)) return {};
  const V3 up=second.q*(now->conjugate()*vertical);
  if(up.z()<.75) return {};
  return Q(1.+up.z(),up.y(),-up.x(),0).normalized();
}

std::optional<Q> Estimator::sweepGravity(double t,const Joints& joint) const {
  // The scanner and IMU share a yaw link. A sweep or a return to centre
  // can continue after the chassis stops. Use synchronized encoder
  // samples to express acceleration in the base frame. This model is
  // only for boot. It must never fill in a sensor outage.
  if(previous_ || std::abs(joint.dyaw)>2.65) return {};
  struct Reading {double t; V3 force,velocity;};
  std::vector<Reading> samples;
  samples.reserve(64);
  V3 integral=V3::Zero();
  double angle=0.,travel=0.,first_rate=0.,last_rate=0.,power=0.;
  for(const auto& a:imu_) if(a.t>t-.32 && a.t<=t){
    const auto j=sample(a.t);
    if(!j || std::abs(j->dyaw)>2.65) return {};
    const auto rel=mount(j->yaw);
    const V3 spin=j->dyaw*V3::UnitZ();
    const V3 rate=rel.q*a.omega-spin;
    if(rate.norm()>.30) return {};
    if(samples.empty()) {angle=j->yaw;first_rate=j->dyaw;}
    else {
      const double dt=a.t-samples.back().t;
      if(dt>.012) return {};
      integral+=rate*dt;
      travel+=.5*(last_rate+j->dyaw)*dt;
      if(integral.norm()>.025 || std::abs(wrap(j->yaw-angle)-travel)>.012) return {};
    }
    last_rate=j->dyaw;
    power+=rate.squaredNorm();
    samples.push_back({a.t,rel.q*a.acc,spin.cross(rel.p)});
  }
  const int n=int(samples.size());
  if(n<45 || std::abs(travel)<.060) return {};
  const double duration=samples.back().t-samples.front().t;
  if(duration<.215 || integral.norm()>.070*duration) return {};
  // A small steady residual rotation can be an actual chassis turn.
  // Only allow the higher limit for predominantly alternating vibration.
  if(integral.norm()>.042*duration &&
     power/n<4.*integral.squaredNorm()/(duration*duration)) return {};
  V3 average=V3::Zero();
  double sum2=0.;
  for(int i=0;i<n;++i){
    // Differentiate the tangential velocity over a short interval.
    // This removes both centripetal and angular-acceleration terms and
    // avoids differentiating adjacent, noisy encoder rates at 1 kHz.
    const auto& a=samples[std::max(0,i-4)];
    const auto& b=samples[std::min(n-1,i+4)];
    const V3 acceleration=(b.velocity-a.velocity)/(b.t-a.t);
    if(acceleration.norm()>1.6) return {};
    const V3 force=samples[i].force-acceleration;
    if(std::abs(force.norm()-9.81)>2.) return {};
    samples[i].force=force;
    average+=force;
    sum2+=force.squaredNorm();
  }
  if(std::abs(average.norm()/n-9.81)>.20) return {};
  const double variance=(sum2-average.squaredNorm()/n)/n;
  if(variance>.62*.62){
    // An upright head can excite alternating wheel contact vibration.
    // The head can also be returning to its neutral angle when the
    // estimator starts. Require measured deceleration towards home,
    // small chassis rates and a level mean after lever-arm correction.
    // A constant sweep still requires previous stationary observations.
    const V3 mean=average/n;
    const bool authorized=first_obscured_>=0. && last_obscured_-first_obscured_>=.35 &&
        t-first_obscured_<16. && std::abs(joint.dyaw)>=.70;
    const bool homing=std::abs(wrap(joint.yaw))<.20 &&
        std::abs(wrap(angle))-std::abs(wrap(joint.yaw))>.22 &&
        first_rate*last_rate>0. && std::abs(first_rate)-std::abs(last_rate)>.28 &&
        variance<.78*.78 && power/n<.070*.070 && integral.norm()<.040*duration &&
        mean.head<2>().norm()<.055 && std::abs(mean.z()-9.81)<.050;
    if(!side_ || (!authorized && !homing) || std::abs(joint.roll-kPi/2)>.022 ||
       variance>.85*.85 || mean.head<2>().norm()>.085 || std::abs(mean.z()-9.81)>.075) return {};
    V3 impulse=V3::Zero();
    for(int i=0;i<n;++i){
      const auto deviation=samples[i].force-mean;
      if(deviation.squaredNorm()>1.85*1.85) return {};
      if(!i) continue;
      const double dt=samples[i].t-samples[i-1].t;
      if(dt>.007) return {};
      impulse+=deviation*dt;
      if(impulse.squaredNorm()>.017*.017) return {};
    }
  }
  const V3 up=average.normalized();
  if(up.z()<.75) return {};
  return Q(1.+up.z(),up.y(),-up.x(),0).normalized();
}

std::optional<InertialState> Estimator::integrate(double t,double horizon) const {
  if(!state_ || imu_.empty() || t<state_->t || t>imuStamp()+1.e-6 || t-state_->t>horizon) return {};
  InertialState s=*state_;
  if(t==s.t) return s;
  auto it=std::upper_bound(imu_.begin(),imu_.end(),s.t,
      [](double ts,const Imu& m){return ts<m.t;});
  if(it==imu_.begin()) return {};
  for(;it!=imu_.end() && s.t<t;++it){
    const Imu& a=*std::prev(it);
    const Imu& b=*it;
    if(b.t-a.t>maxImuGap && !it->bracketed) return {};
    const double end=std::min(t,b.t), dt=end-s.t;
    const double f0=(s.t-a.t)/(b.t-a.t), f1=(end-a.t)/(b.t-a.t);
    const V3 rate=a.omega+.5*(f0+f1)*(b.omega-a.omega);
    const Q r=(s.sensor.q*expQ(rate*dt)).normalized();
    const V3 aa=s.sensor.q*(a.acc+f0*(b.acc-a.acc));
    const V3 ab=r*(a.acc+f1*(b.acc-a.acc));
    const V3 dv=dt*(.5*(aa+ab)-9.81*V3::UnitZ());
    s.sensor.p+=dt*(s.velocity+.5*dv);
    s.velocity+=dv;
    s.sensor.q=r;
    s.t=end;
  }
  return s;
}

bool Estimator::removeBody(TimedScan& scan) const {
  if(!(scan.duration>=0. && scan.duration<=maxExposure) || !std::isfinite(scan.start) ||
     (scan.rolling() && jointStamp()<scan.end())) return false;
  if(scan.rolling() && scan.offsets.size()!=scan.points.size()) return false;
  // One millisecond buckets bound yaw interpolation cost independently
  // of point count. Both encoder joints use measured positions.
  const int n=std::max(1,int(std::ceil(scan.duration*1000.)));
  std::vector<BodyEcho> geometry;
  geometry.reserve(n+1);
  for(int k=0;k<=n;++k){
    auto j=sample(scan.start+scan.duration*(double(k)/n));
    if(!j) return false;
    geometry.emplace_back(j->yaw,j->roll);
  }
  size_t keep=0;
  for(size_t i=0;i<scan.points.size();++i){
    if(scan.rolling() && !(scan.offsets[i]>=0.f && scan.offsets[i]<=scan.duration+1.e-7)) return false;
    const int k=scan.rolling() ? std::clamp(int(scan.offsets[i]*n/scan.duration+.5),0,n) : 0;
    if(geometry[k].identify(scan.points[i],.020)!=Echo::outside) continue;
    scan.points[keep]=scan.points[i];
    if(scan.rolling()) scan.offsets[keep]=scan.offsets[i];
    ++keep;
  }
  scan.points.resize(keep);
  if(scan.rolling()) scan.offsets.resize(keep);
  return keep>0;
}

bool Estimator::compensate(TimedScan& scan) const {
  if(!scan.rolling()) return deskew(scan,{},std::nullopt);
  // Include the IMU samples bracketing both boundaries. Never extrapolate
  // beyond the IMU watermark, even when the angular velocity looks small.
  const auto first=std::upper_bound(imu_.begin(),imu_.end(),scan.start,
      [](double t,const Imu& m){return t<m.t;});
  if(first==imu_.begin() || imuStamp()<scan.end()) return false;
  std::vector<Imu> window;
  window.reserve(32);
  for(auto it=std::prev(first);it!=imu_.end();++it){
    // Only the backward integration needs a midpoint. Keep the sample
    // history, lever-arm warmup, gravity checks and watchdog on real stamps.
    if(!window.empty() && it->bracketed) window.push_back(ImuBracket::midpoint(window.back(),*it));
    window.push_back(*it);
    if(it->t>=scan.end()) break;
  }
  return deskew(scan,window,integrate(scan.end()));
}

std::optional<Motion> Estimator::predict(double t) const {
  const auto s=integrate(t);
  const auto j=sample(t);
  if(!s || !j) return {};
  const Pose rel=mount(j->yaw);
  const Pose base=s->sensor*rel.inverse();
  auto it=std::lower_bound(imu_.begin(),imu_.end(),t,[](const Imu& m,double ts){return m.t<ts;});
  if(it==imu_.end()) return {};
  const V3 gyro=rel.q*it->omega;
  const V3 velocity=s->velocity-base.q*gyro.cross(rel.p);
  return Motion{t,s->sensor,base,map_from_odom_,velocity,gyro-j->dyaw*V3::UnitZ()};
}

bool Estimator::observeDuringHold(double t,const Cloud& scan,const Joints& joint){
  // The IMU watchdog remains latched. Consecutive lidar views may carry a
  // local search region through the stop, never authorize control or update
  // the verified gyro reference. Drop this hint if continuity is lost.
  if(!previous_) return false;
  if(!lidar_hint_){
    const auto enc=sample(previous_t_);
    if(!enc || t-previous_t_>.31) return false;
    lidar_hint_=LidarHint{previous_t_,*previous_,*previous_*mount(enc->yaw),
                          state_?state_->velocity:V3::Zero()};
    if(auto last=predict(previous_t_)){
      lidar_hint_->base_velocity=last->velocity;
      lidar_hint_->yaw_rate=last->omega.z();
    }
  }
  const auto& old=*lidar_hint_;
  const double dt=t-old.t;
  if(dt<.035 || dt>.31) return false;
  const Q level=rz(-old.base.heading())*old.base.q;
  const HeadingWindow cone{old.base.heading(),std::min(1.18,.08+5.5*dt)};
  ++acquisitions;
  acquisition=matcher_.acquire(scan,joint.yaw,level,cuda_,0,old.base,cone);
  auto usable=[](const Match& m){return m.valid() && m.inliers>=.64 && m.quality>=.50;};
  if(!usable(acquisition.best) || acquisition.best.quality<.69){
    // At a ramp transition even the previous scan's gravity direction can
    // be stale. Use local 3-D registration solely to propose a new tilt.
    // Search again with that tilt and the original position / yaw bounds.
    // Never substitute the extrapolated pose for an absolute observation.
    Pose predicted{old.base.p+dt*old.base_velocity,rz(old.yaw_rate*dt)*old.base.q};
    auto fit=matcher_.tiltSeed(scan,predicted,joint.yaw);
    if(usable(fit) && (!usable(acquisition.best) || fit.quality>acquisition.best.quality+.09)){
      const Pose seed=fit.pose*mount(joint.yaw).inverse();
      const Q tilt=rz(-seed.heading())*seed.q;
      if(tilt.angularDistance(level)<=.24 && cone.includes(seed.heading()) &&
         (seed.p-predicted.p).norm()<=.23){
        ++acquisitions;++tilt_retries;
        auto refined=matcher_.acquire(scan,joint.yaw,tilt,cuda_,0,old.base,cone);
        if(!usable(acquisition.best) || refined.best.quality>acquisition.best.quality+.09)
          acquisition=std::move(refined);
      }
    }
  }
  const auto& result=acquisition.best;
  if(!usable(result)) return false;
  Pose sensor=result.pose;
  Cloud current=sampleScan(scan,.065,1700);
  // At a stop, starting the relative fit from the map update can transfer
  // its bias to two nearly identical consecutive observations. Test the
  // small-motion basin using the actual encoder change.
  const Pose rest=old.base*mount(joint.yaw);
  const bool slow=old.velocity.norm()<.16 && rest.q.angularDistance(sensor.q)<.095 &&
                  (rest.p-sensor.p).norm()<.20;
  pair=registerPair(reference_scan_,old.sensor,current,slow?rest:sensor);
  if(pair.valid() && pair.pose.q.angularDistance(sensor.q)<.090 &&
     (pair.pose.p-sensor.p).norm()<.20){
    // On a warped prior the absolute fit can have a persistent angular
    // bias despite many inliers. A well-constrained overlap with the last
    // frame should retain its heading for this short interruption.
    const bool overlap=pair.residual<.010 && pair.support>.52;
    const double amount=std::clamp(35.*pair.planar,.22,overlap?.97:.72);
    sensor.p+=amount*(pair.pose.p-sensor.p);
    sensor.q=sensor.q.slerp(overlap?.994:.76,pair.pose.q).normalized();
  }
  const auto base=sensor*mount(joint.yaw).inverse();
  const V3 velocity=(sensor.p-old.sensor.p)/dt;
  if((base.p-old.base.p).norm()>.07+3.55*dt) return false;
  const double tilt_step=(rz(-base.heading())*base.q).angularDistance(level);
  const bool transition=tilt_step>.24;
  if(transition && !(acquisition.confident() && result.quality>.75 &&
                     result.inliers>.80 && result.weak_direction>.03 &&
                     pair.supportsTransition(result.pose,dt,tilt_step))) return false;
  // Broad but ambiguous hypotheses may carry a search window to the next
  // view. Never restart integration from one of these hypotheses.
  // The rear wheels dropping onto a landing can change inclination by
  // more than a quarter radian between two 10 Hz scans. Require two new
  // absolute fixes after the transition before recovering from IMU loss.
  const bool strong=!transition && acquisition.confident() && result.weak_direction>.012;
  if(!strong && (velocity-old.velocity).norm()*dt>(pair.valid()?.215:.125)) return false;
  const auto filtered=(.58*old.velocity+.42*velocity).eval();
  const V3 body_velocity=(base.p-old.base.p)/dt;
  const double yaw_rate=wrap(base.heading()-old.base.heading())/dt;
  lidar_hint_=LidarHint{t,base,sensor,filtered,strong?old.confirmed+1:0,body_velocity,yaw_rate};
  reference_scan_=std::move(current);
  return true;
}

namespace {
Cloud distantSample(const Cloud& input){
  Cloud far;
  far.reserve(input.size());
  for(const auto& p:input) if(p.squaredNorm()>=.75*.75) far.push_back(p);
  // Use the same visibility mask for the late and current exposures. A
  // sparse reference loses normals on the more distant vertical faces.
  return sampleScan(far,.055,3000);
}
}
bool StationaryViews::align(const Cloud& reference,const Pose& base,double joint,
                            const Cloud& points,PairMatch& relative){
  if(reference.empty() || points.size()<400 || reference==points) return false;
  const Pose expected=mount(joint);
  relative=registerPair(reference,base,points,expected);
  relative.pose=relative.pose*expected.inverse();
  return relative.pairs>=200 && relative.support>.30 && relative.residual<.021 &&
         relative.planar>.022;
}

namespace {
bool sameStop(const PairMatch& m){
  return m.pose.p.norm()<.045 && m.pose.q.angularDistance(Q::Identity())<.025;
}
bool boundedSlip(const PairMatch& m){
  return m.pairs>=300 && m.support>.48 && m.residual<.015 && m.planar>.030 &&
         m.pose.p.norm()<.080 && m.pose.q.angularDistance(Q::Identity())<.040;
}
}

void StationaryViews::add(double last_fix,double t,double joint,const Cloud& points){
  if(t<=last_fix || t<last_+.055 || points.size()<600) return;
  const double gap=t-last_;
  if(count_ && gap>2.) *this={};
  auto cloud=distantSample(points);
  overlap_={};
  const bool fit=count_ && align(reference_,mount_,joint,cloud,overlap_);
  if(fit && sameStop(overlap_)){
    // If the gap could cover the entire ordinary 2 m search radius,
    // charge it at full speed, even when the scenes agree on both sides.
    // Require independent overlap before AND after such a hole.
    if(Reach::afterLoss(gap).radius>Reach{}.radius){
      if(recent_<2){*this={};return;}
      blind_+=gap;
      recent_=0;
    } else if(split()) second_seen_+=gap;
    last_=t;
    ++count_;
    ++recent_;
  } else if(fit && !split() && first_-last_fix<=1.8 && count_>=5 && recent_>=2 &&
            span()-blind_>=1. && gap<=1.2 && boundedSlip(overlap_)){
    // The chassis can settle a few more cm after braking at a ramp.
    // Allow exactly two independently stationary intervals. Charge the
    // entire transition at full speed and retain the original reference
    // for an independent check against the fresh scan.
    earlier_=std::move(reference_);
    earlier_mount_=mount_;
    reference_=std::move(cloud);
    mount_=mount(joint);
    last_=t;
    second_seen_=0.;
    blind_+=gap;
    ++count_;
    recent_=1;
  } else if(t-last_fix<=5. && cloud.size()>=400){
    // Braking on a spinning chassis can invalidate the initial reference.
    // Discard that evidence and charge the ENTIRE prefix at full speed.
    // A later start needs a longer stationary suffix before it can be used.
    earlier_.clear();
    first_=last_=t;
    mount_=mount(joint);
    count_=recent_=1;
    blind_=0.;
    reference_=std::move(cloud);
  }
}

std::optional<double> StationaryViews::unobserved(double last_fix,double now,double joint,
                                                const Cloud& fresh) const{
  if(first_-last_fix>1.8 && (count_<10 || span()-blind_<3.)) return {};
  if(count_<5 || recent_<2 || span()-blind_<1. || first_<=last_fix || now<=last_ || now-last_>1.2)
    return {};
  if(split() && (second_seen_<1. || recent_<5)) return {};
  const auto visible=distantSample(fresh);
  PairMatch current;
  if(!align(reference_,mount_,joint,visible,current) || !sameStop(current)) return {};
  if(split() && (!align(earlier_,earlier_mount_,joint,visible,current) || !boundedSlip(current)))
    return {};
  // Allow full commanded speed before and after the observed stop, plus
  // a full exposure for timing and displacement uncertainty at its edges.
  return first_-last_fix+blind_+now-last_+(split()?.20:.10);
}

namespace {
bool fullOverlap(const PairMatch& fit){
  return fit.pairs>=300 && fit.support>.45 && fit.residual<.016 && fit.planar>.035;
}
bool quietTail(const Pose& a,const Pose& b){
  return (a.p-b.p).norm()<.026 && a.q.angularDistance(b.q)<.045;
}
}

void Estimator::restartAtRest(double now){
  const auto encoder=sample(previous_t_);
  const bool eligible=previous_ && trusted(now) && previous_t_==lastScan() &&
      now-previous_t_<=.18 && reference_scan_.size()>=600 && encoder &&
      state_->velocity.norm()<.11 && std::abs(encoder->dyaw)<.12;
  reset(false);
  if(eligible) manual_anchor_=previous_t_;
}

bool Estimator::sameStation(const Cloud& before,const Pose& then,const Cloud& after,
                            const Pose& current,const Q& rotation){
  if(before.size()<600 || after.size()<600 || before==after ||
     !(rotation.angularDistance(Q::Identity())<.035)) return false;
  // Compare the two independent sensors in both directions. A healthy
  // IMU alone cannot establish the absence of constant translation.
  const auto fit=registerPair(before,then,after,Pose{V3::Zero(),rotation}*current);
  const Pose base=fit.pose*current.inverse();
  if(!fullOverlap(fit) || !(base.p.norm()<.037 && base.q.angularDistance(rotation)<.012)) return false;
  const auto reverse=registerPair(after,current,before,base.inverse()*then);
  const auto loop=base*reverse.pose*then.inverse();
  return fullOverlap(reverse) && loop.p.norm()<.014 && loop.q.angularDistance(Q::Identity())<.010;
}

bool BrakingViews::reciprocal(const PairMatch& forward,size_t n,const PairMatch& back,size_t m,
                              const Pose& loop){
  // PairMatch::planar is the minimum eigenvalue of the horizontal block
  // divided by the query size. Count only high-support, low-residual fits
  // whose independently estimated transforms close within 1 cm.
  auto dense=[](const PairMatch& fit,size_t points){
    return fit.pairs>=1200 && fit.support>.58 && fit.residual<.014 &&
           fit.planar>.024 && fit.planar*points>=64.;
  };
  return dense(forward,n) && dense(back,m) && loop.p.norm()<.010 &&
         loop.q.angularDistance(Q::Identity())<.004;
}

bool BrakingViews::constrained(const PairMatch& fit){
  // The roof can dominate the returns from a folded scanner. Retain a
  // floor on actual horizontal evidence after eliminating height and
  // rotation, and limit the residual scaled by that evidence to 5 mm.
  // This is a conditioning test, not a calibrated covariance estimate.
  return fit.pairs>=550 && fit.support>.59 && fit.residual<.016 &&
         fit.planar>.010 && fit.horizontal_info>8. &&
         fit.residual*fit.residual<.005*.005*fit.horizontal_info;
}

std::optional<Pose> BrakingViews::relative(double gap,const Pose& sensor,const Cloud& points,
                                            bool fresh,bool* inconclusive) const{
  if(points.size()<600 || points==reference_ || gap<=0. || gap>2.) return {};
  // Always compare against the first view. The previous registration
  // initializes the fit but errors cannot accumulate through a chain.
  const auto fit=registerPair(reference_,mount_,points,last_view_*sensor,true);
  const bool strong=fullOverlap(fit);
  if(!strong && (fit.pairs<1200 || fit.planar<=.024) && !constrained(fit)) return {};
  const Pose base=fit.pose*sensor.inverse();
  if(!(base.p.norm()<.21 && base.q.angularDistance(Q::Identity())<.20 &&
       (base.q*V3::UnitZ()).z()>std::cos(.055) &&
       (base.p-last_view_.p).norm()<.024+.18*gap &&
       base.q.angularDistance(last_view_.q)<.018+.09*gap)) return {};
  if(fresh || !strong){
    const auto back=registerPair(points,sensor,reference_,base.inverse()*mount_,true);
    const Pose loop=base*back.pose*mount_.inverse();
    const bool consistent=strong && fullOverlap(back) && loop.p.norm()<.018 &&
                          loop.q.angularDistance(Q::Identity())<.012;
    if(!consistent){
      if(base.p.norm()>=.12 || base.q.angularDistance(Q::Identity())>=.05) return {};
      if(!reciprocal(fit,points.size(),back,reference_.size(),loop)){
        if(!constrained(fit) || !constrained(back) ||
           loop.q.angularDistance(Q::Identity())>=.0035) return {};
        if(loop.p.norm()>=.008){
          // A single weak cycle can be treated as missing, never as a
          // motion estimate. Only when both measured poses are already
          // inside the stationary envelope. A conflicting view resets.
          if(inconclusive && loop.p.norm()<.015 && quietTail(base,last_view_) &&
             quietTail(mount_*back.pose.inverse(),last_view_))
            *inconclusive=true;
          return {};
        }
        if(fresh){
          // A local minimum in a repeating aisle may be self-consistent.
          // Require independent convergence from both sides, without a
          // penalty towards either artificial starting point. The original
          // forward and reverse registrations remain the measurements.
          Pose a;
          for(double sign:{1.,-1.}){
            Pose offset=last_view_;
            offset.p+=sign*V3(.060,-.060,0.);
            const auto other=unanchoredPair(reference_,mount_,points,offset*sensor);
            if(!constrained(other) || (other.pose.p-fit.pose.p).norm()>=.012 ||
               other.pose.q.angularDistance(fit.pose.q)>=.006) return {};
            if(sign>0) a=other.pose;
            else if((a.p-other.pose.p).norm()>=.006 ||
                    a.q.angularDistance(other.pose.q)>=.0035) return {};
          }
        }
      }
    }
  }
  return base;
}

void BrakingViews::add(double last_fix,double t,double joint,const Cloud& points,bool anchored){
  // A chassis can still be releasing tyre load when the first reference
  // arrives. Start over only behind a chain of distinct absolute fixes.
  // A late relative check can never grant a travel bound by itself.
  if(t-last_fix<1. || (count_ && t-last_<.055) ||
     (!anchored && (late(last_fix) || (!count_ && t-last_fix>1.8)))) return;
  auto cloud=distantSample(points);
  const auto sensor=mount(joint);
  if(!count_){
    if(cloud.size()<600) return;
    reference_=std::move(cloud);
    mount_=sensor;
    first_=last_=t;
    count_=recent_=1;
    tail_.emplace_back(t,last_view_);
    return;
  }
  bool inconclusive=false;
  auto base=relative(t-last_,sensor,cloud,false,&inconclusive);
  if(!base && !missed_ && recent_>=5 && t-last_<=.20 && inconclusive){
    missed_=pending_=true;
    return;
  }
  if(!base){*this={};return;}
  if(pending_){
    // Charge the full gap between valid views. Do not let a skipped
    // sample create the only evidence for a stationary tail.
    if(t-last_>.42 || !quietTail(last_view_,*base)){*this={};return;}
    blind_+=t-last_;
    pending_=false;
  }
  const bool missing=Reach::afterLoss(t-last_).radius>Reach{}.radius;
  if(missing){
    if(recent_<2){*this={};return;}
    blind_+=t-last_;
    recent_=0;
    tail_.clear();
  }
  // Measure stability over a trailing interval. A resettable latch can
  // expire exactly when the fresh measurement arrives during a slow yaw.
  tail_.emplace_back(t,*base);
  while(tail_.size()>1 && t-tail_[1].first>=1.5) tail_.pop_front();
  while(tail_.size()>1 && !quietTail(tail_.front().second,*base)) tail_.pop_front();
  last_view_=*base;
  last_=t;
  ++count_;++recent_;
}

std::optional<double> BrakingViews::unobserved(double last_fix,double now,double joint,
                                              const Cloud& fresh,bool anchored) const{
  if((late(last_fix) && !anchored) || pending_ || first_<=last_fix ||
     count_<12 || tail_.size()<5 || settled()<1.5 ||
     last_-first_-blind_<3. || now<=last_ || now-last_>1.2) return {};
  const auto points=distantSample(fresh);
  const auto sensor=mount(joint);
  const auto base=relative(now-last_,sensor,points,true);
  if(!base) return {};
  for(const auto& view:tail_) if(!quietTail(view.second,*base)) return {};
  // The transition allowance covers 0.21 m drift plus one exposure.
  return first_-last_fix+blind_+(now-last_)+.20;
}

std::optional<Cloud> centredView(const TimedScan& scan,const std::deque<Joints>& joints,double yaw){
  if(!scan.rolling() || scan.duration>maxExposure || !std::isfinite(scan.end()+yaw) ||
     scan.points.empty() || scan.offsets.size()!=scan.points.size() || joints.size()<2 ||
     joints.front().t>scan.start || joints.back().t<scan.end()) return {};
  // Keep a continuous bracket for the entire exposure, including
  // intervals without returns. Angles may wrap and packets can be out
  // of order. A resumed encoder must not bridge a missing interval.
  const auto after=std::upper_bound(joints.begin(),joints.end(),scan.start,
      [](double t,const Joints& j){return t<j.t;});
  if(after==joints.begin() || after==joints.end()) return {};
  const auto last=std::lower_bound(after,joints.end(),scan.end(),
      [](const Joints& j,double t){return j.t<t;});
  if(last==joints.end()) return {};
  for(auto b=after;b<=last;++b){
    const auto a=std::prev(b);
    const double dt=b->t-a->t;
    const double turn=wrap(b->yaw-a->yaw);
    if(!(dt>0. && dt<=.015 && std::abs(a->dyaw)<3. && std::abs(b->dyaw)<3. &&
         std::abs(turn-.5*dt*(a->dyaw+b->dyaw))<.004+.2*dt)) return {};
  }
  const Pose centre=mount(yaw).inverse();
  Cloud result;
  result.reserve(scan.points.size());
  for(size_t i=0;i<scan.points.size();++i){
    const double dt=scan.offsets[i];
    if(!(dt>=0. && dt<=scan.duration+1.e-7) || !scan.points[i].allFinite()) return {};
    const double stamp=scan.start+std::min(dt,scan.duration);
    const auto b=std::lower_bound(after,std::next(last),stamp,
        [](const Joints& j,double t){return j.t<t;});
    const auto a=std::prev(b);
    const double position=a->yaw+wrap(b->yaw-a->yaw)*(stamp-a->t)/(b->t-a->t);
    const Pose delta=centre*mount(position);
    result.push_back((delta*scan.points[i].cast<double>()).cast<float>());
  }
  return result;
}

ExposureEdges ExposureEdges::split(const Cloud& scan,const std::vector<float>& times){
  if(scan.empty() || scan.size()!=times.size()) return {};
  ExposureEdges edges;
  for(size_t i=0;i<times.size();++i){
    const auto t=times[i];
    if(!valid(t) || !scan[i].allFinite()) return {};
    if(std::abs(t)<.021 || scan[i].squaredNorm()<=.75*.75) continue;
    (t<0.?edges.early:edges.late).push_back(scan[i]);
  }
  return edges;
}

// Full rolling scans straddling an outage include a whole exposure of
// slack in the travel budget. When that alone admits the field mirror,
// try three independent map fits using point clocks. Never shorten the
// full-scan budget based on proximity to the previous position alone.
std::optional<SearchResult> GapContinuity::bridge(const Localizer& matcher,bool cuda,
    double gap,double joint,const Cloud& early,const Cloud& scan) const{
  if(count_<4 || inclined_ || gap<.90 || gap>1.55 ||
     late_.size()<950 || early.size()<950) return {};
  const auto strong=[](const SearchResult& fit){
    return fit.confident() && fit.best.inliers>.90 && fit.best.quality>.76 &&
           fit.best.quality>fit.alternative+.075 && fit.best.weak_direction>.027 &&
           fit.support.bearingDiversity() && !fit.support.occluded();
  };
  const auto search=[&](const Cloud& cloud,double yaw,const Pose& from,double dt){
    auto fit=matcher.acquire(cloud,yaw,Q::Identity(),cuda,0,from,
        HeadingWindow{from.heading(),kPi},Reach::afterLoss(dt,true));
    // A bounded recovery search does not populate the cold-start ray
    // statistics. Check the actual slice against the registered map.
    if(fit.best.valid()){
      fit.support=matcher.visibility(cloud,fit.best.pose);
      fit.separation=std::max(fit.separation,fit.support.separation());
    }
    return fit;
  };
  const auto close=[](const Pose& a,const Pose& b){
    return (a.p-b.p).norm()<.045 && a.q.angularDistance(b.q)<.024;
  };
  const auto end=search(late_,late_yaw_,last_,maxExposure);
  if(!strong(end)) return {};
  const Pose before=end.best.pose*mount(late_yaw_).inverse();
  if(!close(before,last_)) return {};
  // Every retained point of the earlier frame is at least 21 ms
  // after its midpoint. Every point of the next slice is at least
  // 21 ms before its own. Reserve 2 ms for point clock rounding.
  const auto start=search(early,joint,before,gap-.040);
  if(!strong(start)) return {};
  const Pose after=start.best.pose*mount(joint).inverse();
  const auto whole=search(scan,joint,after,maxExposure);
  if(!strong(whole) || !close(whole.best.pose*mount(joint).inverse(),after)) return {};
  return whole;
}

void GapContinuity::observe(const Localizer& matcher,bool cuda,double fix,const Pose& origin,
                            double stamp,double joint,const Cloud& scan,bool relative_ready,
                            const std::vector<float>& times){
  if(anchor_!=fix) *this={};
  // Reserve the extra map searches for the central region where even a
  // few seconds of lost coverage could include the opposite position.
  // A drawing cannot certify that the intervening routes are sealed.
  if(matcher.coarse() || stamp-fix<.90 || (count_ && stamp-stamp_<.17) ||
     (origin.xy()-matcher.fieldCentre()).norm()>Reach::afterLoss(2.).radius) return;
  const double dt=stamp-(count_?stamp_:fix);
  if(dt>(inclined_?2.35:1.55)){*this={};return;}
  std::optional<Q> slope;
  if(!count_ || inclined_){
    slope=exposureLevel(scan,joint);
    // Use the tilt threshold only to select the initial search model.
    // A chassis can settle back towards level as the tyres unload.
    // Keep requiring an independent plane on every subsequent inclined
    // check, even if that measured plane is now almost horizontal.
    if(!inclined_ && slope && slope->angularDistance(Q::Identity())<.055) slope.reset();
    if(inclined_ && !slope) return; // missing span charged at full speed
  }
  // A gap can invalidate the fixed relative reference while a short
  // sequence of absolute views has already identified the approach.
  // Continue checking that sequence across the full elapsed interval.
  // It still cannot release motion: recoverGap separately requires
  // current relative overlap and two fresh absolute registrations.
  const bool provisional=!slope && !relative_ready && count_<3;
  const Pose& from=count_?last_:origin;
  // No angular continuity is assumed, even between nearby exposures.
  // Charge the whole exposure in addition to the inter-frame interval.
  auto fit=matcher.acquire(scan,joint,slope.value_or(Q::Identity()),cuda,0,from,
      HeadingWindow{from.heading(),kPi},Reach::afterLoss(dt+.10,true));
  if(fit.best.valid()){
    fit.support=matcher.visibility(scan,fit.best.pose);
    if(!fit.support.bearingDiversity() || fit.support.occluded()){*this={};return;}
    fit.separation=std::max(fit.separation,fit.support.separation());
  }
  // Under residual brake load consecutive views can move too far for a
  // common stationary reference. Begin the map check without it only on
  // a strong non-ambiguous fit. It still needs an independent quiet tail.
  if(provisional && !(fit.confident() && fit.best.inliers>.90 && fit.best.quality>.76 &&
     fit.best.quality>fit.alternative+.09 && fit.best.weak_direction>.030)){
    *this={};return;
  }
  auto edges=ExposureEdges::split(scan,times);
  if(fit.symmetric && !slope){
    if(auto checked=bridge(matcher,cuda,dt,joint,edges.early,scan)){
      fit=*checked;
      ++links_;
    }
  }
  // A blurred but consistent view while braking is not an anchor. Its
  // entire interval is charged to the next search. A credible rival or
  // opposing translation still breaks the chain immediately.
  if(inclined_ && fit.confident() && fit.best.quality<=.76 &&
     fit.best.quality>fit.alternative+.09 && fit.best.inliers>.90 &&
     fit.best.weak_direction>.03 && !fit.support.occluded() &&
     ((fit.best.pose*mount(joint).inverse()).p-last_.p).norm()<.028+.16*dt) return;
  if(!append(fix,origin,stamp,fit,joint,slope)){*this={};return;}
  late_=std::move(edges.late);
  late_yaw_=joint;
}

bool GapContinuity::append(double fix,const Pose& origin,double stamp,
                           const SearchResult& fit,double joint,const std::optional<Q>& slope){
  const auto& m=fit.best;
  if(!fit.confident() || m.inliers<=.82 || m.quality<=.74 ||
     m.quality<=fit.alternative+.055 || m.weak_direction<=.020 || fit.support.occluded())
    return false;
  const Pose base=m.pose*mount(joint).inverse();
  const double dt=stamp-(count_?stamp_:fix);
  if(!(dt>0. && dt<=(inclined_?2.35:1.55) && stamp-fix>=.90)) return false;
  if(slope){
    if(!(m.inliers>.90 && m.quality>.76 && m.quality>fit.alternative+.09 &&
         m.weak_direction>.030 && (base.q*V3::UnitZ()).z()>std::cos(.38) &&
         (base.q*slope->conjugate()*V3::UnitZ()).z()>std::cos(.025))) return false;
  }else if(!((base.q*V3::UnitZ()).z()>std::cos(.065))) return false;
  if(!count_){
    if(!((base.p-origin.p).norm()<1.50)) return false;
    inclined_=slope.has_value();
    anchor_=fix;start_=stamp;station_=first_=base;
  }else{
    if(fix!=anchor_ || slope.has_value()!=inclined_ || !(dt>=.17 &&
       (base.p-first_.p).norm()<.16 && (base.p-last_.p).norm()<.028+.16*dt)) return false;
    // A stopped ramp can still turn as the tyres settle. Bound every
    // independently matched step. Demand the same quiet tail as on a
    // level surface before the chain may shorten a search horizon.
    const auto turn=base.q.angularDistance(last_.q);
    if(!(turn<.020+.055*dt && base.q.angularDistance(station_.q)<.07)){
      // Residual angular velocity also occurs on level ground. Require
      // strong independent evidence and a small step on a level chassis.
      // Reset the quiet period, never its position or original turn bound.
      const bool settling=inclined_?turn<.020+.65*dt && base.q.angularDistance(first_.q)<.90:
          turn<.020+.09*dt && base.q.angularDistance(first_.q)<.30 &&
          m.inliers>.90 && m.quality>.76 && m.quality>fit.alternative+.09 &&
          m.weak_direction>.030 && fit.support.bearingDiversity();
      if(!settling) return false;
      start_=stamp;station_=base;
    }
  }
  ++count_;stamp_=stamp;last_=base;
  return true;
}

std::optional<double> GapContinuity::horizon(double fix,const Pose& origin,double now) const{
  if(fix!=anchor_ || count_<10 || stamp_-start_<3. ||
     !(now>stamp_ && now-stamp_<=1.20)) return {};
  // Still search from the original trusted pose. Cover its entire
  // measured displacement, 10 cm of additional uncertainty and all
  // possible travel from the last checked view to the new exposure.
  return now-stamp_+.10+((last_.p-origin.p).norm()+.10)/3.65;
}

void GapContinuity::intersect(Reach& reach,double fix,const Pose& origin,double now) const{
  if(!reach.reject_twin || !horizon(fix,origin,now)) return;
  // A disk around the last trusted pose must cover all measured brake
  // travel. It also includes points just as far in the opposite direction.
  // A valid hypothesis must be reachable from the last independently
  // checked view too. Allow an entire scan plus 35 cm for discrepancies.
  // Do not centre either fresh search on its predecessor or copy its yaw.
  reach.last_checked=last_.xy();
  reach.last_radius=Reach::afterLoss(now-stamp_+.10).radius+.35;
}

bool GapContinuity::corroborates(const Pose& base) const{
  return count_>=10 && (last_.p-base.p).norm()<.09 &&
         last_.q.angularDistance(base.q)<.045;
}

void Estimator::Review::add(const Localizer& model,bool cuda,const Pose& origin,double fix,
                            double t,double yaw,const Cloud& scan,const std::vector<float>& times){
  const auto begin=Clock::now();
  rest.add(fix,t,yaw,scan);
  braking.add(fix,t,yaw,scan,chain.count()>=4);
  chain.observe(model,cuda,fix,origin,t,yaw,scan,rest.count()>=3 || braking.count()>=2,times);
  ms=1000.*elapsed(begin);
}

void Estimator::replayDelayed(double fix,double t,double joint,const Cloud& scan,
                              const std::vector<float>& times){
  if(!previous_ || !std::isfinite(fix+t+joint) || std::abs(previous_t_-fix)>1.e-6 ||
     t<=fix || t>=imuStamp() || gyro_break_<=fix || review_.valid() || trusted(imuStamp()))
    throw std::invalid_argument("delayed view does not match a recorded interruption");
  Review r{std::move(delayed_),std::move(coast_),std::move(continuity_)};
  r.add(matcher_,cuda_,*previous_,previous_t_,t,joint,scan,times);
  delayed_=std::move(r.rest);
  coast_=std::move(r.braking);
  continuity_=std::move(r.chain);
  ++delayed_checks;
}

bool Estimator::collectReview(){
  if(!review_.valid()) return true;
  if(review_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return false;
  auto result=review_.get();
  slowest_review_ms=std::max(slowest_review_ms,result.ms);
  if(previous_ && pending_fix_==previous_t_ && pending_fix_>=0.){
    delayed_=std::move(result.rest);
    coast_=std::move(result.braking);
    continuity_=std::move(result.chain);
  }
  pending_fix_=-1.;
  return true;
}

void Estimator::checkDelayed(const TimedScan& frame,double now){
  if(!previous_ || trusted(now) || !frame.rolling() || frame.offsets.size()!=frame.points.size() ||
     frame.start<=previous_t_ ||
     !(now-frame.end()>=.48 && now-frame.end()<1.25)) return;
  // Drop an old exposure rather than accumulate a queue. The next
  // check still pays for the whole missing interval at full speed.
  if(!collectReview()){++skipped_checks;return;}
  const double t=frame.start+.5*frame.duration;
  const auto joint=sample(t);
  if(!joint) return;
  // There is no continuous IMU. Remove only the known scanner motion
  // before testing the static hypothesis. The result is never passed to
  // odometry, perception, mapping or the fresh absolute pose search.
  int early=0,late=0;
  for(size_t i=0;i<frame.points.size();++i){
    if(frame.points[i].squaredNorm()<.75*.75) continue;
    early+=frame.offsets[i]<frame.duration*.33;
    late+=frame.offsets[i]>frame.duration*.67;
  }
  if(early<200 || late<200) return;
  auto points=centredView(frame,joints_,joint->yaw);
  if(!points) return;
  ++delayed_checks;
  if(std::abs(joint->dyaw)>.15) ++delayed_turns;
  std::vector<float> times=frame.offsets;
  for(auto& dt:times) dt-=.5*frame.duration;
  if(record_view) record_view(false,previous_t_,t,joint->yaw,*points,times);
  if(!review_matcher_) review_matcher_=std::make_shared<Localizer>(world_);
  pending_fix_=previous_t_;
  auto check=[result=Review{delayed_,coast_,continuity_},model=review_matcher_,cuda=cuda_,
              origin=*previous_,fix=previous_t_,t,yaw=joint->yaw,scan=std::move(*points),
              times=std::move(times)]() mutable {
    result.add(*model,cuda,origin,fix,t,yaw,scan,times);
    return std::move(result);
  };
  try{
    review_=std::async(std::launch::async,std::move(check));
  }catch(const std::system_error&){
    ++skipped_checks;
    pending_fix_=-1.;
  }
}

bool Estimator::recoverGap(double t,const Cloud& raw,const Joints& joint){
  const auto& old=*previous_;
  const double age=t-previous_t_;
  double horizon=age;
  bool chained=false;
  // Losing the relative reference is itself a replayable failure.
  // Include the dense post-gap exposures even when both checks reset.
  if(record_view && delayed_checks) record_view(true,previous_t_,t,joint.yaw,raw,{});
  if(delayed_.count() || coast_.count()){
    auto bound=delayed_.unobserved(previous_t_,t,joint.yaw,raw);
    if(!bound || *bound>1.2){
      // Both checks independently cover the same interval. The first
      // reference may be much later if the robot was still braking.
      const auto coasting=coast_.unobserved(previous_t_,t,joint.yaw,raw,
          continuity_.horizon(previous_t_,old,t).has_value());
      if(coasting && (!bound || *coasting<*bound)){
        bound=coasting;
        ++coast_searches;
        if(coast_.late(previous_t_)) ++late_searches;
      }
    }
    if(bound){
      horizon=std::min(age,*bound);
      // Absolute checks alone cannot establish a stop. Require a
      // separate relative proof extending through this fresh scan.
      if(const auto checked=continuity_.horizon(previous_t_,old,t);
         checked && *checked<horizon){
        horizon=*checked;
        chained=true;
        ++continuity_searches;
      }
      ++delayed_searches;
      gap_bound_s=horizon;
    }
  }
  auto reach=Reach::afterLoss(horizon,delayed_.count() || coast_.count());
  if(chained) continuity_.intersect(reach,previous_t_,old,t);
  // After one field diagonal even a perfect registration cannot choose
  // the correct half. Do not repeatedly run a full-field search at rest.
  if(reach.radius>35.){
    reason="UNOBSERVABLE_SIDE";return false;
  }
  const HeadingWindow cone{old.heading(),std::min(kPi,.09+7.2*age)};
  const auto up=gravity(t,joint.yaw);
  Q level=up.value_or(age<.65?rz(-old.heading())*old.q:Q::Identity());
  ++acquisitions;
  acquisition=matcher_.acquire(raw,joint.yaw,level,cuda_,0,old,cone,reach);
  const auto& candidate=acquisition.best;
  const auto fresh_base=candidate.pose*mount(joint.yaw).inverse();
  const bool level_confirmed=!chained || !continuity_.inclined() ||
      (up && (fresh_base.q*up->conjugate()*V3::UnitZ()).z()>std::cos(.035));
  const bool reliable=acquisition.confident() && level_confirmed && candidate.quality>.53 &&
                      candidate.inliers>.68 && candidate.weak_direction>.013 &&
                      (!chained || continuity_.corroborates(fresh_base));
  if(!reliable){
    reason=acquisition.symmetric?"UNOBSERVABLE_SIDE":"GAP_AMBIGUOUS";
    next_search_=t+(acquisition.symmetric?.42:.16);
    return false;
  }
  // The restored gyro has no relationship to the pre-outage gyro, but
  // can check the change between two independent absolute registrations.
  const InertialState prev=distant_candidate_.value_or(InertialState{-1,{},V3::Zero()});
  distant_candidate_=InertialState{t,candidate.pose,V3::Zero()};
  next_search_=t+.05;
  reason="VERIFY_GAP";
  const double dt=t-prev.t;
  if(dt<.05 || dt>.25) return false;
  const auto gyro=accumulated(t),last_gyro=accumulated(prev.t);
  const auto encoder=sample(prev.t);
  if(!gyro || !last_gyro || !encoder) return false;
  const auto from=prev.sensor*mount(encoder->yaw).inverse();
  const auto to=candidate.pose*mount(joint.yaw).inverse();
  if((from.p-to.p).norm()>.065+3.65*dt ||
     (prev.sensor.q*last_gyro->conjugate()*(*gyro)).angularDistance(candidate.pose.q)>.049)
    return false;
  match=candidate;
  state_=InertialState{t,candidate.pose,(candidate.pose.p-prev.sensor.p)/dt};
  distant_candidate_.reset();
  map_from_odom_=to;
  streak_=0;
  return true;
}

void Estimator::correctAxes(const Cloud& scan){
  const Pose prior=state_->sensor;
  const auto axes=wallAxes(scan,prior.q);
  if(!axes.supported() || std::abs(axes.error)<.007 || std::abs(axes.error)>.080) return;
  Pose start=prior;
  start.q=(rz(-axes.error)*prior.q).normalized();
  auto refined=matcher_.align(scan,start);
  if(!refined.valid() || refined.inliers<match.inliers-.095 ||
      refined.quality<match.quality-.078 || (refined.pose.p-prior.p).norm()>.23)
    return;
  const Pose correction=refined.pose*prior.inverse();
  // Treat this as a frame correction, not as a burst of acceleration.
  map_from_odom_=correction*map_from_odom_;
  state_->sensor=refined.pose;
  state_->velocity=correction.q*state_->velocity;
  match=refined;
  ++axis_updates;
}

// Estimate a residual gyro bias while booting on a drawing. No absolute
// orientation, map height, acceleration bias or chassis command is assumed.
// A spinning start, an unobservable pair or vibration leaves it unset.
void Estimator::calibrateAtRest(double t,const Joints& joint,const Cloud& raw){
  if(!gyro_bias_.isZero() || raw.size()<500) return;
  if(std::abs(joint.dyaw)>.02 || std::abs(joint.droll)>.05){
    calibration_view_.reset();
    return;
  }
  if(!calibration_view_ || t-calibration_view_->t>.85 ||
     calibration_view_->t<gyro_break_ || std::abs(wrap(joint.yaw-calibration_view_->yaw))>.002){
    calibration_view_=BootScan{t,joint.yaw,sampleScan(raw,.06,2100)};
    return;
  }
  const auto& a=*calibration_view_;
  // A delayed first laser packet can leave only three short exposures
  // before verification. Include the preceding quiet IMU history, but
  // never average across a sensor break, a rotating head or a chassis turn.
  if(t-a.t<.36 && (streak_<2 || t-a.t<.18)) return;
  const double start=std::max(gyro_break_,t-1.5);
  if(t-start<.36) return;
  for(const auto& j:joints_) if(j.t>=start && j.t<=t &&
     (std::abs(wrap(j.yaw-joint.yaw))>.002 || std::abs(j.dyaw)>.02 ||
      std::abs(j.droll)>.05)) return;
  V3 omega=V3::Zero(),force=V3::Zero();
  double force2=0.,rate2=0.;
  int n=0;
  for(const auto& m:imu_) if(m.t>=start && m.t<=t){
    omega+=m.omega;force+=m.acc;
    force2+=m.acc.squaredNorm();rate2+=m.omega.squaredNorm();++n;
  }
  if(n<60 || omega.norm()>n*.014 || rate2>n*.030*.030 ||
     std::abs(force.norm()/n-9.81)>.2 || force2/n-force.squaredNorm()/(n*n)>.45*.45){
    calibration_view_.reset();
    return;
  }
  const auto match=registerPair(a.points,mount(a.yaw),sampleScan(raw,.06,2100),mount(joint.yaw));
  const auto delta=match.pose*mount(joint.yaw).inverse();
  if(match.pairs<300 || match.support<.34 || match.planar<.02 || match.residual>.029 ||
     delta.p.norm()>.009 || delta.q.angularDistance(Q::Identity())>.0025) return;
  gyro_bias_=omega/n;
  calibration_view_.reset();
}

bool BrakingViews::agreesAtRest(const PairMatch& forward,const PairMatch& back,
                               const Pose& origin,const Pose& old_arm,const Pose& arm,double dt){
  if(!constrained(forward) || !constrained(back)) return false;
  const auto a=forward.slowVelocity(origin,arm,dt),b=back.slowVelocity(origin,old_arm,dt);
  if(!a || !b) return false;
  const Pose delta=origin.inverse()*forward.pose*arm.inverse();
  const Pose inverse=origin.inverse()*back.pose*old_arm.inverse();
  const Pose loop=delta*inverse;
  return loop.p.norm()<.006*dt && loop.q.angularDistance(Q::Identity())<.0035;
}

void StopWindow::push(double t,const Pose& base,const Pose& arm,const Cloud& scan){
  if(!frames_.empty()){
    const double dt=t-frames_.back().t;
    if(!(dt>.085 && dt<.115)) clear();
  }
  Frame f{t,base,{}};
  f.local.reserve(scan.size());
  for(const auto& point:scan){
    const V3 x=arm*point.cast<double>();
    // Avoid double-counting a close floor patch and near-field returns
    // from the chassis as evidence for horizontal translation.
    if(x.z()>-.20 && x.squaredNorm()>.75*.75) f.local.push_back(x.cast<float>());
  }
  if(f.local.size()<200 || (!frames_.empty() && f.local==frames_.back().local)){
    clear();return;
  }
  frames_.push_back(std::move(f));
  if(frames_.size()>group*2) frames_.pop_front();
}

std::optional<V3> StopWindow::velocity() const {
  if(frames_.size()!=group*2) return {};
  const Pose& last=frames_.back().veto;
  double dt=0.;
  for(size_t i=0;i<frames_.size();++i){
    const auto& f=frames_[i];
    // Absolute registration may veto a pair. Do not use it to align the
    // points, as that would remove the very displacement being measured.
    if((last.p-f.veto.p).norm()>.035 || last.q.angularDistance(f.veto.q)>.022) return {};
    if(i<group) dt+=(frames_[i+group].t-f.t)/group;
  }
  if(!(dt>.56 && dt<.64)) return {};
  const auto gather=[&](size_t start){
    Cloud points;
    for(size_t i=start;i<start+group;++i){
      const auto& part=frames_[i].local;
      points.insert(points.end(),part.begin(),part.end());
    }
    return sampleScan(points,.060,2100);
  };
  const Cloud a=gather(0),b=gather(group);
  if(a==b) return {};
  const Pose origin{};
  const auto first=registerPair(a,origin,b,origin,true);
  if(!BrakingViews::constrained(first)) return {};
  const auto reverse=registerPair(b,origin,a,origin,true);
  if(!BrakingViews::agreesAtRest(first,reverse,origin,origin,origin,dt)) return {};
  const V3 measured=(first.pose.p+reverse.pose.inverse().p)/(2.*dt);
  if(measured.norm()>=.010) return {};
  return last.q*measured;
}

bool StopWindow::steady(std::span<const V2> velocities){
  if(velocities.size()!=11) return false;
  V2 mean=V2::Zero();
  for(const auto& v:velocities) mean+=v;
  mean/=double(velocities.size());
  for(size_t i=0;i<velocities.size();++i){
    const auto& v=velocities[i];
    if(!v.allFinite() || (v-mean).norm()>=.006 ||
       (i && (v-velocities[i-1]).norm()>=.006)) return false;
  }
  return true;
}

bool Estimator::quietBrake(double t,const Pose& arm) const {
  // Integrate in one gyro frame. Remove the mean specific force so
  // that a small constant map tilt cannot masquerade as a reversal.
  // This is a variation check only: none of these velocities can be
  // written into the state or prove a stop on their own.
  constexpr double span=1.10;
  if(imu_.empty() || gyro_break_>=t-span || t-last_sparse_<=span) return false;
  const auto start=std::upper_bound(imu_.begin(),imu_.end(),t-span,
      [](double x,const Sample& s){return x<s.t;});
  const auto end=std::upper_bound(start,imu_.end(),t,
      [](double x,const Sample& s){return x<s.t;});
  if(end-start<205 || start->t>t-span+.0065 || t-std::prev(end)->t>.0065) return false;
  V3 mean=V3::Zero();
  for(auto i=start;i!=end;++i){
    if(i->bracketed || (i!=start && (i->t-std::prev(i)->t>.0075 ||
                                     i->t-std::prev(i)->t<.0025))) return false;
    mean+=i->accumulated*i->acc;
  }
  mean/=double(end-start);
  if(std::abs(mean.norm()-9.81)>.15) return false;
  const Q body=arm.q*std::prev(end)->accumulated.conjugate();
  const V3 offset=arm.q.conjugate()*arm.p;
  V3 integral=V3::Zero();
  std::array<V2,11> velocities;
  velocities.fill(V2::Zero());
  std::array<int,11> counts{};
  for(auto i=start;i!=end;++i){
    const double dt=i==start?0.:i->t-std::prev(i)->t;
    integral+=dt*(i->accumulated*i->acc-mean);
    const V3 v=body*(integral-i->accumulated*i->omega.cross(offset));
    const int bin=std::clamp(int((i->t-t+span)*10.),0,10);
    velocities[bin]+=v.head<2>();
    ++counts[bin];
  }
  for(size_t i=0;i<counts.size();++i){
    if(counts[i]<16) return false;
    velocities[i]/=counts[i];
  }
  return StopWindow::steady(velocities);
}

// A biased drawing or an imperfect survey can tilt scan-to-map enough to integrate
// centimetres/s of fictitious motion at rest. IMU quietness alone cannot
// distinguish coasting from standing still. Make an independent speed
// observation over a longer baseline, including the measured yaw arm.
void Estimator::correctLowSpeed(const Cloud& scan,const Joints& joint,Registration& registration){
  const double t=state_->t;
  if(streak_<3 || misses_ || registration.from<0 || gyro_break_>t-.20 ||
     state_->velocity.norm()>.16 || scan.size()<300) {
    clearStops();return;
  }
  for(auto it=joints_.rbegin();it!=joints_.rend() && it->t>t-.20;++it){
    if(it->t<=t && (std::abs(it->dyaw)>.065 || std::abs(it->droll)>.09)){
      clearStops();return;
    }
  }
  V3 mean=V3::Zero(),rate=V3::Zero();
  const bool survey=field_stops_ && !matcher_.coarse();
  const Pose rel=mount(joint.yaw);
  double force2=0.,rate2=0.,peak_yaw=0.,peak_rate=0.;
  int n=0;
  for(auto it=imu_.rbegin();it!=imu_.rend() && it->t>t-.20;++it){
    if(it->t>t) continue;
    mean+=it->acc;force2+=it->acc.squaredNorm();
    rate+=it->omega;rate2+=it->omega.squaredNorm();++n;
    if(survey){
      peak_rate=std::max(peak_rate,it->omega.squaredNorm());
      peak_yaw=std::max(peak_yaw,std::abs((rel.q*it->omega).z()));
    }
  }
  if(n<28 || std::abs(mean.norm()/n-9.81)>.19){
    clearStops();return;
  }
  const double variance=force2/n-mean.squaredNorm()/(n*n);
  const bool rocking=rate2>n*.070*.070 || variance>.36*.36;
  // After braking on a lip the chassis can rock in pitch or roll for
  // several seconds. This can only nominate a pair for a two-way check.
  // Do not accept a turn, sustained angular drift, shock or a sparse IMU.
  if(rocking && (!survey || n<36 || peak_yaw>.032 || peak_rate>.26*.26 ||
      rate.norm()>n*.095 || rate2>n*.135*.135 || variance>.47*.47)){
    clearStops();return;
  }
  const Pose before=state_->sensor,base=before*rel.inverse();
  if(survey){
    if(n>=36 && peak_yaw<.032 && rate.norm()<n*.055 && variance<.36*.36 &&
       t-last_sparse_>.20 && state_->velocity.norm()<.10)
      stop_window_.push(t,base,rel,scan);
    else stop_window_.clear();
  }
  if(quiet_.empty() || t-quiet_.back().t>=.35)
    quiet_.push_back({t,base,before,scan,rocking});
  while(quiet_.size()>2) quiet_.pop_front();
  if(quiet_.size()<2) return;
  const auto& anchor=quiet_.front();
  ++slow_checks;
  const bool reciprocal=rocking || anchor.rocking;
  const auto fit=registerPair(anchor.scan,anchor.sensor,scan,anchor.base*rel,reciprocal);
  auto measured=fit.slowVelocity(anchor.base,rel,t-anchor.t);
  bool stacked=false;
  if(!measured){
    // Only weak horizontal conditioning can nominate the longer fit.
    // Do not average away recent movement, poor overlap or an impact.
    const Pose at=fit.pose*rel.inverse();
    if(!survey || !(fit.planar<=.023 && fit.pairs>=550 && fit.support>.59 &&
       fit.residual<.016 && at.q.angularDistance(anchor.base.q)<.010 &&
      (at.p-anchor.base.p).norm()<.020*(t-anchor.t)) || !quietBrake(t,rel)) return;
    measured=stop_window_.velocity();
    if(!measured) return;
    stacked=true;
  } else if(reciprocal){
    const auto back=registerPair(scan,anchor.base*rel,anchor.scan,anchor.sensor,true);
    const Pose old_arm=anchor.base.inverse()*anchor.sensor;
    if(!BrakingViews::agreesAtRest(fit,back,anchor.base,old_arm,rel,t-anchor.t)) return;
  }
  const V3 up=before.q*mean.normalized();
  if(up.z()<.998) return;
  // A survey already constrains roll and pitch. Using a second attitude
  // estimate at every slow pair also moves the lever arm and can pull
  // the absolute registration sideways. Keep only the independent speed
  // observation there. On drawings retain the gravity correction about
  // the base origin on map -> odom.
  Pose corrected=base;
  if(matcher_.coarse()){
    const Q tilt=Q(1.+up.z(),up.y(),-up.x(),0).normalized();
    corrected.q=(tilt*base.q).normalized();
    state_->sensor=corrected*rel;
    map_from_odom_=state_->sensor*before.inverse()*map_from_odom_;
  }
  V3 gyro=rate/n;
  if(survey){
    // At the scan time use exactly the angular sample whose arm velocity
    // predict() subtracts. A 200 ms average lags a rocking chassis.
    const auto it=std::lower_bound(imu_.begin(),imu_.end(),t,
        [](const Imu& m,double ts){return m.t<ts;});
    if(it==imu_.end() || it->t-t>.010) return;
    gyro=it->omega;
  }
  const V3 v=*measured+corrected.q*(rel.q*gyro).cross(rel.p);
  registration.velocity_step+=(v-state_->velocity).head<2>();
  state_->velocity=v;
  ++slow_updates;
  if(stacked) ++stacked_updates;
}

std::optional<Motion> Estimator::correct(double t,const Cloud& raw){
  if(!std::isfinite(t) || t<=lastScan() || t<imuStamp()-.40) return {};
  // The online map may only be revised after a successful fresh
  // correction. Never let it change under a historical search. There
  // is no wait here or on the command, encoder or IMU paths.
  if(!collectReview()){
    ++busy_fresh;streak_=0;reason="WAIT_GAP_CHECK";return {};
  }
  const auto joint=sample(t);
  if(!joint) return {};
  // A delayed cloud may arrive after the IMU resumes but its exposure can
  // precede the first restored sample. It has no continuous IMU interval.
  if(t>imuStamp() || t<gyro_break_){
    if((t-imuStamp()>.06 || t<gyro_break_) && previous_) {
      streak_=0;
      reason=observeDuringHold(t,raw,*joint)?"LIDAR_HOLD":"IMU_GAP";
    }
    return {};
  }
  Registration registration;
  Cloud selected;
  if(!previous_ && matcher_.coarse()) calibrateAtRest(t,*joint,raw);
  const bool bridging=state_ && gyro_break_>state_->t;
  const bool observed=bridging && observeDuringHold(t,raw,*joint);
  if(bridging && lidar_hint_ && t-lidar_hint_->t<=.31){
    if(!observed || lidar_hint_->confirmed<2) {
      streak_=0;reason="LIDAR_HOLD";return {};
    }
    const auto& hint=*lidar_hint_;
    // Bootstrap velocity from scanner displacements, including the turret
    // lever arm. Require the normal three-exposure confirmation from here.
    state_=InertialState{t,hint.sensor,hint.velocity};
    match=acquisition.best;
    map_from_odom_=hint.base;
    streak_=0;
    lidar_hint_.reset();
  } else if(previous_ && gyro_break_>previous_t_ && (!state_ || bridging)){
    if(bridging) reset(false);
    if(t<next_search_ || !recoverGap(t,raw,*joint)) return {};
  } else if(!state_) {
    // Acquisition is deliberately throttled and can be suspended while
    // the yaw link accelerates. Keep the lidar watchdog independent:
    // a synchronized exposure sustains a sweep, never a pose fix.
    if(!previous_ && side_ && raw.size()>=64)
      last_start_scan_=std::max(last_start_scan_,t);
    if(manual_anchor_>=0. && raw.size()>=400) station_scan_=std::max(station_scan_,t);
    if(t<next_search_) return {};
    bool sweep=!previous_ && std::abs(joint->dyaw)>=.45;
    auto level=sweep?sweepGravity(t,*joint):gravity(t,joint->yaw);
    if(!level && !previous_ && !sweep){
      level=sweepGravity(t,*joint);
      sweep=level.has_value();
    }
    if(!previous_ && side_ && !sweep){
      if(auto rest=restGravity(t,*joint,raw,level)) level=rest;
    }
    std::optional<Q> propagated;
    // The old position is not evidence of field side after a long loss.
    // Use the heading propagated from the last verified match instead.
    std::optional<HeadingWindow> heading;
    auto near=previous_;
    if(previous_){
      const double age=t-previous_t_;
      if(age>1.4) near.reset();
      if(auto gyro=accumulated(t); gyro && gyro_break_<=previous_t_ && age<=60.) {
        const Q base=gyro_reference_*(*gyro)*mount(joint->yaw).q.conjugate();
        heading=HeadingWindow{yaw(base),.105+.009*age};
        if(!level && age>1.4){
          // Translational integration has a finite history. A continuous
          // gyro can still disambiguate the two field halves after that
          // history expires, including during externally sustained motion.
          propagated=gyro_reference_*(*gyro);
          level=rz(-yaw(base))*base;
        }
      }
      if(!near && !heading){ reason="UNOBSERVABLE_SIDE";return {}; }
    }
    if(!level){reason="WAIT_STATIONARY";return {};}
    if(!previous_ && (*level*V3::UnitZ()).z()<=.996)
      first_obscured_=last_obscured_=-1.;
    Reach reach;
    bool anchored=false;
    if(near && heading && !propagated && manual_anchor_>=0. && manual_anchor_==previous_t_ &&
       gyro_break_<=previous_t_ && t-previous_t_<=1.30 && t>previous_t_+.05 &&
       std::abs(joint->dyaw)<.12){
      const auto last=sample(previous_t_);
      const auto gyro=accumulated(t);
      if(last && gyro){
        const Q relative=near->q.conjugate()*gyro_reference_*(*gyro)*mount(joint->yaw).q.conjugate();
        if(sameStation(reference_scan_,mount(last->yaw),sampleScan(raw,.065,1700),
                       mount(joint->yaw),relative)){
          // This bounds the domain, not the answer. Still solve against
          // the map and demand a corroborating fresh exposure below.
          reach.radius=.14;
          heading->tolerance=std::min(.04,heading->tolerance);
          ++anchored_searches;
          anchored=true;
        }
      }
    }
    if(!anchored) anchored_candidate_.reset();
    ++acquisitions;
    acquisition=matcher_.acquire(raw,joint->yaw,*level,cuda_,previous_?0:side_,near,heading,reach);
    next_search_=t+(propagated?.26:(sweep && side_?.16:.65));
    if(!acquisition.confident() || (anchored &&
        (acquisition.best.quality<.64 || acquisition.best.inliers<.72 ||
         acquisition.best.weak_direction<.018)) || (propagated &&
        (acquisition.best.pose.q.angularDistance(*propagated)>.095 ||
         acquisition.best.weak_direction<.012 || acquisition.best.inliers<.68))){
      // A second exposure with fewer end-face returns can agree with
      // the first while failing to separate a nearby rival. It cannot
      // confirm anything. Allow another independent global search within
      // the original short window, without extending it or seeding ICP.
      if(!previous_ && side_ && boot_candidate_ && !acquisition.symmetric &&
         !acquisition.underconstrained && acquisition.best.valid() &&
         acquisition.best.quality>acquisition.alternative+.015 &&
         t-boot_candidate_->t<.30){
        const BootFix observation{t,acquisition.best.pose*mount(joint->yaw).inverse()};
        if(observation.corroborates(*boot_candidate_)){
          next_search_=t+.05;
          reason="VERIFY_BOOT";
          return {};
        }
      }
      boot_candidate_.reset();
      // A close, well-observed tie can change as the next scan fills
      // in other bearings. Re-run the entire search, without preserving
      // a candidate or lowering the separation needed for a fix.
      if(acquisition.closeRivals()){
        if(manual_anchor_>=0. && heading && gyro_break_<=manual_anchor_ &&
           raw.size()>=400 && !acquisition.symmetric) ++station_rivals_;
        if(!previous_ && side_) next_search_=std::min(next_search_,t+.16);
        // After a stop a continuous gyro often leaves only two nearby
        // positions along a wall. Look for a distinguishing surface on
        // the next fresh exposure while heading search remains narrow.
        // Do not do this on a moving, gyro-only tilt estimate.
        if(previous_ && heading && !propagated && heading->tolerance<=.20)
          next_search_=std::min(next_search_,t+.08);
      }
      if(!previous_ && side_ && raw.size()>=64 && !acquisition.symmetric &&
         (*level*V3::UnitZ()).z()>.996){
        if(first_obscured_<0.) first_obscured_=t;
        last_obscured_=t;
      }
      reason="AMBIGUOUS";
      return {};
    }
    match=acquisition.best;
    if(anchored){
      const BootFix fix{t,match.pose*mount(joint->yaw).inverse()};
      const bool confirmed=anchored_candidate_ && fix.corroborates(*anchored_candidate_);
      anchored_candidate_=fix;
      if(!confirmed){
        next_search_=t+.05;
        reason="VERIFY_STATION";
        return {};
      }
      ++anchored_fixes;
    }
    anchored_candidate_.reset();
    if(!previous_){
      const BootFix fix{t,match.pose*mount(joint->yaw).inverse()};
      const bool confirmed=boot_candidate_ && fix.corroborates(*boot_candidate_);
      if(!confirmed){
        boot_candidate_=fix;
        next_search_=t+.05;
        reason="VERIFY_BOOT";
        return {};
      }
      boot_candidate_.reset();
      rest_scan_.reset();
    }
    V3 velocity=V3::Zero();
    if(sweep){
      const auto rel=mount(joint->yaw);
      velocity=(match.pose.q*rel.q.conjugate())*(joint->dyaw*V3::UnitZ()).cross(rel.p);
    }
    if(propagated){
      // Two independently confirmed absolute observations must imply
      // plausible scanner motion before the usual three-scan trust test.
      const auto prev=distant_candidate_;
      distant_candidate_=InertialState{t,match.pose,V3::Zero()};
      next_search_=t+.05;
      if(!prev || t-prev->t<.05 || t-prev->t>.24 ||
         (match.pose.p-prev->sensor.p).norm()>.05+4.1*(t-prev->t)){
        reason="VERIFY_MOTION";
        return {};
      }
      velocity=(match.pose.p-prev->sensor.p)/(t-prev->t);
    }
    distant_candidate_.reset();
    manual_anchor_=-1.;
    state_=InertialState{t,match.pose,velocity};
    map_from_odom_=match.pose*mount(joint->yaw).inverse();
  } else {
    // An intact inertial buffer can still seed a scan after a lidar outage.
    // The 360 ms control watchdog remains unchanged. Reconfirm from three
    // independent exposures before allowing any new motion.
    if(misses_>=3 && t<next_search_) return {};
    auto prior=integrate(t,9.75);
    if(!prior) {
      const bool expired=t-state_->t>9.75 && gyro_break_<=state_->t;
      reset(false);reason=expired?"INERTIAL_HISTORY_EXPIRED":"IMU_GAP";return {};
    }
    selected=sampleScan(raw,.065,1700);
    match=matcher_.align(selected,prior->sensor);
    const double dt=t-state_->t;
    if(dt>=.36) streak_=0;
    V3 delta=match.pose.p-prior->sensor.p;
    innovation=delta.norm();
    bool recaptured=false;
    if(dt>1.0 && (!match.valid() || innovation>.09 || match.inliers<.76 || dt>=2.35)){
      // After a long outage an apparently small ICP update can be a local
      // minimum. Search around the propagated pose using inertial tilt.
      // Avoid the boot-side constraint after crossing the field centre.
      const Pose base=prior->sensor*mount(joint->yaw).inverse();
      const Q level=rz(-base.heading())*base.q;
      ++acquisitions;
      std::optional<Pose> near;
      if(dt<2.35) near=base;
      acquisition=matcher_.acquire(raw,joint->yaw,level,cuda_,0,near,
                                    HeadingWindow{base.heading(),.105+.009*dt});
      if(acquisition.confident() &&
         prior->sensor.q.angularDistance(acquisition.best.pose.q)<.095 &&
         (acquisition.best.pose.p-prior->sensor.p).norm()<.16*dt+.05+.012*dt*dt){
        match=acquisition.best;recaptured=true;
        delta=match.pose.p-prior->sensor.p;
        innovation=delta.norm();
      } else {
        // A short section of repeated wall geometry can remain ambiguous
        // for several scans. Keep the same inertial anchor while available,
        // with trust revoked, and cap the cost of further broad searches.
        ++rejected;
        if(++misses_>=3) next_search_=t+.26;
        reason="RECOVERY_AMBIGUOUS";
        return {};
      }
    }
    if(!match.valid() || (!recaptured && innovation>.16) ||
       prior->sensor.q.angularDistance(match.pose.q)>.095){
      ++rejected;
      streak_=0;
      if(++misses_>=3) reset(false);
      reason="REJECT_SCAN";
      return {};
    }
    V3 dv=std::min(3.,(recaptured?.85:.27)/std::max(dt,.06))*delta;
    double position_gain=recaptured?1.:.76;
    if(matcher_.coarse() && !recaptured && dt>=.05 && dt<.16 &&
       state_->t==previous_t_ && reference_scan_.size()>=400){
      // A displaced wall should slowly move map -> odom, never repeatedly
      // accelerate odom -> base. Constrain the latter using the previous
      // scan, before allowing the drawing to adjust the global position.
      const auto local=registerPair(reference_scan_,state_->sensor,selected,prior->sensor);
      const V3 correction=local.pose.p-prior->sensor.p;
      if(local.pairs>=220 && local.support>.25 && local.planar>.020 &&
         local.residual<.027 && correction.norm()<.060 &&
         local.pose.q.angularDistance(prior->sensor.q)<.015){
        dv=.12*dv+(.48/dt)*correction;
        position_gain=.38;
        ++relative_updates;
      }
    }
    if(!recaptured && dt<.16 && gyro_break_<=state_->t){
      registration.from=state_->t;
      registration.predicted=(prior->sensor*mount(joint->yaw).inverse()).xy();
      registration.velocity_step=dv.head<2>();
    }
    state_=prior;
    state_->sensor.p+=position_gain*delta;
    state_->sensor.q=prior->sensor.q.slerp(.38,match.pose.q).normalized();
    state_->velocity+=dv;
    // Keep map corrections on the parent edge. Local odometry carries only
    // inertial motion plus the velocity update for the next integration step.
    map_from_odom_=state_->sensor*prior->sensor.inverse()*map_from_odom_;
  }
  if(matcher_.coarse() && previous_ && gyro_break_>previous_t_){
    if(selected.empty()) selected=sampleScan(raw,.065,1700);
    correctAxes(selected);
  }
  if(matcher_.coarse() || field_stops_) correctLowSpeed(selected,*joint,registration);
  misses_=0; ++corrections; ++streak_;
  if(streak_>=3) {
    lidar_hint_.reset();
    calibration_view_.reset();
    if(auto gyro=accumulated(t)) {
      if(delayed_.count()) delayed_={};
      if(coast_.count()) coast_={};
      if(continuity_.count()) continuity_={};
      previous_=state_->sensor*mount(joint->yaw).inverse();
      previous_t_=t;
      gyro_reference_=(state_->sensor.q*gyro->conjugate()).normalized();
      reference_scan_=std::move(selected);
    }
  }
  reason=streak_>=3?"TRACKING":"VERIFYING";
  auto corrected=predict(t);
  if(corrected) corrected->registration=registration;
  return corrected;
}
}  // namespace sentry
