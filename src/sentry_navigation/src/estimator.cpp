#include "sentry/estimator.hpp"

namespace sentry {
void Estimator::push(const Imu& m){
  if(!std::isfinite(m.t) || m.t<=imuStamp() || !m.acc.allFinite() || !m.omega.allFinite()) return;
  Q q=Q::Identity();
  const double dt=m.t-imuStamp();
  if(imu_.empty() || dt>.032) {
    gyro_break_=m.t;
    streak_=0;
  }
  else q=(imu_.back().accumulated*expQ(.5*dt*(m.omega+imu_.back().omega))).normalized();
  imu_.push_back({m,q});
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
  if(m.t-jointStamp()>=.06) streak_=0;
  joints_.push_back(m);
  while(joints_.size()>3000 || joints_.front().t<m.t-2.8) joints_.pop_front();
}
void Estimator::reset(bool forget){
  lidar_hint_.reset();
  distant_candidate_.reset();
  boot_candidate_.reset();
  rest_scan_.reset();
  first_obscured_=last_obscured_=last_start_scan_=-1.;
  if(forget) {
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
    if(b.t-a.t>.032) return {};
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

bool Estimator::recoverGap(double t,const Cloud& raw,const Joints& joint){
  const auto& old=*previous_;
  const double age=t-previous_t_;
  const auto reach=Reach::afterLoss(age);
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
  const bool reliable=acquisition.confident() && candidate.quality>.53 &&
                      candidate.inliers>.68 && candidate.weak_direction>.013;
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

std::optional<Motion> Estimator::correct(double t,const Cloud& raw){
  if(!std::isfinite(t) || t<=lastScan() || t<imuStamp()-.40) return {};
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
    ++acquisitions;
    acquisition=matcher_.acquire(raw,joint->yaw,*level,cuda_,previous_?0:side_,near,heading);
    next_search_=t+(propagated?.26:(sweep && side_?.16:.65));
    if(!acquisition.confident() || (propagated &&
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
      if(!previous_ && side_ && !acquisition.symmetric && !acquisition.underconstrained &&
         acquisition.best.valid() && acquisition.best.quality>.8 && acquisition.alternative>.8)
        next_search_=std::min(next_search_,t+.16);
      if(!previous_ && side_ && raw.size()>=64 && !acquisition.symmetric &&
         (*level*V3::UnitZ()).z()>.996){
        if(first_obscured_<0.) first_obscured_=t;
        last_obscured_=t;
      }
      reason="AMBIGUOUS";
      return {};
    }
    match=acquisition.best;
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
    const V3 dv=std::min(3.,(recaptured?.85:.27)/std::max(dt,.06))*delta;
    if(!recaptured && dt<.16 && gyro_break_<=state_->t){
      registration.from=state_->t;
      registration.predicted=(prior->sensor*mount(joint->yaw).inverse()).xy();
      registration.velocity_step=dv.head<2>();
    }
    state_=prior;
    state_->sensor.p+=(recaptured?1.:.76)*delta;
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
  misses_=0; ++corrections; ++streak_;
  if(streak_>=3) {
    lidar_hint_.reset();
    if(auto gyro=accumulated(t)) {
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
