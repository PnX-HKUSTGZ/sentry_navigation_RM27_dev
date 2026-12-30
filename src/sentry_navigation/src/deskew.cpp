#include "sentry/deskew.hpp"

namespace sentry {

bool ImuCalibration::valid() const {
  return (scale==1. || scale==9.81) && std::abs(clock_offset)<=.1 &&
      std::abs(imu_in_laser.q.norm()-1.)<1.e-7 && imu_in_laser.p.norm()<=.5 &&
      gyro_bias.norm()<1. && acc_bias.norm()<5.;
}

ImuAdapter::ImuAdapter(const ImuCalibration& cfg):cfg_(cfg) {
  if(!cfg_.valid()) throw std::invalid_argument("invalid IMU calibration");
}

std::optional<Imu> ImuAdapter::convert(const Imu& raw){
  const Pose& extrinsic=cfg_.imu_in_laser;
  Imu out{raw.t+cfg_.clock_offset,extrinsic.q*(raw.omega-cfg_.gyro_bias),
          extrinsic.q*(cfg_.scale*raw.acc-cfg_.acc_bias)};
  if(!std::isfinite(out.t) || !(out.omega.norm()<60.) || !(out.acc.norm()<500.) ||
     (previous_ && out.t<=previous_->t)) return {};
  if(!extrinsic.p.isZero()){
    // Shift specific force back from the IMU to the laser. A missing
    // tangential term after a stream break must not enter the integrator.
    const double dt=previous_ ? out.t-previous_->t : 0.;
    if(!previous_ || dt>maxImuGap){
      previous_=out;
      ++warmups_;
      return {};
    }
    if(dt<1.e-5) return {};
    const V3 alpha=(out.omega-previous_->omega)/dt;
    out.acc-=alpha.cross(extrinsic.p)+out.omega.cross(out.omega.cross(extrinsic.p));
    if(!(out.acc.norm()<500.)) return {};
  }
  previous_=out;
  return out;
}

namespace {
struct Knot {
  double dt;
  Eigen::Matrix3f r;
  Eigen::Vector3f p;
};
}

bool deskew(TimedScan& scan,std::span<const Imu> samples,
            const std::optional<InertialState>& prediction){
  if(scan.points.empty() || !std::isfinite(scan.start) ||
     !(scan.duration>=0. && scan.duration<=maxExposure)) return false;
  if(!scan.rolling()) return scan.offsets.empty();
  const double start=scan.start,end=scan.end();
  if(!(end>start) || scan.offsets.size()!=scan.points.size() || samples.size()<2 ||
     samples.front().t>start || samples.back().t<end) return false;
  for(size_t i=0;i<samples.size();++i){
    const auto& m=samples[i];
    if(!std::isfinite(m.t) || (i && m.t<=samples[i-1].t) ||
       !(m.omega.norm()<60. && m.acc.norm()<500.)) return false;
  }
  for(float dt:scan.offsets)
    if(!(dt>=0.f && dt<=scan.duration+1.e-7)) return false;
  if(prediction && (!(std::abs(prediction->t-end)<=1.e-6) || !prediction->velocity.allFinite() ||
                    !(std::abs(prediction->sensor.q.norm()-1.)<1.e-6))) return false;

  // Integrate backwards in end-of-scan laser axes. Absolute map position
  // cancels. The rotating head's angular motion is already in the gyro.
  const Q end_from_map=prediction ? prediction->sensor.q.conjugate() : Q::Identity();
  const V3 gravity=end_from_map*V3(0.,0.,9.81);
  V3 velocity=prediction ? end_from_map*prediction->velocity : V3::Zero();
  const auto arm=mount(0.);
  const V3 lever=arm.q.conjugate()*arm.p;
  Pose relative;
  std::vector<Knot> knots;
  knots.reserve(samples.size()+1);
  knots.push_back({scan.duration,Eigen::Matrix3f::Identity(),Eigen::Vector3f::Zero()});
  double cursor=end;
  for(size_t i=samples.size()-1;i>0 && cursor>start;--i){
    const Imu& a=samples[i-1];
    const Imu& b=samples[i];
    if(a.t>=cursor) continue;
    const double gap=b.t-a.t;
    if(gap>maxImuGap || b.t<cursor) return false;
    // Bound the chord error even when individual IMU packets are lost.
    // At 10 m, 0.020 rad between knots costs at most 0.5 mm in range.
    const double left=std::max(a.t,start),right=cursor;
    const double rate_limit=std::max(a.omega.norm(),b.omega.norm());
    const int parts=std::max(1,int(std::ceil((right-left)*std::max(1./.0051,rate_limit/.020))));
    for(int j=1;j<=parts;++j){
      const double t=j==parts?left:right+(left-right)*(double(j)/parts),dt=t-cursor;
      const double f0=(cursor-a.t)/gap,f1=(t-a.t)/gap;
      const V3 rate=a.omega+.5*(f0+f1)*(b.omega-a.omega);
      const Q q=(relative.q*expQ(dt*rate)).normalized();
      if(prediction){
        const V3 a0=relative.q*(a.acc+f0*(b.acc-a.acc));
        const V3 a1=q*(a.acc+f1*(b.acc-a.acc));
        const V3 dv=dt*(.5*(a0+a1)-gravity);
        relative.p+=dt*(velocity+.5*dv);
        velocity+=dv;
      }else{
        // No map velocity at boot. Rotation about a fixed base still moves
        // a head-mounted lidar. Do not assume the scanner centre is fixed.
        relative.p=q*lever-lever;
      }
      relative.q=q;
      if(!q.coeffs().allFinite() || !relative.p.allFinite()) return false;
      knots.push_back({t-start,q.toRotationMatrix().cast<float>(),relative.p.cast<float>()});
      cursor=t;
    }
  }
  if(cursor!=start || knots.size()<2) return false;
  std::reverse(knots.begin(),knots.end());
  size_t k=1;
  for(size_t i=0;i<scan.points.size();++i){
    const double dt=scan.offsets[i];
    if(dt<knots[k-1].dt) k=1;  // packet order is not guaranteed
    while(k+1<knots.size() && dt>knots[k].dt) ++k;
    const auto& a=knots[k-1];
    const auto& b=knots[k];
    const float f=std::clamp(float((dt-a.dt)/(b.dt-a.dt)),0.f,1.f);
    // Linear interpolation of transformed returns between adjacent IMU
    // samples, avoiding per-return trigonometry.
    auto& point=scan.points[i];
    const Eigen::Vector3f p=a.r*point+a.p;
    const Eigen::Vector3f q=b.r*point+b.p;
    point=p+f*(q-p);
  }
  return true;
}
} // namespace sentry
