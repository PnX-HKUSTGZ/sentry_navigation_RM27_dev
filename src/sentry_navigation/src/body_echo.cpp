#include "sentry/body_echo.hpp"

namespace sentry {
namespace {
const V3 pivot(.005862518,.015803345,.087848857);
const Pose lidar=mount(0.);
const Pose from_yaw=lidar.inverse();
}

BodyEcho::BodyEcho(double yaw,double roll):
  base_from_yaw_(rz(yaw).toRotationMatrix()),
  roll_from_yaw_(Eigen::AngleAxisd(roll,V3::UnitX()).toRotationMatrix()){}

Echo BodyEcho::identify(const Eigen::Vector3f& point,double pad) const{
  if(point.squaredNorm()>.61f*.61f) return Echo::outside;
  const V3 p=lidar*point.cast<double>();
  // The clearance under a crossbeam can be just a few centimetres.
  // Do not extend the vertical bounds by the full horizontal noise pad.
  const double up=std::min(pad,.006);
  if(p.z()>=.003-pad && p.z()<=.161+up &&
     p.x()>=-.224-pad && p.x()<=.077+pad && p.y()>=-.222-pad && p.y()<=.160+pad)
    return Echo::yaw;
  const V3 r=roll_from_yaw_*(p-pivot);
  if(r.x()>=.027-pad && r.x()<=.276+pad && r.y()>=-.215-pad && r.y()<=.086+pad &&
     std::abs(r.z())<=.064+up) return Echo::roll;
  if(p.z()<-.081-pad || p.z()>.142+up) return Echo::outside;
  const V3 b=base_from_yaw_*p;
  const double x=std::abs(b.x()),y=std::abs(b.y());
  // The four wheels do not form a disk. A disk would also mask a real
  // wall at the side of a narrow opening when the body is aligned.
  if(std::max(x,y)>.299+pad || x+y>.535+1.415*pad ||
     x*x+y*y>(kRadius+pad)*(kRadius+pad)) return Echo::outside;
  return Echo::chassis;
}

V3 BodyEcho::carry(const V3& p,Echo link,const BodyEcho& target) const{
  if(link==Echo::chassis)
    return from_yaw*(target.base_from_yaw_.transpose()*base_from_yaw_*(lidar*p));
  if(link==Echo::roll)
    return from_yaw*(pivot+target.roll_from_yaw_.transpose()*roll_from_yaw_*((lidar*p)-pivot));
  return p;
}
} // namespace sentry
