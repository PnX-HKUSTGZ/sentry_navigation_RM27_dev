#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace sentry {
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
using Cloud = std::vector<Eigen::Vector3f>;
using Path = std::filesystem::path;
using Clock = std::chrono::steady_clock;
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kHalfWidth = .312176;    // enclosing square at zero yaw, metres
inline constexpr double kRadius = .3791;         // enclosing circle at arbitrary yaw
inline constexpr double kFolded = .240;
inline constexpr double kUpright = .383;
inline constexpr double kAxle = .081;
// Symmetry envelope for the frozen chassis including the rotating head.
// Each pair bounds max(|x|,|y|) + t*min(|x|,|y|) with 2 mm of radial pad.
// This maximum is convex in t, so a chord between knots is an upper bound.
// tools/nav envelope checks every knot against all nine collision meshes.
inline constexpr std::array<std::array<double,2>,6> kSupportKnots{{
  {0.,kHalfWidth},{.13,kHalfWidth+.13*.108},{.30,.3634},
  {.50,.4091},{.67,.4510},{1.,.5363}
}};
inline double axialSupport(double angle) {
  const double c=std::abs(std::cos(angle)),s=std::abs(std::sin(angle));
  const double a=std::max(c,s),b=std::min(c,s);
  const double t=b/a;
  for(size_t i=1;i<kSupportKnots.size();++i){
    const auto [end,hi]=kSupportKnots[i];
    if(t>end) continue;
    const auto [begin,lo]=kSupportKnots[i-1];
    return std::min(kRadius,a*std::lerp(lo,hi,(t-begin)/(end-begin)));
  }
  return kRadius;
}
inline double elapsed(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now()-start).count();
}
inline double wrap(double a) { return std::remainder(a, 2*kPi); }
inline double yaw(const Q& q) {
  const V3 d = q * V3::UnitX();
  return std::atan2(d.y(), d.x());
}
inline Q rz(double a) { return Q(Eigen::AngleAxisd(a, V3::UnitZ())); }
inline Q expQ(const V3& v) {
  double a = v.norm();
  return a > 1e-10 ? Q(Eigen::AngleAxisd(a,v/a)) : Q::Identity();
}
inline V2 normal(const V2& d) { return {-d.y(),d.x()}; }
inline V2 bounded(const V2& v,double lim) {
  return v*(lim / std::max({lim, v.norm(), 1e-10}));
}
struct Pose {
  V3 p = V3::Zero();
  Q q = Q::Identity();
  V2 xy() const { return p.head<2>(); }
  double heading() const { return yaw(q); }
  V3 operator*(const V3& v) const {return p+q*v;}
  Pose operator*(const Pose& b) const {return {p+q*b.p,q*b.q};}
  Pose inverse() const {const auto i=q.conjugate(); return {i*(-p),i};}
};
// IMU and scanner share the yaw turret mount, not the moving roll link.
inline Pose mount(double joint) {
  const Q r=rz(joint);
  return {r*V3(0,.126,.130), r*Q(Eigen::AngleAxisd(-kPi/6,V3::UnitX()))};
}
template <class T>
std::vector<T> readBinary(const Path& path, size_t n) {
  static_assert(std::is_trivially_copyable_v<T>);
  std::ifstream input(path,std::ios::binary|std::ios::ate);
  if(!input || input.tellg()!=static_cast<std::streamoff>(n*sizeof(T)))
    throw std::runtime_error("invalid file size: "+path.string());
  std::vector<T> items(n);
  if(!input.seekg(0).read(reinterpret_cast<char*>(items.data()),n*sizeof(T)))
    throw std::runtime_error("short read: "+path.string());
  return items;
}
}  // namespace sentry
