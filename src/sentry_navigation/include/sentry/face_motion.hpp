#pragma once
#include "sentry/common.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace sentry {
// Sample the visible face in fixed map coordinates so the same strips
// can be compared as the sensor sweeps across a parked vehicle.
struct FaceProfile {
  static constexpr int columns=22;
  static constexpr double pitch=.040;
  int axis=-1,sign=0,first=0;
  std::uint32_t valid=0;
  std::array<float,columns> distance{};
  // Robust location of a densely sampled side, including thin views.
  // This is independent of the full-width parked departure test.
  float plane=std::numeric_limits<float>::quiet_NaN();
  // Lateral edge inside a single isolated return, if independently
  // supported. This is velocity evidence, never a replacement outline.
  std::array<float,2> inside{std::numeric_limits<float>::quiet_NaN(),
                             std::numeric_limits<float>::quiet_NaN()};
  static FaceProfile measure(std::span<const V2> points,const V2& ego);
};

// A coherent advance is only a reason to check an escape. This
// history cannot shrink an obstacle, approve motion or renew a track.
class FaceMotion {
 public:
  double advance(const FaceProfile& face,const V2& normal,double stamp);
 private:
  double last_=-1.;
  std::array<FaceProfile,4> history_{};
};
} // namespace sentry
