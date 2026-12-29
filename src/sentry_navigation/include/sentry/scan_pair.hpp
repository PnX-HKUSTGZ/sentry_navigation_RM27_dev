#pragma once
#include "sentry/common.hpp"

namespace sentry {
// A scan pair can veto boot motion or check an IMU gap. It cannot
// resolve absolute position or independently confer localization trust.
struct PairMatch {
  Pose pose;
  double support=0.,residual=1.,planar=0.;
  int pairs=0;
  bool valid() const {
    return pairs>=80 && support>.16 && residual<.034;
  }
  // A rapid adjustment of roll/pitch needs both non-degenerate overlap
  // with the last scan and agreement with the new map observation.
  // This test only retains a search window, never authorizes motion.
  bool supportsTransition(const Pose& absolute,double dt,double angle) const {
    const double rotation=pose.q.angularDistance(absolute.q);
    const double offset=(pose.p-absolute.p).norm();
    // Large full scans can still contain hundreds of constrained pairs
    // when a turn brings new geometry into view. For less overlap insist
    // on both a larger absolute sample and a much closer map fit.
    const bool overlap=support>.45 ||
        (pairs>=500 && support>.30 && rotation<.010 && offset<.020);
    return dt>=.05 && dt<=.23 && angle<=std::min(.40,.05+3.2*dt) &&
           valid() && overlap && planar>.035 && residual<.016 &&
           rotation<.025 && offset<.045;
  }
};

PairMatch registerPair(const Cloud& last,const Pose& reference,
                       const Cloud& scan,const Pose& initial);
// Orientation modulo 90 degrees, in the vicinity of a map registration.
// Neither this cue nor a scan pair can choose the global field half.
struct AxisFit {
  int vertical=0,inliers=0,tiles=0;
  double error=0.,span=0.;
  bool supported() const {
    return inliers>=32 && inliers>=.35*vertical && tiles>=8 && span>1.8;
  }
};
AxisFit wallAxes(const Cloud& scan,const Q& rotation);
} // namespace sentry
