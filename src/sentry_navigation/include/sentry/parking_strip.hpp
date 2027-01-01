#pragma once
#include "sentry/planner.hpp"
#include <array>

namespace sentry {
// Preserve the two observed ends along the normal of a parked face
// when only the near strip remains in the scan. A clipped strip can
// support withdrawal but cannot qualify a parking box, a map edit or
// a new track. All three scans must share an actual transverse edge.
class ParkingStrip {
 public:
  struct Closing {double speed=0.,advance=0.;};
  Closing observe(const Track& o,const V2& axis,double wall,const V2& anchor);
  double faceAdvance(double t) const {
    return t>=advance_stamp_ && t-advance_stamp_<.15?advance_:0.;
  }
 private:
  struct Sample {
    double t=-1.,front=0.,back=0.,left=0.,right=0.;
    int count=0;
    double measured=0.;
  } first_,last_;
  std::array<Sample,5> history_{};
  FaceMotion motion_;
  double advance_stamp_=-1.,advance_=0.;
  Closing onset(const Track&,const Sample&,const V2& axis,const V2& anchor);
};

// When the far side disappears on a straight approach, observe the
// near edge from a sequence of different ranges. It may corroborate
// the parked shape only for the independent final standstill check.
class ApproachFace {
 public:
  void observe(const ParkedApproach&,const Track&,const V2& p,double t);
  bool matches(const ParkedApproach&,const Track&,const V2& p) const;
 private:
  int id_=0,axis_=-1,sign_=0,views_=0;
  double first_=-1.,last_=-1.,start_=0.,previous_=0.;
  Track::Bounds reference_{};
};

// Facing a parked vehicle squarely can hide its entire far side.
// Confirm a stationary, centred near face only after coming to rest.
// Never used for a lateral exit, a motion command or a clearance mask.
class HeadOnDwell {
 public:
  bool stationary(const ParkedApproach&,const Track&,const V2& p,double brake,double t,
                  const ApproachFace* history=nullptr);
  bool ready(const ParkedApproach&,const std::vector<Track>&,const V2& p,double brake,
             double t,const ApproachFace& history);
 private:
  double first_=-1.,last_=-1.;
  int id_=0,axis_=-1,sign_=0,views_=0;
  Track::Bounds reference_{};
};
} // namespace sentry
