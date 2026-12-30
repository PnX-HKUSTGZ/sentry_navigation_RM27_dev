#pragma once
#include <array>
#include "sentry/correlation.hpp"

namespace sentry {
struct Match {
  Pose pose;
  double inliers=0,quality=0,rmse=1,weak_direction=0;
  int matches=0;
  bool valid() const {return matches>=75 && inliers>.45 && quality>.36 && rmse<.065;}
};
struct RaySupport {
  int sectors=0, rays=0, conflicts=0, conflict_sectors=0;
  double ratio() const {return double(conflicts)/std::max(1,rays);}
  bool occluded() const {return conflicts>=18 && conflict_sectors>=3 && ratio()>.20;}
  // Each sector contains at least three returns. Even with observations
  // on bin boundaries, five 10-degree sectors span at least 30 degrees.
  bool bearingDiversity() const {return sectors>=5;}
  // With less than half a revolution of returns, repeated wall patterns
  // need stronger separation from the runner-up.
  double separation() const {return .035+.0045*std::max(0,18-sectors);}
};
struct FaceSupport {
  int nearby=0,accurate=0,tiles=0,sectors=0;
  bool dominates(const FaceSupport& other) const {
    return accurate>=20 && 3*accurate>=2*nearby && tiles>=6 && sectors>=3 &&
           accurate>3*other.accurate && tiles>=other.tiles+3;
  }
};
struct SearchResult {
  Match best;
  double alternative=0,search_ms=0,refine_ms=0;
  RaySupport support;
  double separation=.035;
  bool symmetric=false;
  double horizontal_support=0.,axis_error=0.,axis_shift=0.;
  int wall_tiles=0;
  double mirror_travel_m=0.;
  bool distinct_faces=false;
  bool underconstrained=false;
  int hypotheses=0;
  std::string backend, reason;
  bool confident() const {
    return !symmetric && !underconstrained && best.valid() && best.inliers>.55 && best.quality>.45 &&
           (best.quality>alternative+separation || distinct_faces);
  }
  // Only a scheduling hint. Never accept a pose by repeatedly seeing a tie.
  bool closeRivals() const {
    return !symmetric && !underconstrained && best.valid() && best.quality>.8 &&
           alternative>.8 && !confident();
  }
};
struct HorizontalSupport {
  double observations=0.,axis_shift=0.,after_omission=0.;
  bool inconsistent=false;
  static HorizontalSupport fromGeometry(const Eigen::Matrix3d& h,int points,
                                        std::optional<double> yaw_error,double resolution);
};
Cloud sampleScan(const Cloud& scan, double resolution, int limit);
struct HeadingWindow {
  double yaw, tolerance;
  bool includes(double angle) const { return std::abs(wrap(angle-yaw))<=tolerance; }
};
// Bound the *set* of feasible poses following a simultaneous sensor gap.
// An unobserved interval does not imply that the robot remained stationary.
struct Reach {
  double radius=2.;
  bool reject_twin=false;
  bool sections=false;
  V2 last_checked=V2::Zero();
  double last_radius=-1.;
  static Reach afterLoss(double elapsed,bool sections=false) {
    return {.14+3.65*elapsed,true,sections};
  }
  bool possibleFromCheck(const V2& position) const {
    return last_radius<0. || (last_checked-position).norm()<=last_radius;
  }
  bool admitsTwin(const V2& centre,const Pose& origin,const Pose& candidate,
                  const HeadingWindow& cone) const {
    const V2 alternative=2.*centre-candidate.xy();
    // Include the registration error and uncertainty in the drawing's
    // symmetry centre. Never use the unequal survey densities as a cue.
    return reject_twin && possibleFromCheck(alternative) &&
           (origin.xy()-alternative).norm()<=radius+.22 &&
           std::abs(wrap(candidate.heading()+kPi-cone.yaw))<=cone.tolerance+.08;
  }
};

// Conservative travel bounds on a sealed map. A moving robot has no
// persistent influence on this graph. Unconnected or missing cells provide
// no lower bound and cannot resolve an ambiguity.
class TravelBounds {
 public:
  void prepare(const World& w,const V2& origin);
  double lower(const World& w,const V2& position) const;
  double sectionLower(const World& w,const V2& start,const V2& end,double budget) const;
 private:
  int start_=-1;
  std::vector<int> steps_;
};
class Localizer {
 public:
  explicit Localizer(const World& world,bool warm_cuda=false):world_(world){
    // The driver and PTX loader can take longer than one sensor period.
    // Initialize before subscribing, while the simulator is booting.
    // Survey corrections change traversability, never the fixed
    // registration volume. Upload it once while waiting for sensors.
    if(warm_cuda) gpu_=std::make_unique<Correlation>(true,&world_.volume);
  }
  std::string backend() const {return gpu_?gpu_->backend:"cpu";}
  std::string fallback() const {return gpu_?gpu_->reason:"";}
  bool coarse() const {return world_.mode=="coarse";}
  Match align(const Cloud& scan,const Pose& start,bool global=false,double heading_weight=0.) const;
  RaySupport visibility(const Cloud& scan,const Pose& sensor) const;
  FaceSupport faces(const Cloud& scan,const Pose& sensor,const V3& direction) const;
  bool separatedFaces(const Cloud& scan,const Pose& best,const Pose& other,const V3& axis) const;
  Match tiltSeed(const Cloud& scan,const Pose& predicted,double joint) const;
  // Only a side-of-field prior at cold start. A continuous gyro interval
  // permits a later full-field search with a bounded heading window.
  SearchResult acquire(const Cloud& raw,double joint,const Q& level,bool cuda,int side,
                       const std::optional<Pose>& previous={},
                       const std::optional<HeadingWindow>& heading={}, Reach reach={},
                       bool audit_scores=false) const;
  // Calibrated IMU-frame clouds (Point-LIO) already include the driver's
  // roll compensation. Do not apply the simulation turret mount again.
  SearchResult acquireMounted(const Cloud& raw,const Pose& base_to_sensor,double base_height,
                              const Q& level,bool cuda,int side,
                              const std::optional<Pose>& previous={},
                              const std::optional<HeadingWindow>& heading={}, Reach reach={},
                              bool audit_scores=false) const;
  V2 fieldCentre() const {return world_.origin+.5*world_.res*V2(world_.w,world_.h);}
 private:
  bool distinctGeometry(const Cloud& scan,const Pose& best,const Pose& other) const;
  HorizontalSupport horizontalSupport(const Cloud& scan,const Pose& pose,
                                      std::optional<double> yaw_error) const;
  const World& world_;
  // A localizer runs on one executor thread. Retain device state across
  // repeated offline trials, without creating a driver context on the CPU.
  mutable std::unique_ptr<Correlation> gpu_;
  mutable TravelBounds gap_bounds_;
};
}  // namespace sentry
