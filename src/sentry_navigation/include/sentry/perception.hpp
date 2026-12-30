#pragma once
#include "sentry/estimator.hpp"
#include <array>
#include <unordered_map>
#include "sentry/planner.hpp"

namespace sentry {
struct Aperture {
  double t=0,offset=0,gap=0,clearance=0;
  int left=0,right=0,roof=0;
  double relative_t=-1,relative=0,rate=0,spacing=0,paired_t=-1;
  int sides=0;
  // Velocity error relative to the wall. Never correct the global pose
  // or infer an unseen face from this short sequence of displacements.
  double projected=0.,rate_error=0.,trim=0.;
  int intervals=0,face=0;
  void compare(const Aperture& old,const Motion& motion,const Gate& gate);
  double drift(double now) const {
    return intervals>=2 && t==relative_t && now>=t && now-t<.24?rate_error:0.;
  }
  bool recent(double now) const {return sides>0 && now-relative_t<.38 && now>=relative_t-.02;}
  bool jambs() const {return left>=5 && right>=5 && gap>=.63 && gap<1.05;}
};
class Tracker {
 public:
  void match(std::vector<Track>& detections,double t,bool remember_motion=false);
  const std::vector<Track>& tracks() const { return tracks_; }
  void clear(){tracks_.clear();}
 private:
  std::vector<Track> tracks_;
  int serial_=0;
};
class OccupancyHistory {
 public:
  void observe(const World& world,const Cloud& raw,const Motion& motion,
               const std::vector<Track>& tracks);
  void append(double t,std::vector<Track>& active) const;
  void clear(){areas_.clear();}
 private:
  struct Area {
    Track body;
    V2 closing=V2::Zero();
    double cleared_at=-1.;
    double lifetime() const {return body.hits<4?3.:body.lifetime();}
  };
  std::vector<Area> areas_;
};
// Keep separate, equally weighted evidence from each opening. This
// history must not turn a single observed wall into a measured pair.
class JambWidths {
 public:
  void observe(const Aperture& a);
  double estimate() const;
 private:
  std::array<float,48> pairs_{};
  int next_=0,count_=0;
  double last_=-1.;
};
class Perception {
 public:
  explicit Perception(const World& w,bool field_returns=false)
      :world_(w),apertures_(w.gates.size()),widths_(w.gates.size()),field_returns_(field_returns){
    observed_.fill(-1.);
  }
  void observe(const Cloud& raw,const Motion& motion);
  // Foreground remains an obstacle while stationary as well as while moving.
  std::vector<Track> active(double t) const;
  // Planning additionally protects last-seen footprints. They are not
  // detections and must never enter survey or track-quality metrics.
  std::vector<Track> obstacles(double t) const {
    auto result=active(t);
    occupied_.append(t,result);
    return result;
  }
  const std::vector<Track>& detections() const {return detections_;}
  const Aperture& opening(int gate) const {return apertures_.at(gate);}
  void clear();
  double blindTime(const V2& direction,double now) const;
  double departureAge(const V2& direction,double now) const;
  size_t returns=0,isolated=0;
  int sparse_checks=0;
  int beam_returns=0;
  std::array<double,3> foreground_shape{};
  double stamp=-1;
 private:
  const World& world_;
  std::vector<Aperture> apertures_;
  std::vector<JambWidths> widths_;
  double spanTrim(int i,const Aperture& a) const;
  Tracker tracker_;
  OccupancyHistory occupied_;
  std::vector<Track> detections_;
  std::vector<V3> isolated_last_;
  bool field_returns_=false;
  std::vector<V2> pending_;
  Cloud sparse_prior_;
  Pose sparse_pose_;
  // Short-term, map-fixed patches of tall structures missing from the prior.
  struct Patch {
    Track obstacle;
    V2 low, high;
  };
  std::unordered_map<int,Patch> patches_;
  std::array<double,72> observed_{};
  void measure(const Cloud& points,int i,const Motion& m);
};
}  // namespace sentry
