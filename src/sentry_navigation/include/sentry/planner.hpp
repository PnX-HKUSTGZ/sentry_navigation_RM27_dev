#pragma once
#include "sentry/world.hpp"
#include <cstdint>
#include <functional>

namespace sentry {
// Tile centre and displacement are relative to the chassis start position.
bool wheelContact(const V2& tile,double resolution,const V2& step,double yaw);

struct Track {
  int id=0, hits=0;
  V2 p=V2::Zero(), v=V2::Zero();
  double radius=.35, stamp=0,first=0;
  V2 position(double t) const { return p+v*std::clamp(t-stamp,0.,1.45); }
  // Confirmed stationary objects can be outside the low part of the tilted
  // scanner for over a second during a revolution.
  bool surface() const {return id<0;}
  double lifetime() const {
    if(unseen) return 4.2;
    if(surface()) return hits>=5 && stamp-first>=.35?3.2:(hits>=2?.75:.26);
    if(parked()) return 2.1;
    return hits>=5 && v.squaredNorm()<(hits>=8?.03:.01)?1.65:(hits>=3?.80:.29);
  }
  V2 last_measurement=V2::Zero(),last_step=V2::Zero();
  double step_dt=0.,last_extent=0.;
  V2 anchor=V2::Zero();
  double anchor_radius=0.,anchor_time=0.;
  V2 first_center=V2::Zero();
  int quiet=0,departing=0;
  bool parked() const { return quiet>=4; }
  // Map-aligned extents are accumulated only while a track is quiet.
  // Do not derive a new footprint from one clipped view of a moving car.
  struct Bounds {
    V2 low=V2::Zero(),high=V2::Zero();
    int observations=0;
  };
  Bounds box{};
  bool unseen=false;  // last observed footprint only, never an extrapolated detection
  V2 observed_span=V2::Zero();
  double span_stamp=-1.;
  int span_count=0;
  bool shapeKnown() const {
    return parked() && !departing && box.observations>=3 && v.isZero() && !surface();
  }
  // A departure indication disables the full parked box. If a long
  // visible edge subsequently agrees with the old box, only that side
  // of the fallback disk can be constrained. Other sides stay unknown.
  struct Face {
    Bounds prior{};
    double lost=-1.,last=-1.,limit=0.;
    int axis=0,sign=0,frames=0;
    void observe(const Bounds& view,double t);
  } face{};
  bool confirmedFace(double t) const {
    return face.frames>=5 && !unseen && !surface() && parked() && !departing &&
        v.isZero() && t>=face.last && t-face.last<=1.55;
  }
  double faceSeparation(const V2& point) const {
    return face.sign*point[face.axis]-face.limit-.070;
  }
  double separation(const V2& point,double t) const {
    const double disk=(point-position(t)).norm()-radius;
    if(confirmedFace(t)) return std::max(disk,faceSeparation(point));
    if(!shapeKnown()) return disk;
    const V2 gap=(box.low-point).cwiseMax(point-box.high).cwiseMax(0.);
    return std::max(disk,gap.norm()-.070);
  }
  bool crossesStop(const V2& from,const V2& velocity,const V2& command,double t) const;
  void correct(const V2& center,double extent,double t);
  bool correctFragment(const Bounds& face,double extent,double t);
  void observeBounds(const Bounds& view);
};
inline constexpr double kGradeWeight=8.;  // equivalent seconds per metre of elevation change

struct Passage {
  int gate=-1;
  V2 entry=V2::Zero(),exit=V2::Zero();
  double spacing=0.,travel_time=0.;
  std::vector<double> limits;
  // An open, diagonal gap uses a fixed upright orientation. It is never
  // an alternative way through a reserved low gate.
  double margin=0.;
  bool upright() const {return gate<0;}
  double departure_delay=0.;
  double duration(double handshake) const {
    return travel_time+(upright()?0.:handshake+departure_delay);
  }
  // Extra search cost for traversing a grade, distinct from execution
  // time. A protected link can descend and rise even with level landings.
  double grade_cost=0.;
  // Fraction of the additional detour penalty to waive when the
  // crossing itself supplies an elevation change needed by the goal.
  double requiredGrade(double start_z,double entry_z,double exit_z,double goal_z) const;
  double cost(double handshake,double boost=0.) const {
    return duration(handshake)+grade_cost+boost*grade_cost;
  }
  V2 dir() const {return (exit-entry).normalized();}
  double heading() const {
    const auto d=dir();
    // Face the scanner's low (+Y) sector along an open gap.
    return wrap(std::atan2(d.y(),d.x())-(upright()?kPi/2:0.));
  }
  // Refer to the exit so a restaged approach outside the walls does not
  // shift the speed profile relative to a ramp.
  double speed(double remaining) const;
  double command(double remaining,double measured,bool feedback) const;
};
struct Waypoint {
  V2 p;
  double s,speed;
};
struct Plan {
  std::vector<Waypoint> points;
  std::optional<Passage> crossing;
  // Ordinary waypoints begin/end at these pivots when the parked
  // heading fits a corner that the axial travel footprint cannot enter.
  std::optional<V2> departure,approach;
  struct Lane {
    V2 axis;
    double length;
    bool incoming;
    double bearing() const {return std::atan2(-axis.x(),axis.y());}
  };
  std::optional<Lane> lane;
  double estimate=0;
  int expanded=0;
  std::string error;
  // A temporary approach stops short of a moving vehicle's path. It
  // never replaces the requested goal or admits a passage.
  bool yielding=false;
  bool valid() const {return !points.empty();}
};
struct PlannerConfig {
  double speed=2.95, slope_speed=2.38, approach_speed=1.05;
  double gate_speed=1.28, level_gate_speed=1.72, handshake_cost=4.4, braking=4.8;
  double spin_rate=2.4;
  bool shortest=false, sweep=true, axis_fallback=false;
  bool gate_profile=true;
  bool prefer_level=true;  // disabled only in the offline paired route audit
};
class Planner {
 public:
  Planner(const World& world,PlannerConfig cfg);
  void refresh();
  // elapsed_s is time already spent on this goal, including a previous
  // crossing. t remains the absolute stamp used for moving obstacles.
  Plan plan(const V2& from,const V2& to,const std::vector<Track>& tracks,double t,
            int avoid_gate=-1,double start_yaw=0.,double goal_yaw=0.,double elapsed_s=0.);
  bool standable(int i) const {return i>=0 && i<int(cost_.size()) && cost_[i]>0;}
  bool standable(const V2& p) const {return standable(world_.cell(p));}
  bool poseClear(const V2& p,double heading) const {
    return std::isfinite(heading) && fits(p,atHeading(heading));
  }
  bool spinClear(const V2& p) const {return fits(p,turning);}
  bool pivotClear(const V2& p) const;
  bool tightPivot(const V2& p,double pad=.008) const;
  std::optional<V2> exitPivot(const V2& p,const V2& nominal,const V2& lateral,
                              double heading,double actual) const;
  std::optional<V2> terminal(const V2& requested,double yaw) const;
  bool segment(const V2& a,const V2& b) const;
  bool fixedHeading(const V2& a,const V2& b,double yaw) const;
  bool brakeClear(const V2& p,const V2& drift,double yaw,double error,double rate,
                  const V2& support=V2::Zero()) const;
  bool spinSegment(const V2& a,const V2& b) const;
  bool laneCapture(const V2& from,const V2& to,double error,double rate) const;
  std::optional<V2> bayLanding(const V2& p) const;
  bool needsDock(const V2& p,double yaw) const;
  bool dockingPose(const V2& p,double yaw) const;
  bool dockClear(const V2& from,const V2& to,double yaw) const;
  std::optional<V2> dockGuide(const V2& pivot,const V2& from,const V2& to,
                              double yaw,double measured) const;
  std::optional<V2> bayStep(const V2& from,const V2& to,double yaw) const;
  bool viewShift(const V2& from,const V2& to,double yaw) const;
  V2 escape(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t) const;
  V2 yieldVelocity(const V2& from,const V2& previous,const std::vector<Track>& tracks,double t,
                   const std::function<bool(const V2&)>& allowed={}) const;
  std::optional<V2> turningPoint(const V2& from,const V2& goal,
                                 double initial_yaw,double final_yaw) const;
  std::optional<V2> cornerPivot(const V2& from,const V2& goal,
                                double initial_yaw,double final_yaw) const;
  std::optional<V2> dockPivot(const V2& point,double yaw) const;
  const std::vector<Passage>& links() const {return links_;}
  double uprightMargin(const V2& entry,const V2& exit) const;
  double speed(int i) const {return standable(i)?speed_[i]:0;}
 private:
  const World& world_;
  PlannerConfig cfg_;
  std::vector<Passage> links_;
  std::vector<float> speed_,cost_,dist_,extra_;
  std::vector<float> grade_;
  float grade_boost_=0.;
  float walkCost(int i) const {return cost_[i]+grade_boost_*grade_[i];}
  std::vector<int> parent_,portal_,jump_;
  std::vector<int> region_,entrances_;
  int regions_=0;
  std::vector<int> rank_;
  std::vector<std::vector<std::int32_t>> walks_;
  void cacheWalks();
  template<bool live,class F> void neighbours(int i,F visit) const;
  void addDiagonalLinks();
  std::optional<V2> gapLanding(const V2& p) const;
  V2 gapStop(const V2& request,const V2& pivot,double yaw) const;
  double dockMargin(const V2& a,const V2& b,double yaw,bool dynamic,double wheel_pad=0.) const;
  bool dynamic_cost_=false;
  // Only grid cells whose interior may be less safe than their centre
  // need narrow-phase checks. The flat list is rebuilt with the terrain.
  std::vector<int> boundary_,features_;
  // The chassis lies inside both support boxes (map axes and diagonals)
  // and a disk. A sum bound of 1 m is inactive for the entire disk.
  struct Footprint { double extent,sum; };
  static constexpr Footprint turning{kRadius+.009,1.},axial{kHalfWidth+.001,1.};
  static Footprint atHeading(double yaw){
    return {axialSupport(yaw)+.001,std::sqrt(2.)*(axialSupport(yaw+kPi/4)+.001)};
  }
  bool chordClear(int i,const V2& a,const V2& b,Footprint body,bool departing=false) const;
  void obstacles(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t);
  std::optional<V2> yieldPoint(const std::vector<Waypoint>& path,
                               const std::vector<Track>& tracks,double t) const;
  bool fits(const V2& p,Footprint body) const;
  bool open(int i) const {return standable(i) && extra_[i]>=0;}
  int connect(const V2& p,bool start) const;
  double lineCost(const V2& a,const V2& b,Footprint body=axial,bool departing=false) const;
  std::optional<std::vector<V2>> levelLane(const V2& a,const V2& b,double cost,bool incoming) const;
  std::vector<Waypoint> smooth(const std::vector<V2>& raw,bool staging=false,
                               std::optional<Plan::Lane>* lane=nullptr) const;
};
}  // namespace sentry
