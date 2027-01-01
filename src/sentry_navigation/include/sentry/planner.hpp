#pragma once
#include "sentry/world.hpp"
#include "sentry/face_motion.hpp"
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
  Bounds box{},measured{};
  Bounds strip{};  // uncensored extrema and hit count for the parking monitor
  Bounds previous_strip{};  // preceding unsplit exposure while stopped
  FaceProfile profile{};    // current measured depths for early withdrawal only
  // Two successive full exposures, separate from the union used to
  // reserve a parked footprint. Inferred corners never provide motion.
  struct Edges {
    Bounds older{},previous{};
    double begin=-1.,end=-1.;
    V2 update(const Bounds& sample,const Bounds& history,double t);
  } edges{};
  bool unseen=false;  // last observed footprint only, never an extrapolated detection
  // A controller-only projection of a confirmed closing parked face.
  // No synthetic scan displacement or new observation time is attached.
  bool closing_face=false;
  static constexpr double closing_horizon=.62;
  V2 observed_span=V2::Zero();
  double span_stamp=-1.;
  int span_count=0;
  int split_axis=-1; // ambiguous centroid along a scan partition
  // Two recent displacements can indicate a departure before velocity
  // convergence. A tentative displacement may only request braking.
  V2 brake_hint=V2::Zero();
  V2 inbound=V2::Zero();  // last coherent motion, for short reversals only
  double moving_stamp=-1.;
  // A stop permits a short move along the shoulder only. A broad,
  // stable outline still cannot rule out a delayed reversal.
  static constexpr double max_return=1.13,return_time=2.15;
  bool observedStop(double t) const {
    if(id<=0 || unseen || !shapeKnown() || moving_stamp<0. || t<stamp || t-stamp>.18 ||
       stamp-moving_stamp<1.08 || measured.observations<6 || box.observations<6 ||
       edges.end!=stamp || !edges.older.observations || !edges.previous.observations ||
       edges.end-edges.begin<.055 || edges.end-edges.begin>.15 ||
       !brake_hint.isZero() || last_step.norm()>.050 ||
       (last_measurement-p).norm()>.060) return false;
    const V2 change=(edges.previous.high-edges.older.high).cwiseAbs().cwiseMax(
                     (edges.previous.low-edges.older.low).cwiseAbs());
    return change.maxCoeff()<.055;
  }
  static constexpr double return_release=2.4;
  double returnSpeed() const {return std::clamp(1.25*inbound.norm(),.83,1.32);}
  // A speed estimate can converge to zero while an observed vehicle
  // pauses before reversing. Only the last coherent inbound motion sets
  // the direction of this short reservation. Count the entire blind
  // interval against its age; a new glimpse cannot restart its clock.
  V2 returnSweep(double t) const {
    if(id<=0 || hits<4 || unseen || moving_stamp<0. || moving_stamp>stamp ||
       t<stamp || t-stamp>lifetime() || t-moving_stamp>return_time ||
       inbound.squaredNorm()<.38*.38 || v.dot(inbound)>.55*inbound.squaredNorm())
      return V2::Zero();
    const double extent=std::min({max_return,(.90+t-stamp)*returnSpeed(),
                                  (return_time+moving_stamp-t)*return_release});
    return -std::max(0.,extent)*inbound.normalized();
  }
  // The observed reversal interval is the minimum of an increasing
  // blind travel distance and a falling time budget. Their intersection
  // (or the present time) bounds the entire remaining interval, even
  // without another exposure. Do not extrapolate beyond a new motion.
  double remainingReturn(double t) const {
    if(returnSweep(t).isZero()) return 0.;
    const double peak=returnSpeed();
    const double present=(.90+t-stamp)*peak;
    const double residual=(return_time+moving_stamp-t)*return_release;
    const double peak_at=std::max(0.,(residual-present)/(peak+return_release));
    return std::min({max_return,present+peak_at*peak,residual});
  }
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
  bool crossesStop(const V2& from,const V2& velocity,const V2& command,double t,
                   double delay=0.) const;
  void correct(const V2& center,double extent,double t);
  bool correctFragment(const Bounds& face,double extent,double t);
  void observeBounds(const Bounds& view,const Bounds* returns=nullptr);
};
inline constexpr double kGradeWeight=8.;  // equivalent seconds per metre of elevation change

struct Passage {
  int gate=-1;
  V2 entry=V2::Zero(),exit=V2::Zero();
  double spacing=0.,travel_time=0.;
  std::vector<double> limits;
  // Length of the verified run-out after the rear axle has left
  // the protected part of a shallow downhill passage.
  double level_runout=0.;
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
  double climb_sine=0.;  // wheelbase-scale uphill pitch, zero if unverified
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
  double recover(double remaining,double measured,double requested,double delay) const;
};
struct Waypoint {
  V2 p;
  double s,speed;
};
// A single measured stationary face can constrain a short translation at
// a known yaw. The normal planner still needs space for a full revolution.
struct ParkedApproach {
  int id=0,axis=0,sign=0;
  V2 pivot=V2::Zero();
  static constexpr double yaw_limit=.040;
  // Keep an extra 35 mrad of swept hull in the translation and brake
  // prediction, even when the measured heading is on the desired axis.
  static constexpr double swept_yaw=.075;
  // The requested centre must fit at rest. Every actual and predicted
  // position additionally needs the rolling clearance, even during SETTLE.
  static constexpr double stopped=.032,rolling=.045;
  static bool aligned(double yaw,double rate=0.){
    return std::abs(std::remainder(yaw,kPi/2))+.16*std::abs(rate)<=yaw_limit;
  }
  double margin(const Track& o,const V2& p,double t) const;
  double goalMargin(const Track& o,const V2& goal,double t) const;
  bool stationaryHold(const std::vector<Track>& tracks,double t) const;
};

// Endpoints seen on one track along a lane with a measured reversal.
// Used for a short route preference, never clearance or prediction.
struct ReversingLane {
  V2 a,b;
  double stamp;
  bool separates(const V2& from,const V2& goal,double t) const;
};
struct Plan {
  std::vector<Waypoint> points;
  std::optional<Passage> crossing;
  // Ordinary waypoints begin/end at these pivots when the parked
  // heading fits a corner that the axial travel footprint cannot enter.
  std::optional<V2> departure,approach;
  std::optional<ParkedApproach> parked;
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
  bool yielding=false,bypassing=false,around_lane=false;
  // True only if the relaxed static graph, including every portal,
  // cannot connect the actual start and goal cells.
  bool disconnected=false;
  bool valid() const {return !points.empty();}
  int firstGate() const {return crossing?crossing->gate:-1;}
  V2 bearing(const V2& p,size_t cursor=0) const;
};

// One goal, across DRIVE, WAIT and passage handshakes. No entry grants clearance.
struct RouteMemory {
  struct Visit {
    int gate,count;
    V2 direction;
    double time;
  };
  std::vector<Visit> visits;
  double best=-1.,improved=-1.,last_turn=-1.;
  int turns=0;
  void crossed(const Passage& link,double t);
  double reverseCost(const Passage& link,double t) const;
  void observe(double cost,double t);
  void turned(double t);
};

struct RouteDecision {
  int old_gate=-1,candidate=-1,reference=-1,tracks=0;
  double old_cost=-1.,live=-1.,base=-1.,idle=0.,penalty=0.,budget=0.;
  double remaining=-1.,conflict=0.;
  int blocker=0;
  bool reversal=false;
  const char* reason="live";
};
struct PlannerConfig {
  double speed=2.95, slope_speed=2.38, approach_speed=1.05;
  double gate_speed=1.28, level_gate_speed=1.72, handshake_cost=4.4, braking=4.8;
  double spin_rate=2.4;
  bool shortest=false, sweep=true, axis_fallback=false;
  bool gate_profile=true;
  bool prefer_level=true;  // disabled only in the offline paired route audit
  double drive_delay=0.;
  double landing_limit=0.;  // optional speed ceiling across a steep downhill break
  bool field_grade=false;
  bool fixed_fold=false;
};
class Planner {
 public:
  Planner(const World& world,PlannerConfig cfg);
  void refresh();
  // elapsed_s is time already spent on this goal, including a previous
  // crossing. t remains the absolute stamp used for moving obstacles.
  Plan plan(const V2& from,const V2& to,const std::vector<Track>& tracks,double t,
            int avoid_gate=-1,double start_yaw=0.,double goal_yaw=0.,double elapsed_s=0.,
            const ReversingLane* lane=nullptr);
  // Compare a fresh full route with waiting or a live-checked partial approach.
  void stabilize(Plan& next,const Plan* previous,size_t cursor,RouteMemory& memory,
                 RouteDecision& decision,const V2& p,const V2& goal,
                 const std::vector<Track>& tracks,double t,int avoid,int excluded,
                 double yaw,double goal_yaw,double elapsed);
  Plan crossingStep(const V2& p,const V2& end,const V2& goal,
                    const std::vector<Track>& tracks,double t);
  Plan busyApproach(const V2& p,const V2& goal,const std::vector<Track>& tracks,double t,
                    int avoid,double yaw,double target_yaw,double elapsed);
  // Read-only snapshots for the optional RViz diagnostics.
  const auto& baseCosts() const {return cost_;}
  const auto& obstacleCosts() const {return extra_;}
  double openCost() const {return cfg_.shortest?1.:1./cfg_.speed;}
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
  bool backoffSweep(const V2& p,const V2& v,const V2& command) const;
  bool laneCapture(const V2& from,const V2& to,double error,double rate) const;
  bool liftChord(const V2& from,const V2& to,double yaw,double rate,const V2& velocity) const;
  std::optional<V2> bayLanding(const V2& p) const;
  bool needsDock(const V2& p,double yaw) const;
  bool dockingPose(const V2& p,double yaw) const;
  bool dockClear(const V2& from,const V2& to,double yaw) const;
  std::optional<ParkedApproach> beside(const V2& goal,double yaw,
                                      const std::vector<Track>& tracks,double t) const;
  V2 besideAim(const ParkedApproach& face,const V2& goal,
               const std::vector<Track>& tracks,double t) const;
  bool besideClear(const ParkedApproach& face,const V2& from,const V2& goal,
                   const std::vector<Track>& tracks,double t) const;
  std::optional<V2> dockGuide(const V2& pivot,const V2& from,const V2& to,
                              double yaw,double measured) const;
  std::optional<V2> bayStep(const V2& from,const V2& to,double yaw) const;
  bool viewShift(const V2& from,const V2& to,double yaw) const;
  V2 escape(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t,
            const std::function<bool(const V2&)>& allowed={},double speed=.42,
            const V2& velocity=V2::Zero()) const;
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
  void obstacles(const V2& from,const V2& goal,const std::vector<Track>& tracks,double t,
                 std::optional<V2> mission=std::nullopt);
  Plan search(const V2& from,const V2& to,const std::vector<Track>& tracks,double t,
              int avoid_gate,double start_yaw,double goal_yaw,double elapsed_s);
  std::optional<V2> yieldPoint(const std::vector<Waypoint>& path,
                               const std::vector<Track>& tracks,double t) const;
  bool fits(const V2& p,Footprint body) const;
  bool open(int i) const {return standable(i) && extra_[i]>=0;}
  int connect(const V2& p,bool start) const;
  enum class Layer {live,terrain};
  double lineCost(const V2& a,const V2& b,Footprint body=axial,bool departing=false,
                  Layer layer=Layer::live) const;
  std::optional<std::vector<V2>> levelLane(const V2& a,const V2& b,double cost,bool incoming) const;
  std::vector<Waypoint> smooth(const std::vector<V2>& raw,bool staging=false,
                               std::optional<Plan::Lane>* lane=nullptr) const;
};
}  // namespace sentry
