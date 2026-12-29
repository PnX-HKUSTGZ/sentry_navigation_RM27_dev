#include "sentry/navigator.hpp"
#include "sentry/survey.hpp"
#include "sentry/online_map.hpp"
#include "sentry/journal.hpp"
#include <csignal>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace sentry {
namespace {
using Json=nlohmann::json;
using Action=nav2_msgs::action::NavigateToPose;
using Handle=rclcpp_action::ServerGoalHandle<Action>;
using CloudMsg=sensor_msgs::msg::PointCloud2;
using ImuMsg=sensor_msgs::msg::Imu;
using JointMsg=sensor_msgs::msg::JointState;
using Twist=geometry_msgs::msg::Twist;
using String=std_msgs::msg::String;
using Switch=std_srvs::srv::SetBool;
using Trigger=std_srvs::srv::Trigger;
using TF=tf2_msgs::msg::TFMessage;
using Odom=nav_msgs::msg::Odometry;
double timestamp(const std_msgs::msg::Header& h){return rclcpp::Time(h.stamp).seconds();}
auto timeMsg(double t){return static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(int64_t(std::llround(t*1.e9)),RCL_ROS_TIME));}
V3 vectorOf(const geometry_msgs::msg::Vector3& v){return {v.x,v.y,v.z};}
void assign(auto& p,const V3& v){p.x=v.x();p.y=v.y();p.z=v.z();}
void assign(geometry_msgs::msg::Quaternion& q,const Q& r){q.x=r.x();q.y=r.y();q.z=r.z();q.w=r.w();}
void assign(geometry_msgs::msg::Pose& m,const Pose& p){assign(m.position,p.p);assign(m.orientation,p.q);}
void broadcast(TF& tf,double t,const char* frame,const char* child,const Pose& p){
  auto& m=tf.transforms.emplace_back();
  m.header.stamp=timeMsg(t); m.header.frame_id=frame; m.child_frame_id=child;
  assign(m.transform.translation,p.p); assign(m.transform.rotation,p.q);
}
void publishJson(const rclcpp::Publisher<String>::SharedPtr& pub,const Json& data){
  String msg; msg.data=data.dump(); pub->publish(msg);
}
std::optional<Goal> goalOf(const Action::Goal& goal){
  if(goal.pose.header.frame_id!="map" || !goal.behavior_tree.empty()) return {};
  const auto& p=goal.pose.pose.position;
  const auto& q=goal.pose.pose.orientation;
  Q rot(q.w,q.x,q.y,q.z);
  if(!std::isfinite(p.x+p.y+p.z+rot.norm()) || std::abs(rot.norm()-1.)>.01) return {};
  return Goal{{p.x,p.y},yaw(rot.normalized())};
}
Cloud decode(const CloudMsg& m){
  Cloud out;
  if(m.header.frame_id!="left_mid360" || m.is_bigendian || m.point_step<12 || m.height!=1 ||
     m.width>360*192 || uint64_t(m.width)*m.point_step>m.data.size()) return out;
  int valid=0;
  for(const auto& f:m.fields){
    if(f.datatype==sensor_msgs::msg::PointField::FLOAT32 && f.count==1) {
      if(f.name=="x" && f.offset==0) valid|=1;
      if(f.name=="y" && f.offset==4) valid|=2;
      if(f.name=="z" && f.offset==8) valid|=4;
    }
  }
  if(valid!=7) return out;
  out.reserve(m.width);
  for(size_t i=0;i<m.width;++i){
    Eigen::Vector3f p;
    std::memcpy(p.data(),m.data.data()+i*m.point_step,12);
    if(p.allFinite() && p.squaredNorm()>.145f*.145f && p.squaredNorm()<32*32) out.push_back(p);
  }
  return out;
}
}  // namespace

class NavigationNode final : public rclcpp::Node {
 public:
  NavigationNode():Node("sentry_navigation"),
    world_(declare_parameter<std::string>("terrain","")),
    estimator_(world_,declare_parameter("cuda_search",false),declare_parameter<int>("team_side",-1)),scene_(world_),
    navigator_(world_,configuration()),survey_(declare_parameter<std::string>("survey_directory","")),
    journal_(declare_parameter<std::string>("sensor_journal",""),declare_parameter("dense_journal",false),
             declare_parameter("stop_journal",false),declare_parameter("view_journal",false)){
    if(!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("simulation clock required");
    if(survey_.active()) online_.emplace(world_);
    auto sensor=rclcpp::SensorDataQoS();
    imu_=create_subscription<ImuMsg>("/livox/imu",sensor.keep_last(160),[this](const ImuMsg& m){
      if(m.header.frame_id=="imu_link" && validStamp(timestamp(m.header))){
        const Imu imu{timestamp(m.header),vectorOf(m.angular_velocity),vectorOf(m.linear_acceleration)};
        journal_.write(imu);
        estimator_.push(imu);
      }
    });
    joint_=create_subscription<JointMsg>("/joint_states",sensor.keep_last(400),
        [this](const JointMsg& m){joints(m);});
    scan_=create_subscription<CloudMsg>("/velodyne_points",rclcpp::QoS(1).reliable(),
        [this](const CloudMsg& m){cloud(m);});
    gimbal_=create_subscription<String>("/sim/gimbal/state",1,[this](const String& m){
      auto j=Json::parse(m.data,nullptr,false);
      if(j.is_object() && j["connected"].is_boolean() && j["want_upright"].is_boolean() &&
         j["spinning"].is_boolean()){
        g_.connected=j["connected"];g_.want_upright=j["want_upright"];g_.spinning=j["spinning"];
        g_stamp_=now().seconds();
      }
    });
    spin_=create_client<Switch>("/sim/gimbal/set_spin");
    upright_=create_client<Switch>("/sim/gimbal/set_upright");
    cmd_=create_publisher<Twist>("/cmd_vel",1);
    tf_=create_publisher<TF>("/tf",100);
    odom_=create_publisher<Odom>("/odometry",10);
    if(declare_parameter("share_estimate",false))
      team_pub_=create_publisher<Odom>("sentry/team_motion",1);
    auto peers=declare_parameter<std::vector<std::string>>("peer_namespaces",std::vector<std::string>{});
    peer_tracks_.resize(peers.size());
    for(size_t i=0;i<peers.size();++i){
      const std::string topic=peers[i]+"/sentry/team_motion";
      peer_subs_.push_back(create_subscription<Odom>(topic,1,[this,i](const Odom& m){
        if(m.header.frame_id!="map" || m.child_frame_id!="base_footprint") return;
        const auto& q=m.pose.pose.orientation;
        const Q rot(q.w,q.x,q.y,q.z);
        const auto& p=m.pose.pose.position;
        const V3 v=rot*vectorOf(m.twist.twist.linear);
        const double t=timestamp(m.header);
        if(!std::isfinite(p.x+p.y+rot.norm()) || std::abs(rot.norm()-1.)>.01 ||
           !v.allFinite() || v.norm()>4. || !validStamp(t)) return;
        auto& peer=peer_tracks_[i];
        if(peer.hits && t<=peer.stamp) return;
        peer.id=1000000+int(i);peer.hits=5;peer.stamp=t;
        peer.p={p.x,p.y};peer.v=v.head<2>();peer.radius=.43;
      }));
    }
    status_=create_publisher<String>("/sentry/status",10);
    path_=create_publisher<nav_msgs::msg::Path>("/sentry/path",1);
    save_=create_service<Trigger>("/sentry/save_map",[this](const Trigger::Request::SharedPtr,
                                                          Trigger::Response::SharedPtr r){
      // Closing a survey has no actuator side effects. A stopped, aborted
      // passage must preserve its partial observations and folded interlock.
      if(active_) {r->message="busy";return;}
      r->success=survey_.finish();
      r->message=survey_.state()+" "+std::to_string(survey_.frames())+" keyframes";
    });
    relocalize_=create_service<Trigger>("/sentry/relocalize",[this](const Trigger::Request::SharedPtr,
                                                                 Trigger::Response::SharedPtr r){
      if(active_ || navigator_.committed()) {r->message="busy";return;}
      // After leaving the start zone the boot-side prior is no longer valid.
      // Retain the last trusted pose for manual recovery in either half.
      halt();navigator_.cancel();scene_.clear();estimator_.reset(false);r->success=true;
    });
    const bool rolling=declare_parameter("rolling_goals",false);
    action_=rclcpp_action::create_server<Action>(this,"/navigate_to_pose",
      [this](const rclcpp_action::GoalUUID&,std::shared_ptr<const Action::Goal> goal){
        if(!goalOf(*goal) || !estimator_.trusted(now().seconds())) return rclcpp_action::GoalResponse::REJECT;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<Handle> handle){
        if(active_!=handle) return rclcpp_action::CancelResponse::REJECT;
        halt();navigator_.cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this,rolling](std::shared_ptr<Handle> handle){
        const auto goal=*goalOf(*handle->get_goal());
        const auto start=now().seconds();
        const bool advance=rolling && active_ && !active_->is_canceling() &&
                           navigator_.advance(goal,start);
        if(active_){
          if(!advance){halt();navigator_.cancel();}
          finish(false,"SUPERSEDED");
        }
        active_=std::move(handle); goal_start_=start;
        if(!advance && !navigator_.accept(goal,start)) finish(false,"INVALID_GOAL");
      });
    timer_=rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(.02),[this]{tick();});
    watchdog_=create_wall_timer(std::chrono::milliseconds(100),[this]{
      const double gap=elapsed(last_tick_);
      if(gap>.4 && (active_ || navigator_.parking())){
        halt();navigator_.hold();
        // Keep sending zero while the clock is stopped. Count a single
        // interruption until a controller tick actually runs again.
        if(!watchdog_active_){
          watchdog_active_=true;
          ++watchdog_stops_;
          RCLCPP_WARN(get_logger(),"t=%.3f wall watchdog stopped motion after %.0f ms",
                      now().seconds(),1000.*gap);
        }
      }
    });
    if(!estimator_.fallback().empty())
      RCLCPP_WARN(get_logger(),"CUDA unavailable, using CPU: %s",estimator_.fallback().c_str());
    RCLCPP_INFO(get_logger(),"search=%s | %s | %d x %d | %zu passages",
                estimator_.backend().c_str(),world_.mode.c_str(),world_.w,world_.h,world_.gates.size());
  }
  void stop(){
    // Resolve the action while its server and the ROS context still exist.
    halt();
    navigator_.cancel();
    finish(false,"SHUTDOWN");
  }
 private:
  PlannerConfig configuration(){
    PlannerConfig cfg;
    cfg.speed=declare_parameter("max_speed",cfg.speed);
    cfg.slope_speed=declare_parameter("slope_speed",cfg.slope_speed);
    cfg.gate_speed=declare_parameter("gate_speed",cfg.gate_speed);
    cfg.level_gate_speed=declare_parameter("level_gate_speed",cfg.level_gate_speed);
    cfg.gate_profile=declare_parameter("gate_speed_profile",cfg.gate_profile);
    cfg.sweep=declare_parameter("sweep",true);
    declare_parameter("open_start_zone",false);
    cfg.spin_rate=declare_parameter("chassis_spin_rate",cfg.spin_rate);
    cfg.axis_fallback=declare_parameter("allow_axis_fallback",false);
    cfg.shortest=declare_parameter("shortest_distance",false);
    if(!(cfg.speed>.3 && cfg.speed<=3. && cfg.slope_speed>.2 && cfg.slope_speed<=cfg.speed &&
         cfg.gate_speed>.2 && cfg.gate_speed<=1.3 &&
         cfg.level_gate_speed>.2 && cfg.level_gate_speed<=1.8 && std::abs(cfg.spin_rate)>=.7 &&
         std::abs(cfg.spin_rate)<=6.)) throw std::invalid_argument("invalid speed");
    return cfg;
  }
  bool validStamp(double t) const{
    double age=now().seconds()-t;
    return t>0 && age>=-.05 && age<.48;
  }
  void joints(const JointMsg& m) {
    const double t=timestamp(m.header);
    if(!validStamp(t)) return;
    auto index=[&](const char* name)->size_t {return std::find(m.name.begin(),m.name.end(),name)-m.name.begin();};
    size_t y=index("gimbal_yaw_joint"),r=index("gimbal_roll_joint");
    if(std::max(y,r)>=std::min({m.name.size(),m.position.size(),m.velocity.size()})) return;
    const Joints sample{t,m.position[y],m.position[r],m.velocity[y],m.velocity[r]};
    journal_.write(sample);
    estimator_.push(sample);
    if(estimator_.joint()) g_.observe(*estimator_.joint());
  }
  void cloud(const CloudMsg& m) {
    const double t=timestamp(m.header);
    if(!validStamp(t)) return;
    const auto start=Clock::now();
    Cloud raw=decode(m);
    if(raw.empty()) return;
    journal_.write(t,raw,estimator_.initialized(),navigator_.detail()=="WAIT_VIEW" ||
                   navigator_.phase()==Phase::look);
    int old=estimator_.acquisitions;
    auto estimate=estimator_.correct(t,raw);
    if(old!=estimator_.acquisitions) {
      const auto& a=estimator_.acquisition;
      RCLCPP_INFO(get_logger(),"acquire: %s %d candidates %.2f + %.2f ms quality %.3f alt %.3f %s",
                  a.backend.c_str(),a.hypotheses,a.search_ms,a.refine_ms,a.best.quality,
                  a.alternative,estimator_.reason.c_str());
    }
    if(estimate){
      scene_.observe(raw,*estimate);
      if(survey_.active() && estimator_.trusted(now().seconds())){
        survey_.observe(raw,*estimate,scene_.active(t),estimator_.match.inliers,
                        estimator_.innovation,&*online_);
        if(navigator_.canReviseMap() && online_->apply(t,estimate->base.xy()))
          navigator_.refreshMap(t);
      }
    }
    scan_ms_=elapsed(start)*1000;
  }
  void halt(){cmd_->publish(Twist{});}
  void finish(bool ok,const std::string& why){
    if(!active_) return;
    auto r=std::make_shared<Action::Result>();
    r->error_msg=why;
    if(active_->is_canceling()) active_->canceled(r);
    else if(ok) {journal_.stopped(now().seconds());active_->succeed(r);}
    else {r->error_code=1;active_->abort(r);}
    active_.reset();
  }
  void reset(){
    for(auto& peer:peer_tracks_) peer=Track{};
    halt();navigator_.reset();finish(false,"TIME_RESET");scene_.clear();estimator_.reset(true);
    g_={};g_stamp_=last_tf_=report_at_=requested_=spin_request_=-1;
    ++epoch_;
  }
  void request(bool up,double t){
    if(!upright_->service_is_ready() || t-requested_<.18) return;
    requested_=t;
    auto req=std::make_shared<Switch::Request>();
    req->data=up;
    upright_->async_send_request(req,[this,up,t,epoch=epoch_](rclcpp::Client<Switch>::SharedFuture f){
      if(epoch!=epoch_ || t<requested_) return;
      auto response=f.get();
      if(response->success){g_.ack_up=up;g_.ack_t=t;}
      RCLCPP_INFO(get_logger(),"gimbal request upright=%d accepted=%d at %.3f",up,response->success,t);
    });
  }
  void sweep(double t,bool scanning){
    if(!get_parameter("sweep").as_bool() || !spin_->service_is_ready() || t-spin_request_<.5) return;
    if((scanning && g_.ready(true)) || (!scanning && g_.spinning)){
      auto req=std::make_shared<Switch::Request>();
      req->data=scanning;
      spin_->async_send_request(req,[](rclcpp::Client<Switch>::SharedFuture f){(void)f.get();});
      spin_request_=t;
    }
  }
  void odometry(const Motion& m){
    if(m.t<=last_tf_) return;
    last_tf_=m.t;
    TF tf;
    const Pose local=m.map_from_odom.inverse()*m.base;
    broadcast(tf,m.t,"map","odom",m.map_from_odom);
    broadcast(tf,m.t,"odom","base_footprint",local);
    tf_->publish(tf);
    Odom msg;
    msg.header.frame_id="odom";msg.child_frame_id="base_footprint";msg.header.stamp=timeMsg(m.t);
    assign(msg.pose.pose,local);
    assign(msg.twist.twist.linear,m.base.q.conjugate()*m.velocity);
    assign(msg.twist.twist.angular,m.omega);
    odom_->publish(msg);
    if(team_pub_){
      msg.header.frame_id="map";
      assign(msg.pose.pose,m.base);
      team_pub_->publish(msg);
    }
  }
  void report(double t,bool trusted,const std::optional<Motion>& motion,const Command& cmd){
    // The dwell after a confirmed raise can be shorter than one ordinary
    // diagnostic interval. Publish the actual sensor edge before leaving
    // the phase so the independent observer can verify the handshake.
    const bool handshake=navigator_.phase()==Phase::raise || navigator_.phase()==Phase::fold;
    const bool ready=g_.ready(navigator_.phase()==Phase::raise);
    bool changed=navigator_.phase()!=last_phase_ || trusted!=valid_ ||
                 (handshake && (ready!=last_ready_ || g_.ack_t!=last_ack_)) ||
                 ((navigator_.phase()==Phase::cross || navigator_.phase()==Phase::fold) &&
                 (last_reason_!=navigator_.detail() || last_locked_!=g_.locked()));
    const bool trimming=handshake &&
                        (!cmd.world.isZero() || cmd.yaw_rate!=0.);
    // Keep the control-tick history around capture for diagnostic runs.
    // In particular, a single tick can cross the 10 mm alignment band.
    // This is an observer message, separate from the sensor-only journal.
    const bool braking=journal_.recording() && (navigator_.phase()==Phase::align ||
                                                navigator_.phase()==Phase::settle);
    if(!changed && !trimming && !braking && t<report_at_) return;
    report_at_=t+.095;
    if(changed){
      RCLCPP_INFO(get_logger(),"t=%.3f %s %s gate=%d %s",t,estimator_.reason.c_str(),
          name(navigator_.phase()),navigator_.gate(),navigator_.detail().c_str());
      last_phase_=navigator_.phase();valid_=trusted;
      last_ready_=ready;last_ack_=g_.ack_t;
      last_reason_=navigator_.detail();last_locked_=g_.locked();
    }
    if(active_ && navigator_.replans!=published_plan_){
      published_plan_=navigator_.replans;
      nav_msgs::msg::Path path;
      path.header.frame_id="map"; path.header.stamp=timeMsg(t);
      for(const auto& point:navigator_.plan().points){
        auto& p=path.poses.emplace_back();
        p.header=path.header;p.pose.position.x=point.p.x();p.pose.position.y=point.p.y();
        int cell=world_.cell(point.p);
        if(cell>=0) p.pose.position.z=world_.terrain[cell].z;
        p.pose.orientation.w=1.;
      }
      path_->publish(path);
    }
    const auto& a=estimator_.acquisition;
    Json data{{"t",t},{"trusted",trusted},{"loc",estimator_.reason},{"phase",name(navigator_.phase())},
      {"gate",navigator_.gate()},{"why",navigator_.detail()},{"left",navigator_.remaining()},
      {"route_cost",navigator_.plan().estimate},
      {"interlock",navigator_.interlock()},{"goal_offset",navigator_.goalOffset()},
      {"spin",navigator_.spin().label()},{"axis_fallback",navigator_.usingAxis()},
      {"spin_restricted",navigator_.spinRestricted()},
      {"start_view",starting_view_},
      {"wall_watchdog_stops",watchdog_stops_},{"max_control_gap_ms",max_control_gap_ms_},
      {"survey",survey_.state()},{"keyframes",survey_.frames()},{"map_points",survey_.points()},
      {"target_yaw",navigator_.targetYaw()},{"clearance",navigator_.clearance()},
      {"lateral",navigator_.lateral()},{"offset",navigator_.shift()},{"fold_bias",navigator_.foldBias()},
      {"imu",estimator_.imuStamp()},
      {"scan",estimator_.lastScan()},{"scan_ms",scan_ms_},{"plan_ms",navigator_.plan_ms},
      {"plans",navigator_.replans},{"brakes",navigator_.brakes},{"inliers",estimator_.match.inliers},
      {"innovation",estimator_.innovation},{"weak_direction",estimator_.match.weak_direction},
      {"tracking_score",estimator_.match.quality},{"rejected",estimator_.rejected},
      {"acquired",estimator_.acquisitions},{"score",a.best.quality},{"runner_up",a.alternative},
      {"symmetric",a.symmetric},{"mirror_travel_m",a.mirror_travel_m},
      {"distinct_faces",a.distinct_faces},
      {"sectors",a.support.sectors},{"conflict_ratio",a.support.ratio()},
      {"axis_shift",a.axis_shift},{"horizontal_support",a.horizontal_support},
      {"required_gap",a.separation},{"search_detail",a.reason},
      {"search_ms",a.search_ms},{"refine_ms",a.refine_ms},{"hypotheses",a.hypotheses},
      {"backend",a.backend},{"search_fallback",estimator_.fallback()},
      {"roll",g_.joints.roll},{"joint_yaw",g_.joints.yaw},
      {"encoder_stamp",g_.joints.t},{"last_excursion",g_.last_excursion},
      {"upright",g_.ready(true)},{"spinning",g_.spinning},{"folded",g_.ready(false)},
      {"joint_stamp",g_.joints.t},{"locked",g_.locked() && t-g_.joints.t<.06 && t-g_.joints.t>=-.03},
      {"joint_rates",{g_.joints.dyaw,g_.joints.droll}},{"ack",g_.ack_t},{"ack_up",g_.ack_up},
      {"cmd",{cmd.world.x(),cmd.world.y(),cmd.yaw_rate}},{"foreground",scene_.returns},
      {"foreground_shape",scene_.foreground_shape},{"beam_returns",scene_.beam_returns},
      {"tracks",Json::array()}};
    if(const auto age=navigator_.viewAge(); age && navigator_.phase()==Phase::drive)
      data["path_view_age_s"]=*age;
    if(motion) {
      const auto& m=*motion;
      data["pose"]={m.base.p.x(),m.base.p.y(),m.base.p.z(),m.base.heading()};
      data["velocity"]={m.velocity.x(),m.velocity.y(),m.velocity.z()};
      data["chassis_wz"]=m.omega.z();
      if(braking){
        const V3 up=m.base.q*V3::UnitZ();
        data["support_normal"]={up.x(),up.y(),up.z()};
        data["rest"]=cmd.rest;
      }
      if(active_ && active_->is_active() && !active_->is_canceling()){
        auto f=std::make_shared<Action::Feedback>();
        f->current_pose.header.frame_id="map"; f->current_pose.header.stamp=timeMsg(m.t);
        assign(f->current_pose.pose,m.base);
        f->navigation_time=rclcpp::Duration::from_seconds(t-goal_start_);
        f->distance_remaining=navigator_.remaining();
        active_->publish_feedback(f);
      }
    }
    if(navigator_.gate()>=0){
      const auto& o=scene_.opening(navigator_.gate());
      if(motion) data["gate_along"]=world_.gates[navigator_.gate()].along(motion->base.xy());
      data["opening"]={o.left,o.right,o.roof,o.gap,o.offset,o.clearance};
      data["wall_measurement"]={o.relative_t,o.sides,o.relative,o.spacing,o.paired_t};
      // Keep the velocity at exposure, distinct from the current motion
      // estimate used for control. One scalar avoids retaining raw scans.
      if(o.sides){
        data["wall_rate"]=o.rate;
        if(o.trim!=0.) data["wall_trim"]=o.trim;
        if(o.intervals && motion)
          data["wall_drift"]={o.intervals,o.drift(motion->t),o.projected};
      }
    }
    if(online_){
      data["survey_cells"]=online_->supported();
      data["survey_added"]=online_->added();
      data["survey_cleared"]=online_->cleared();
      data["survey_revisions"]=online_->revisions();
    }
    int patches=0;
    for(const auto& obs:scene_.obstacles(t)) {
      if(obs.unseen) data["unseen_areas"].push_back({obs.id,obs.p.x(),obs.p.y(),obs.radius,obs.stamp});
      else if(obs.surface()) ++patches;
      else data["tracks"].push_back({obs.id,obs.p.x(),obs.p.y(),obs.v.x(),obs.v.y(),obs.radius,obs.stamp,obs.hits});
    }
    data["unmapped_patches"]=patches;
    data["detections"]=Json::array();
    for(const auto& d:scene_.detections())
      data["detections"].push_back({d.p.x(),d.p.y(),d.radius,d.box.low.x(),d.box.low.y(),
                                    d.box.high.x(),d.box.high.y(),d.box.observations});
    publishJson(status_,data);
  }
  void tick(){
    const auto tick=Clock::now();
    if(active_ || navigator_.parking() || watchdog_active_)
      max_control_gap_ms_=std::max(max_control_gap_ms_,
          std::chrono::duration<double,std::milli>(tick-last_tick_).count());
    last_tick_=tick;
    watchdog_active_=false;
    const double t=now().seconds();
    if(t<tick_t_-.02) reset();
    tick_t_=t;
    if(active_ && active_->is_canceling()) {halt();navigator_.cancel();finish(false,"CANCELED");}
    const double at=std::min(estimator_.imuStamp(),estimator_.jointStamp());
    const auto motion=estimator_.predict(at);
    g_.connected=g_.connected && t-g_stamp_<.23 && t-g_stamp_>=-.02;
    const bool trusted=motion && estimator_.trusted(t) && g_.connected && t-scene_.stamp<.36;
    starting_view_=!trusted && !active_ && !navigator_.committed() &&
        g_.connected && estimator_.needsStartView(t) &&
        get_parameter("sweep").as_bool() && get_parameter("open_start_zone").as_bool();
    Command cmd;
    if(trusted){
      odometry(*motion);
      if(active_ || navigator_.parking()) cmd=navigator_.update(*motion,scene_,g_,t,peer_tracks_);
      else if(navigator_.gate()<0 && !g_.want_upright && t-requested_>.55) request(true,t);
      if(cmd.request_up) request(*cmd.request_up,t);
      else sweep(t,navigator_.wantSweep());
    } else {
      navigator_.hold();
      // Before a fix, a second viewpoint can be obtained from the
      // independent yaw link. The drive continues to publish only zero.
      if(starting_view_ && !g_.want_upright && t-requested_>.55) request(true,t);
      if(!estimator_.initialized()) sweep(t,starting_view_);
    }
    Twist twist;
    const bool driving=(active_ && !cmd.success && !cmd.abort) || navigator_.parking();
    if(trusted && driving && cmd.world.allFinite() && std::isfinite(cmd.yaw_rate)){
      const double lead=std::clamp(t-motion->t+.012,0.,.065);
      const V2 body=Eigen::Rotation2Dd(-motion->base.heading()-lead*motion->omega.z())*bounded(cmd.world,3.);
      twist.linear.x=body.x();twist.linear.y=body.y();twist.angular.z=std::clamp(cmd.yaw_rate,-6.,6.);
    }
    const bool rest=trusted && ((!active_ && !navigator_.parking()) ||
                               (cmd.rest && cmd.yaw_rate==0 && cmd.world.isZero()));
    if(!rest || !resting_) cmd_->publish(twist);
    resting_=rest;
    if(active_ && (cmd.success || cmd.abort)) finish(cmd.success,navigator_.detail());
    report(t,trusted,motion,cmd);
  }
  World world_;
  Estimator estimator_;
  Perception scene_;
  Navigator navigator_;
  Survey survey_;
  std::optional<OnlineMap> online_;
  Journal journal_;
  Gimbal g_;
  bool starting_view_=false;
  int epoch_=0,published_plan_=0;
  double spin_request_=-1;
  double last_tf_=-1,requested_=-1,tick_t_=0,g_stamp_=-1,goal_start_=0,scan_ms_=0,report_at_=-1;
  bool valid_=false,resting_=false;
  Phase last_phase_=Phase::idle;
  std::string last_reason_;
  bool last_locked_=false,last_ready_=false;
  double last_ack_=-1;
  Clock::time_point last_tick_=Clock::now();
  bool watchdog_active_=false;
  unsigned watchdog_stops_=0;
  double max_control_gap_ms_=0.;
  rclcpp::Subscription<ImuMsg>::SharedPtr imu_;
  rclcpp::Subscription<JointMsg>::SharedPtr joint_;
  rclcpp::Subscription<CloudMsg>::SharedPtr scan_;
  rclcpp::Subscription<String>::SharedPtr gimbal_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_;
  rclcpp::Publisher<TF>::SharedPtr tf_;
  rclcpp::Publisher<Odom>::SharedPtr odom_,team_pub_;
  std::vector<rclcpp::Subscription<Odom>::SharedPtr> peer_subs_;
  std::vector<Track> peer_tracks_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Client<Switch>::SharedPtr upright_,spin_;
  rclcpp::Service<Trigger>::SharedPtr relocalize_,save_;
  rclcpp_action::Server<Action>::SharedPtr action_;
  std::shared_ptr<Handle> active_;
  rclcpp::TimerBase::SharedPtr timer_,watchdog_;
};
}  // namespace sentry
namespace {
volatile std::sig_atomic_t stop_requested=0;
void onSignal(int){stop_requested=1;}
}
int main(int argc,char** argv){
  // Small occupancy grids do not justify a second pool of worker
  // threads. Keep parallel search and scan registration independent.
  cv::setNumThreads(1);
  std::signal(SIGINT,onSignal);
  std::signal(SIGTERM,onSignal);
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  try {
    auto node=std::make_shared<sentry::NavigationNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while(rclcpp::ok() && !stop_requested)
      executor.spin_once(std::chrono::milliseconds(80));
    if(rclcpp::ok()) node->stop();
    executor.remove_node(node);
    rclcpp::shutdown();
  } catch(const std::exception& e) {
    std::cerr<<"sentry_navigation: "<<e.what()<<std::endl;
    return 1;
  }
  return 0;
}
