#include "sentry/navigator.hpp"
#include "sentry/survey.hpp"
#include "sentry/online_map.hpp"
#include "sentry/journal.hpp"
#include "sentry/arrival_journal.hpp"
#include "sentry/cloud_input.hpp"
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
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
}  // namespace

class NavigationNode final : public rclcpp::Node {
 public:
  NavigationNode():Node("sentry_navigation"),
    world_(declare_parameter<std::string>("terrain","")),
    estimator_(world_,declare_parameter("cuda_search",false),declare_parameter<int>("team_side",-1),
               declare_parameter("field_stop_correction",false)),
    scene_(world_,declare_parameter("field_return_checks",false)),
    navigator_(world_,configuration(),declare_parameter("check_initial_wall",false)),
    survey_(declare_parameter<std::string>("survey_directory","")),
    journal_(declare_parameter<std::string>("sensor_journal",""),declare_parameter("dense_journal",false),
             declare_parameter("stop_journal",false),declare_parameter("view_journal",false),
             declare_parameter("timed_journal",false)){
    if(!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("simulation clock required");
    if(const char* path=std::getenv("RM27_ROUTE_TRACE"); path && *path){
      route_trace_.open(path);
      if(!route_trace_) throw std::runtime_error("cannot open route trace");
      route_trace_<<"t,x,y,old,old_cost,candidate,live,reference,base,selected,cost,reason,"
                    "tracks,back,idle,budget,penalty,turns,visits,old_remaining,blocker,conflict,ms\n"<<std::setprecision(7);
    }
    if(const char* path=std::getenv("RM27_LOCALIZATION_TRACE"); path && *path){
      localization_trace_.open(path);
      if(!localization_trace_) throw std::runtime_error("cannot open localization trace");
      localization_trace_<<"t,loc,initialized,fix,trusted,searches,phase,gate,pose_t,x,y,z,yaw\n"
                         <<std::setprecision(14);
    }
    convention_={declare_parameter("livox_dual",false),declare_parameter("driver_roll_rad",0.)};
    if(declare_parameter("record_arrivals",false)){
      if(!convention_.livox_dual) throw std::invalid_argument("arrival audit requires Livox dual layout");
      arrivals_.start();
    }
    delayed_overlap_=declare_parameter("check_delayed_overlap",false);
    bounded_imu_=declare_parameter("bounded_imu_interval",false);
    travel_guard_=declare_parameter("field_travel_guard",false);
    verify_lift_=declare_parameter("verify_hold_lift",false);
    stationary_recovery_=declare_parameter("stationary_recovery",false);
    if(delayed_overlap_ && journal_.recording())
      estimator_.record_view=[this](bool current,double anchor,double t,double joint,
                                    const Cloud& points,const std::vector<float>& times){
        views_.write(current,anchor,t,joint,points,times);
      };
    if((delayed_overlap_ || bounded_imu_ || travel_guard_ || verify_lift_ || stationary_recovery_ ||
        navigator_.checksWall() || navigator_.fieldGrade() || get_parameter("field_stop_correction").as_bool())
       && !convention_.livox_dual)
      throw std::invalid_argument("field recovery tests require Livox dual layout");
    convention_.nativeFromDriver();  // validate before enabling subscriptions
    imu_adapter_=ImuAdapter(imuConfiguration());
    mask_snapshots_=declare_parameter("filter_snapshot_body",false);
    min_exposure_=declare_parameter("minimum_exposure_s",0.);
    if(!(min_exposure_>=0. && min_exposure_<=maxExposure))
      throw std::invalid_argument("invalid minimum_exposure_s");
    if(survey_.active()) online_.emplace(world_);
    navigator_.fixedMap(!survey_.active());
    auto sensor=rclcpp::SensorDataQoS();
    imu_=create_subscription<ImuMsg>("/livox/imu",sensor.keep_last(160),[this](const ImuMsg& m){
      if(arrivals_) arrivals_.imu(now().nanoseconds(),int64_t(m.header.stamp.sec)*1000000000+m.header.stamp.nanosec);
      if(m.header.frame_id!=convention_.imuFrame() || m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000) return;
      const double t=timestamp(m.header);
      if(!validStamp(t+imu_offset_)) return;
      const auto previous=imu_adapter_.warmups();
      const Imu raw{t,vectorOf(m.angular_velocity),vectorOf(m.linear_acceleration)};
      auto imu=imu_adapter_.convert(convention_.nativeImu(raw));
      if(!imu){
        if(imu_adapter_.warmups()==previous) ++imu_invalid_;
        return;
      }
      journal_.write(*imu);
      if(bounded_imu_) estimator_.push(*imu,now().seconds());
      else estimator_.push(*imu);
      drainScan();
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
    if(!navigator_.fixedFold()){
      spin_=create_client<Switch>("/sim/gimbal/set_spin");
      upright_=create_client<Switch>("/sim/gimbal/set_upright");
    }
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
    if(declare_parameter("show_planner_layers",false)){
      base_grid_=create_publisher<Grid>("/sentry/base_cost",rclcpp::QoS(1).transient_local());
      obstacle_grid_=create_publisher<Grid>("/sentry/obstacle_cost",rclcpp::QoS(1).best_effort());
      publishGrid(now().seconds(),true);
    }
    path_=create_publisher<nav_msgs::msg::Path>("/sentry/path",1);
    save_=create_service<Trigger>("/sentry/save_map",[this](const Trigger::Request::SharedPtr,
                                                          Trigger::Response::SharedPtr r){
      // Closing a survey has no actuator side effects. A stopped, aborted
      // passage must preserve its partial observations and folded interlock.
      if(active_) {r->message="busy";return;}
      r->success=survey_.finish();
      r->message=survey_.state()+" "+std::to_string(survey_.frames())+" keyframes";
    });
    if(stationary_recovery_){
      // Parking may actively oppose slip even after reporting success.
      // Release that loop only on a near-level pad, while the previous
      // state is still valid. The client observes the downstream command
      // and the vehicle settling before requesting a new localization.
      prepare_=create_service<Trigger>("/sentry/prepare_relocalization",
          [this](const Trigger::Request::SharedPtr,Trigger::Response::SharedPtr r){
        if(active_ || navigator_.busy() || navigator_.committed()){
          r->message="busy";return;
        }
        const double t=now().seconds();
        const auto motion=estimator_.predict(std::min(estimator_.imuStamp(),estimator_.jointStamp()));
        if(!motion || !estimator_.trusted(t) || !g_.connected || t-g_stamp_>.23 ||
           !g_.ready(true) || motion->velocity.norm()>=.11 || std::abs(motion->omega.z())>=.12 ||
           (motion->base.q*V3::UnitZ()).z()<std::cos(.05)){
          r->message="no stationary level fix";return;
        }
        navigator_.cancel();
        halt();
        r->success=true;
      });
    }
    relocalize_=create_service<Trigger>("/sentry/relocalize",[this](const Trigger::Request::SharedPtr,
                                                                 Trigger::Response::SharedPtr r){
      if(active_ || navigator_.committed()) {r->message="busy";return;}
      // After leaving the start zone the boot-side prior is no longer valid.
      // Retain the last trusted pose for manual recovery in either half.
      allow_station_view_=false;
      if(stationary_recovery_ && g_.ready(true) && peer_tracks_.empty() && get_parameter("sweep").as_bool()){
        const auto motion=estimator_.predict(std::min(estimator_.imuStamp(),estimator_.jointStamp()));
        allow_station_view_=motion && navigator_.openForScan(*motion,scene_,now().seconds());
      }
      halt();navigator_.cancel();scene_.clear();
      if(stationary_recovery_) estimator_.restartAtRest(now().seconds());
      else estimator_.reset(false);
      pending_.reset();r->success=true;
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
        auto goal=*goalOf(*handle->get_goal());
        if(navigator_.fixedFold()){
          const auto m=estimator_.predict(std::min(estimator_.imuStamp(),estimator_.jointStamp()));
          if(!m){handle->abort(std::make_shared<Action::Result>());return;}
          goal.yaw=m->base.heading();
        }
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
    timer_=rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(.02),[this]{
      if(!travel_guard_ || startup_stop_.due(now().seconds(),last_received_>=0.,
           active_ || navigator_.committed() || navigator_.parking() || estimator_.initialized()))
        tick();
    });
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
  ImuCalibration imuConfiguration(){
    ImuCalibration cfg;
    auto xyz=[this](const std::string& name)->V3{
      auto v=declare_parameter<std::vector<double>>(name,{0.,0.,0.});
      if(v.size()!=3) throw std::invalid_argument(name+" needs three components");
      return V3(v[0],v[1],v[2]);
    };
    const auto units=declare_parameter<std::string>("imu_accel_unit","m/s2");
    if(units=="g") cfg.scale=9.81;
    else if(units!="m/s2") throw std::invalid_argument("imu_accel_unit must be g or m/s2");
    cfg.clock_offset=imu_offset_=declare_parameter("imu_clock_offset_s",0.);
    cfg.gyro_bias=xyz("imu_gyro_bias_rad_s");
    cfg.acc_bias=xyz("imu_accel_bias_m_s2");
    cfg.imu_in_laser.p=xyz("imu_position_in_lidar_m");
    const V3 rpy=xyz("imu_rpy_in_lidar_rad");
    cfg.imu_in_laser.q=rz(rpy.z())*Eigen::AngleAxisd(rpy.y(),V3::UnitY())*Eigen::AngleAxisd(rpy.x(),V3::UnitX());
    return cfg;
  }
  PlannerConfig configuration(){
    PlannerConfig cfg;
    cfg.fixed_fold=declare_parameter("fixed_fold",false);
    cfg.drive_delay=declare_parameter("additional_drive_latency_s",0.);
    cfg.field_grade=declare_parameter("field_grade_control",false);
    cfg.landing_limit=declare_parameter("downhill_landing_limit",0.);
    if(!(cfg.landing_limit==0. || (cfg.landing_limit>=.40 && cfg.landing_limit<=.61)))
      throw std::invalid_argument("downhill_landing_limit must be zero or 0.40..0.61 m/s");
    if(!(cfg.drive_delay>=0. && cfg.drive_delay<=.040))
      throw std::invalid_argument("invalid additional_drive_latency_s");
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
    if(m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000) return;
    const double t=timestamp(m.header);
    if(!validStamp(t)) return;
    auto index=[&](const char* name)->size_t {return std::find(m.name.begin(),m.name.end(),name)-m.name.begin();};
    size_t y=index("gimbal_yaw_joint"),r=index("gimbal_roll_joint");
    if(std::max(y,r)>=std::min({m.name.size(),m.position.size(),m.velocity.size()})) return;
    const Joints sample{t,m.position[y],m.position[r],m.velocity[y],m.velocity[r]};
    if(!std::isfinite(sample.yaw+sample.roll+sample.dyaw+sample.droll) || t<=estimator_.jointStamp()) return;
    journal_.write(sample);
    estimator_.push(sample);
    if(estimator_.joint()) g_.observe(*estimator_.joint());
    if(verify_lift_) navigator_.observeLift(g_,now().seconds());
    drainScan();
  }
  void cloud(const CloudMsg& m){
    const auto start=Clock::now();
    if(arrivals_) arrivals_.laser(now().nanoseconds(),int64_t(m.header.stamp.sec)*1000000000+m.header.stamp.nanosec,m);
    TimedScan frame;
    const auto error=decodeCloud(m,frame,min_exposure_,convention_);
    if(error!=CloudError::none){
      ++cloud_invalid_;
      if(error==CloudError::clock){
        ++clock_invalid_;
        pending_.reset();
        estimator_.invalidateClock();
      }
      return;
    }
    if(!validStamp(frame.end()) || frame.end()<=last_received_){
      if(delayed_overlap_ && frame.end()>last_received_ && frame.end()>last_delayed_){
        const double t=now().seconds();
        if(t-frame.end()>=.48){
          last_delayed_=frame.end();
          estimator_.checkDelayed(frame,t);
        }
      }
      ++cloud_stale_;
      return;
    }
    last_received_=frame.end();
    // Bounded latest-only synchronization. During an IMU outage, snapshots
    // may still provide the existing lidar-only HOLD hint. Rolling exposures
    // without a full IMU interval must never be used, even as such a hint.
    if(pending_) drainScan(true);
    pending_.emplace(Pending{std::move(frame),now().seconds(),elapsed(start)});
    if(pending_->scan.end()>std::min(estimator_.imuStamp(),estimator_.jointStamp())) ++waits_;
    drainScan();
  }
  void drainScan(bool force=false){
    if(!pending_) return;
    const auto start=Clock::now();
    const double t=pending_->scan.end();
    const double waited=now().seconds()-pending_->arrival;
    if(!force && waited<.045 && t>std::min(estimator_.imuStamp(),estimator_.jointStamp())) return;
    Pending input=std::move(*pending_);
    pending_.reset();
    if(!validStamp(t)){++cloud_stale_;return;}
    journal_.write(input.scan);
    const auto compensate_start=Clock::now();
    const auto before=input.scan.points.size();
    if((input.scan.rolling() || mask_snapshots_) && !estimator_.removeBody(input.scan)){
      ++missing_geometry_;return;
    }
    body_returns_=before-input.scan.points.size();
    if(!estimator_.compensate(input.scan)){++missing_motion_;return;}
    deskew_ms_=elapsed(compensate_start)*1000;
    duration_ms_=input.scan.duration*1000;
    wait_ms_=waited*1000;
    if(input.scan.rolling()) ++deskewed_;
    else ++snapshots_;
    const Cloud& raw=input.scan.points;
    returns_=raw.size();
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
    scan_ms_=(input.decode_s+elapsed(start))*1000;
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
    allow_station_view_=station_view_=false;
    pending_.reset();imu_adapter_.clear();scene_guard_.reset();last_received_=last_delayed_=-1.;
    for(auto& peer:peer_tracks_) peer=Track{};
    halt();navigator_.reset();finish(false,"TIME_RESET");scene_.clear();estimator_.reset(true);
    g_={};g_stamp_=last_tf_=report_at_=requested_=spin_request_=-1;
    ++epoch_;
  }
  void request(bool up,double t){
    if(!upright_ || !upright_->service_is_ready() || t-requested_<.18) return;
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
    if(!spin_ || !get_parameter("sweep").as_bool() || !spin_->service_is_ready() || t-spin_request_<.5) return;
    // Only a short, already started upright parking scan can reverse
    // during the return stroke. New sweeps still start at the home stop.
    const bool resume=scanning && navigator_.resumeParkingScan() && !g_.spinning &&
        g_.raisedForView() && t>=g_.joints.t && t-g_.joints.t<.060;
    if((scanning && (g_.ready(true) || resume)) || (!scanning && g_.spinning)){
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
  using Grid=nav_msgs::msg::OccupancyGrid;
  rclcpp::Publisher<Grid>::SharedPtr base_grid_,obstacle_grid_;
  double next_grid_=0.;
  void publishGrid(double t,bool base){
    const auto& planner=navigator_.plannerView();
    const auto& costs=base?planner.baseCosts():planner.obstacleCosts();
    Grid grid;
    grid.header.frame_id="map";
    grid.header.stamp=timeMsg(t);
    grid.info.width=world_.w;grid.info.height=world_.h;grid.info.resolution=world_.res;
    grid.info.origin.position.x=world_.origin.x();grid.info.origin.position.y=world_.origin.y();
    grid.info.origin.orientation.w=1.;
    grid.data.resize(costs.size());
    const double floor=planner.openCost();
    for(size_t i=0;i<costs.size();++i){
      const double c=costs[i];
      // Zero is transparent in RViz. Keep obstacles and terrain legible below.
      if(base){
        if(!planner.standable(i)) grid.data[i]=world_.terrain[i].blocked?0:99;
        else if(c>floor+1e-5) grid.data[i]=std::clamp(int(12+80*(c-floor)),12,88);
      }else if(active_){
        if(c<0.) grid.data[i]=100;
        else if(c>0.) grid.data[i]=std::clamp(int(20+68*c),20,98);
      }
    }
    (base?base_grid_:obstacle_grid_)->publish(grid);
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
                                                navigator_.phase()==Phase::settle ||
                                                (navigator_.checksWall() && navigator_.phase()==Phase::cross));
    if(!changed && !trimming && !braking && t<report_at_) return;
    report_at_=t+.095;
    if(changed){
      RCLCPP_INFO(get_logger(),"t=%.3f %s %s gate=%d %s",t,estimator_.reason.c_str(),
          name(navigator_.phase()),navigator_.gate(),navigator_.detail().c_str());
      last_phase_=navigator_.phase();valid_=trusted;
      last_ready_=ready;last_ack_=g_.ack_t;
      last_reason_=navigator_.detail();last_locked_=g_.locked();
    }
    if(obstacle_grid_ && t>=next_grid_ && obstacle_grid_->get_subscription_count()){
      publishGrid(t,false);
      next_grid_=t+.15;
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
      {"fixed_fold",navigator_.fixedFold()},{"gate",navigator_.gate()},{"why",navigator_.detail()},{"left",navigator_.remaining()},
      {"route_cost",navigator_.plan().estimate},
      {"interlock",navigator_.interlock()},{"goal_offset",navigator_.goalOffset()},
      {"spin",navigator_.spin().label()},{"axis_fallback",navigator_.usingAxis()},
      {"spin_restricted",navigator_.spinRestricted()},
      {"start_view",starting_view_},
      {"wall_watchdog_stops",watchdog_stops_},{"max_control_gap_ms",max_control_gap_ms_},
      {"survey",survey_.state()},{"keyframes",survey_.frames()},{"map_points",survey_.points()},
      {"target_yaw",navigator_.targetYaw()},{"clearance",navigator_.clearance()},
      {"beside_track",navigator_.besideTrack()},
      {"lateral",navigator_.lateral()},{"offset",navigator_.shift()},{"fold_bias",navigator_.foldBias()},
      {"imu",estimator_.imuStamp()},{"imu_invalid",imu_invalid_},{"imu_warmups",imu_adapter_.warmups()},
      {"cloud_invalid",cloud_invalid_},
      {"clock_invalid",clock_invalid_},{"cloud_stale",cloud_stale_},{"missing_motion",missing_motion_},
      {"self_returns",body_returns_},{"missing_geometry",missing_geometry_},
      {"snapshots",snapshots_},{"deskewed",deskewed_},{"deskew_ms",deskew_ms_},{"returns",returns_},
      {"exposure_ms",duration_ms_},{"sync_waits",waits_},{"sync_ms",wait_ms_},
      {"scene_stops",scene_guard_.stops()},
      {"scan",estimator_.lastScan()},{"scan_ms",scan_ms_},{"plan_ms",navigator_.plan_ms},
      {"plans",navigator_.replans},{"brakes",navigator_.brakes},{"inliers",estimator_.match.inliers},
      {"innovation",estimator_.innovation},{"weak_direction",estimator_.match.weak_direction},
      {"slow_checks",estimator_.slow_checks},{"slow_updates",estimator_.slow_updates},
      {"relative_updates",estimator_.relative_updates},{"gyro_bias",estimator_.gyroBias().norm()},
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
      {"isolated_returns",scene_.isolated},
      {"tracks",Json::array()}};
    if(const auto age=navigator_.viewAge(); age && navigator_.phase()==Phase::drive)
      data["path_view_age_s"]=*age;
    if(const auto* veto=navigator_.crossingBlock()) data["crossing_veto"]=veto;
    if(const auto* veto=navigator_.withdrawalVeto()) data["withdrawal_veto"]=veto;
    if(const double m=navigator_.faceAdvance(); m>0.) data["closing_face_m"]=m;
    if(const auto* evidence=navigator_.parkingEvidence()) data["parking_evidence"]=evidence;
    if(navigator_.restoredTrails()) data["restored_brake_trails"]=navigator_.restoredTrails();
    if(const auto* scan=navigator_.parkingScan())
      data["parking_scan"]={{"stage",scan->scanned},{"wide",scan->wide},
                            {"exit_stage",navigator_.exitStage()},
        {"stable_s",scan->first>=0.?scan->last-scan->first:0.},{"confirmed",scan->confirmed}};
    if(verify_lift_ && navigator_.phase()==Phase::raise)
      data["lift_confirmed"]=navigator_.liftConfirmation();
    if(navigator_.checksWall()) data["pending_walls"]=navigator_.pendingWalls();
    if(travel_guard_) data["travel_guard_stops"]=travel_stops_;
    if(navigator_.fieldGrade()) data["stacked_updates"]=estimator_.stacked_updates;
    if(navigator_.fieldGrade() && navigator_.phase()==Phase::drive && navigator_.plan().around_lane)
      data["around_lane"]=true;
    if(navigator_.fieldGrade() && navigator_.phase()==Phase::drive && navigator_.plan().lane){
      const auto& lane=*navigator_.plan().lane;
      data["lane_length_m"]=lane.length;
      data["lane_incoming"]=lane.incoming;
      data["lane_yaw"]=lane.bearing();
    }
    if(stationary_recovery_){
      data["station_view_allowed"]=allow_station_view_;
      data["station_view"]=station_view_;
    }
    if(stationary_recovery_ && estimator_.anchored_searches){
      data["anchored_searches"]=estimator_.anchored_searches;
      data["anchored_fixes"]=estimator_.anchored_fixes;
    }
    if(bounded_imu_){
      data["bounded_intervals"]=estimator_.bounded_intervals;
      data["bounded_max_s"]=estimator_.bounded_max_s;
    }
    if(delayed_overlap_){
      data["sparse_checks"]=scene_.sparse_checks;
      data["delayed_checks"]=estimator_.delayed_checks;
      data["timed_links"]=estimator_.timedChecks();
      data["skipped_checks"]=estimator_.skipped_checks;
      data["busy_fresh"]=estimator_.busy_fresh;
      data["slowest_review_ms"]=estimator_.slowest_review_ms;
      data["delayed_turns"]=estimator_.delayed_turns;
      data["delayed_views"]=estimator_.delayedViews();
      data["split_views"]=estimator_.splitViews();
      data["coast_views"]=estimator_.brakingViews();
      data["coast_settled"]=estimator_.settledSpan();
      data["coast_searches"]=estimator_.coast_searches;
      data["late_searches"]=estimator_.late_searches;
      data["checked_stops"]=estimator_.checkedStops();
      data["inclined_checks"]=estimator_.inclinedChecks();
      data["continuity_searches"]=estimator_.continuity_searches;
      data["delayed_span"]=estimator_.delayedSpan();
      data["delayed_searches"]=estimator_.delayed_searches;
      data["gap_bound_s"]=estimator_.gap_bound_s;
      const auto& match=estimator_.delayedFit();
      if(match.pairs>0)
        data["late_fit"]={{"pairs",match.pairs},{"support",match.support},
                          {"rms",match.residual},{"planar",match.planar},
                          {"m",match.pose.p.norm()},{"rad",match.pose.q.angularDistance(Q::Identity())}};
    }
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
      else {
        data["tracks"].push_back({obs.id,obs.p.x(),obs.p.y(),obs.v.x(),obs.v.y(),obs.radius,obs.stamp,obs.hits});
        // In a close field encounter preserve the actual visible edges
        // separately from the completed detection box. A few numbers
        // per fresh track suffice to diagnose a clipped departure
        // without recording the point cloud or a simulator pose.
        if(travel_guard_ && motion && obs.strip.observations>0 &&
           t>=obs.stamp && t-obs.stamp<.18 && (obs.p-motion->base.xy()).squaredNorm()<2.7*2.7)
          data["nearby_strips"].push_back({obs.id,obs.strip.low.x(),obs.strip.low.y(),
              obs.strip.high.x(),obs.strip.high.y(),obs.strip.observations,obs.last_measurement.x(),
              obs.last_measurement.y(),obs.quiet,obs.departing,obs.moving_stamp});
        if(navigator_.fieldGrade() && obs.profile.axis>=0 && obs.profile.axis<2 &&
           std::isfinite(obs.profile.plane) && t>=obs.stamp && t-obs.stamp<.18){
          const int axis=obs.profile.axis;
          const double tip=obs.profile.sign>0?obs.strip.high[axis]:-obs.strip.low[axis];
          if(tip-obs.profile.plane>.075)
            data["face_extensions"].push_back({obs.id,axis,obs.profile.sign,obs.profile.plane,
                                                tip-obs.profile.plane,obs.last_step[axis]});
        }
        if(obs.shapeKnown()) data["parked_bounds"].push_back({obs.id,obs.box.low.x(),obs.box.low.y(),
            obs.box.high.x(),obs.box.high.y(),obs.box.observations});
        if(obs.shapeKnown() && obs.measured.observations)
          data["parked_measured"].push_back({obs.id,obs.measured.low.x(),obs.measured.low.y(),
              obs.measured.high.x(),obs.measured.high.y(),obs.measured.observations});
        if(obs.confirmedFace(t)) data["parked_faces"].push_back({obs.id,obs.face.axis,obs.face.sign,
            obs.face.limit,obs.face.frames,obs.face.last});
      }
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
    drainScan();
    if(active_ && active_->is_canceling()) {halt();navigator_.cancel();finish(false,"CANCELED");}
    const double at=std::min(estimator_.imuStamp(),estimator_.jointStamp());
    const auto motion=estimator_.predict(at);
    g_.connected=g_.connected && t-g_stamp_<.23 && t-g_stamp_>=-.02;
    const bool pose_ready=motion && estimator_.trusted(t) && g_.connected;
    const bool ready=pose_ready && scene_guard_.allow(t,scene_.stamp,motion->velocity.head<2>().norm());
    const bool trusted=ready && (!travel_guard_ ||
        SceneGuard::inertial(t-estimator_.imuStamp(),motion->velocity.head<2>().norm()));
    if(ready && !trusted && valid_) ++travel_stops_;
    starting_view_=!navigator_.fixedFold() && !trusted && !active_ && !navigator_.committed() &&
        g_.connected && estimator_.needsStartView(t) &&
        get_parameter("sweep").as_bool() && get_parameter("open_start_zone").as_bool();
    station_view_=!navigator_.fixedFold() && allow_station_view_ && !trusted && !active_ && !navigator_.committed() &&
        g_.raisedForView() && estimator_.needsStationView(t);
    Command cmd;
    if(trusted){
      odometry(*motion);
      if(active_ || navigator_.parking()) cmd=navigator_.update(*motion,scene_,g_,t,peer_tracks_);
      else {
        navigator_.observeIdle(*motion,scene_,g_,t);
        if(!navigator_.fixedFold() && navigator_.gate()<0 && !g_.want_upright && t-requested_>.55) request(true,t);
      }
      if(cmd.request_up) request(*cmd.request_up,t);
      else sweep(t,navigator_.wantSweep());
    } else {
      if(pose_ready && !ready && active_ && navigator_.fieldGrade() &&
         SceneGuard::inertial(t-estimator_.imuStamp(),motion->velocity.head<2>().norm()))
        navigator_.holdForScan(t,scene_.stamp);
      else navigator_.hold();
      // Before a fix, a second viewpoint can be obtained from the
      // independent yaw link. The drive continues to publish only zero.
      if(starting_view_ && !g_.want_upright && t-requested_>.55) request(true,t);
      // A state can persist after the IMU expires, before the next scan
      // invalidates it. In field tests stop an independent turret sweep
      // then, while the drive is inhibited. Do not alter the boot survey.
      if(!estimator_.initialized() || (verify_lift_ && !estimator_.trusted(t)))
        sweep(t,starting_view_ || station_view_);
    }
    Twist twist;
    const bool driving=(active_ && !cmd.success && !cmd.abort) || navigator_.parking();
    if(trusted && driving && cmd.world.allFinite() && std::isfinite(cmd.yaw_rate)){
      // Rotate translation into the estimated chassis axes at actuation.
      // The frozen velocity loop accounts for the nominal 12 ms. Additional
      // command transport is a calibration input, never a simulator reading.
      const double lead=std::clamp(t-motion->t+.012+navigator_.driveDelay(),0.,.065);
      const V2 body=Eigen::Rotation2Dd(-motion->base.heading()-lead*motion->omega.z())*bounded(cmd.world,3.);
      twist.linear.x=body.x();twist.linear.y=body.y();
      if(!navigator_.fixedFold()) twist.angular.z=std::clamp(cmd.yaw_rate,-6.,6.);
    }
    const bool rest=trusted && ((!active_ && !navigator_.parking()) ||
                               (cmd.rest && cmd.yaw_rate==0 && cmd.world.isZero()));
    if(!rest || !resting_) cmd_->publish(twist);
    if(arrivals_) arrivals_.control(std::llround(t*1.e9),trusted,!rest || !resting_,bool(active_),twist);
    resting_=rest;
    if(active_ && (cmd.success || cmd.abort)) finish(cmd.success,navigator_.detail());
    // Passive export only. Use the actual estimator timestamp, not the
    // publication time, to compare against a separate evaluator offline.
    if(route_trace_.is_open() && motion && last_plan_!=navigator_.replans){
      last_plan_=navigator_.replans;
      const auto& d=navigator_.decision();
      const auto& route=navigator_.plan();
      const auto& history=navigator_.routeMemory();
      int visits=0;
      for(const auto& v:history.visits) visits+=v.count;
      const auto reason=!route.valid() && !route.error.empty() && std::string_view(d.reason)=="live"?
          route.error.c_str():d.reason;
      route_trace_<<t<<','<<motion->base.p.x()<<','<<motion->base.p.y()<<','
                  <<d.old_gate<<','<<d.old_cost<<','<<d.candidate<<','<<d.live<<','
                  <<d.reference<<','<<d.base<<','<<route.firstGate()<<','
                  <<(route.valid()?route.estimate:-1.)<<','<<reason<<','<<d.tracks<<','
                  <<d.reversal<<','<<d.idle<<','<<d.budget<<','<<d.penalty<<','
                  <<history.turns<<','<<visits<<','<<d.remaining<<','<<d.blocker<<','
                  <<d.conflict<<','<<navigator_.plan_ms<<'\n';
    }
    if(localization_trace_.is_open()){
      localization_trace_<<t<<','<<estimator_.reason<<','<<estimator_.initialized()<<','
                         <<estimator_.trusted(t)<<','<<trusted<<','<<estimator_.acquisitions<<','
                         <<name(navigator_.phase())<<','<<navigator_.gate();
      if(motion) localization_trace_<<','<<motion->t<<','<<motion->base.p.x()<<','
          <<motion->base.p.y()<<','<<motion->base.p.z()<<','<<motion->base.heading();
      else localization_trace_<<",,,,,";
      localization_trace_<<'\n';
    }
    report(t,trusted,motion,cmd);
  }
  World world_;
  ArrivalJournal arrivals_;
  ViewJournal views_;
  bool delayed_overlap_=false;
  bool stationary_recovery_=false;
  bool bounded_imu_=false;
  bool travel_guard_=false;
  size_t travel_stops_=0;
  bool verify_lift_=false;
  double last_delayed_=-1.;
  Estimator estimator_;
  Perception scene_;
  InitialStandstill startup_stop_;
  SceneGuard scene_guard_;
  Navigator navigator_;
  Survey survey_;
  std::optional<OnlineMap> online_;
  Journal journal_;
  InputConvention convention_;
  ImuAdapter imu_adapter_;
  double imu_offset_=0.;
  double min_exposure_=0.;
  bool mask_snapshots_=false;
  size_t body_returns_=0,missing_geometry_=0;
  struct Pending {TimedScan scan;double arrival,decode_s;};
  std::optional<Pending> pending_;
  double last_received_=-1.,deskew_ms_=0.,duration_ms_=0.,wait_ms_=0.;
  size_t imu_invalid_=0,cloud_invalid_=0,clock_invalid_=0,cloud_stale_=0,missing_motion_=0;
  size_t snapshots_=0,deskewed_=0,waits_=0,returns_=0;
  Gimbal g_;
  bool starting_view_=false;
  bool allow_station_view_=false,station_view_=false;
  int epoch_=0,published_plan_=0;
  double spin_request_=-1;
  std::ofstream localization_trace_,route_trace_;
  int last_plan_=0;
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
  rclcpp::Service<Trigger>::SharedPtr prepare_,relocalize_,save_;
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
