#include "rolling.hpp"
#include "burst.hpp"
#include "sentry/cloud_input.hpp"
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <condition_variable>
#include <deque>
#include <future>
#include <thread>

namespace sentry::fixture {
namespace {
using CloudMsg=sensor_msgs::msg::PointCloud2;
using ImuMsg=sensor_msgs::msg::Imu;
using JointMsg=sensor_msgs::msg::JointState;
using Field=sensor_msgs::msg::PointField;
using Json=nlohmann::json;
double stamp(const auto& m){return rclcpp::Time(m.header.stamp).seconds();}
auto rosStamp(double t){
  return static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(int64_t(std::llround(t*1.e9)),RCL_ROS_TIME));
}
V3 vec(const auto& a){return {a.x,a.y,a.z};}
void assign(auto& v,const V3& a){v.x=a.x();v.y=a.y();v.z=a.z();}

const Eigen::Matrix3d driver_axes=Eigen::AngleAxisd(kPi/6,V3::UnitX()).toRotationMatrix();

CloudMsg encode(const TimedScan& frame,bool flattened,bool absolute,bool dual){
  CloudMsg out;
  // Only the explicit negative control withholds point times. Its XYZ and
  // IMU streams are still distorted. Stamp it at packet END for fairness.
  out.header.stamp=rosStamp(flattened?frame.end():frame.start);
  out.header.frame_id="left_mid360";
  out.height=1;out.width=frame.points.size();
  out.point_step=dual?26:absolute && !flattened?20:16;
  out.row_step=out.point_step*out.width;out.is_dense=true;
  auto field=[&](const std::string& name,unsigned offset,uint8_t datatype){
    auto& f=out.fields.emplace_back();
    f.name=name;f.count=1;f.offset=offset;f.datatype=datatype;
  };
  for(int i=0;i<3;++i) field(std::string(1,'x'+i),4*i,Field::FLOAT32);
  if(dual){
    field("intensity",12,Field::FLOAT32);
    field("tag",16,Field::UINT8);
    field("line",17,Field::UINT8);
  }
  const int clock=dual?18:12;
  field(flattened?"time":absolute?"timestamp":"offset_time",clock,
        flattened?Field::FLOAT32:absolute?Field::FLOAT64:Field::UINT32);
  out.data.resize(out.row_step);
  for(size_t i=0;i<frame.points.size();++i){
    auto p=out.data.data()+i*out.point_step;
    if(dual){
      const Eigen::Vector3f point=driver_axes.cast<float>()*frame.points[i];
      std::memcpy(p,point.data(),12);
      // No intensity information in the underlying range model. Test only
      // the wire layout and metadata filtering, not material reflectance.
      p[16]=i%113==0?0x20:0x10;
      p[17]=i%4;
    }else std::memcpy(p,frame.points[i].data(),12);
    if(flattened){
      constexpr float sentinel=1.e-9f;
      std::memcpy(p+clock,&sentinel,4);
    }else if(absolute){
      const double ns=std::round(frame.start*1.e9)+std::round(frame.offsets[i]*1.e9);
      std::memcpy(p+clock,&ns,8);
    }else{
      const auto dt=uint32_t(std::llround(frame.offsets[i]*1.e9));
      std::memcpy(p+clock,&dt,4);
    }
  }
  return out;
}
}

class Relay final:public rclcpp::Node {
 public:
  Relay():Node("sentry_sensor_fixture"),
      profile_(declare_parameter<std::string>("profile","field")),
      trace_(profile_,declare_parameter<std::string>("field_schedule","")),
      conditions_(trace_.conditions(profile_)),
      seed_(declare_parameter<int>("seed",27)),
      flatten_(declare_parameter("flatten_time",false)),
      scanner_(conditions_,seed_),imu_model_(conditions_,seed_){
    if(!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("simulation clock required");
    if(profile_=="driver" && flatten_) throw std::invalid_argument("driver needs absolute point clocks");
    auto sensor=rclcpp::SensorDataQoS();
    laser_out_=create_publisher<CloudMsg>("/transfer/points",rclcpp::QoS(1).reliable());
    imu_out_=create_publisher<ImuMsg>("/transfer/imu",sensor.keep_last(160));
    joints_out_=create_publisher<JointMsg>("/transfer/joints",sensor.keep_last(400));
    imu_=create_subscription<ImuMsg>("/livox/imu",sensor.keep_last(160),[this](const ImuMsg& m){
      Imu real{stamp(m),vec(m.angular_velocity),vec(m.linear_acceleration)};
      if(!clean_.empty() && real.t<=clean_.back().t) return;
      clean_.push_back(real);
      while(clean_.size()>150 || clean_.front().t<real.t-.40) clean_.pop_front();
      auto sample=imu_model_.measure(real);
      double release=real.t+.001;
      if(trace_ && sample){
        const auto delivery=trace_.imu(real.t,sample->t);
        if(delivery) release=*delivery; else sample.reset();
      }
      if(sample){
        ImuMsg msg;
        msg.header=m.header;
        msg.header.stamp=rosStamp(sample->t);
        msg.orientation_covariance[0]=-1.;
        if(profile_=="driver"){
          msg.header.frame_id="livox_frame";
          sample->omega=driver_axes*sample->omega;
          sample->acc=driver_axes*sample->acc;
        }
        assign(msg.angular_velocity,sample->omega);
        assign(msg.linear_acceleration,sample->acc);
        if(conditions_.calibrated) imu_queue_.emplace_back(release,std::move(msg));
        else imu_out_->publish(msg);
      }else ++imu_loss_;
      submit();
    });
    joints_=create_subscription<JointMsg>("/joint_states",sensor.keep_last(400),[this](const JointMsg& m){
      Head head{stamp(m)};
      JointMsg msg;
      msg.header=m.header;
      for(size_t i=0;i<m.name.size() && i<m.position.size() && i<m.velocity.size();++i){
        if(m.name[i]!="gimbal_yaw_joint" && m.name[i]!="gimbal_roll_joint") continue;
        if(m.name[i]=="gimbal_yaw_joint") head.yaw=m.position[i];
        else head.roll=m.position[i];
        msg.name.push_back(m.name[i]);
        msg.position.push_back(std::round(m.position[i]*1000.)*.001);
        msg.velocity.push_back(std::round(m.velocity[i]*200.)*.005);
      }
      if(msg.name.size()!=2) return;
      heads_.push_back(head);
      while(heads_.size()>600 || heads_.front().t<head.t-.45) heads_.pop_front();
      if(conditions_.encoder_period>0. &&
         head.t-last_joint_+1.e-7<conditions_.encoder_period){
        if(waiting_ || tail_) submit();
        return;
      }
      last_joint_=head.t;
      ++joint_samples_;
      if(conditions_.calibrated)
        joint_queue_.emplace_back(stamp(m)+conditions_.encoder_delay,std::move(msg));
      else joints_out_->publish(m);
      if(waiting_ || tail_) submit();
    });
    lidar_=create_subscription<CloudMsg>("/velodyne_points",rclcpp::QoS(2).reliable(),
        [this](CloudMsg::ConstSharedPtr m){
          ++input_;
          if(trace_) input_age_ms_+=1000.*(now().seconds()-stamp(*m));
          if(waiting_){
            ++overload_;
            if(trace_){
              if(stamp(*waiting_)==deferred_stamp_) ++drops_.worker;
              else ++drops_.waiting;
              if(replaced_.size()<8)
                replaced_.push_back({{"t",now().seconds()},{"stamp",stamp(*waiting_)},
                                     {"new_stamp",stamp(*m)},{"head",heads_.empty()?-1.:heads_.back().t},
                                     {"imu",clean_.empty()?-1.:clean_.back().t}});
            }
          }
          waiting_=m;
          submit();
        });
    timer_=create_wall_timer(std::chrono::milliseconds(1),[this](){flush();});
    worker_=std::jthread([this](std::stop_token stop){render(stop);});
  }

  ~Relay() override{
    worker_.request_stop();
    if(tail_) tail_->pending.set_value({});
    ready_.notify_all();
    worker_.join();
    std::ofstream out("sensor_model.json");
    Json report{{"profile",profile_},{"seed",seed_},{"flatten_time",flatten_},
       {"input",input_},{"published",published_},{"overload",overload_.load()},
       {"imu_loss",imu_loss_},{"intentional_lidar_loss",lost_},{"unusable_pairs",invalid_},
       {"encoder_samples",joint_samples_},{"encoder_period_s",conditions_.encoder_period},
       {"matched_pairs",matched_},{"predicted_pairs",predicted_},
       {"mean_body_returns",attached_/std::max(1.,double(matched_+predicted_))},
       {"mean_points",points_/std::max(1.,double(published_))},
       {"mean_end_age_ms",age_ms_/std::max(1.,double(published_))},
       {"max_end_age_ms",max_age_ms_},{"mean_render_ms",render_ms_/std::max(1.,double(matched_+predicted_))},
       {"peak_translation_m",peak_translation_},{"peak_rotation_rad",peak_rotation_}};
    if(trace_){
      report["real_trace"]=trace_.name;
      report["gaps_completed"]=trace_.completed();
      report["render_wait_ms"]=wait_ms_;
      report["return_budget"]=conditions_.returns;
      report["mean_input_age_ms"]=input_age_ms_/std::max(1u,input_);
      report["mean_visible"]=visible_/std::max(1.,double(matched_+predicted_));
      report["mean_optical_hold_ms"]=held_ms_/std::max(1.,double(matched_+predicted_));
      report["max_optical_hold_ms"]=max_held_ms_;
      report["overload_sources"]={{"waiting",drops_.waiting},{"history",drops_.history},
        {"worker",drops_.worker},{"output",drops_.output},{"imu",drops_.imu},{"joint",drops_.joint}};
      report["replaced_scans"]=replaced_;
      report["deferred_scans"]=deferred_scans_;
    }
    out<<report.dump(2)<<'\n';
  }

 private:
  struct Task {CloudMsg::ConstSharedPtr msg;std::vector<Imu> imu;Head head,end;EndReader read_end;};
  struct Tail {double t;std::promise<std::optional<SweepEnd>> pending;};
  struct Packet {double end,ready;CloudMsg msg;};
  void submit(){
    if((!waiting_ && !tail_) || clean_.empty() || heads_.empty()) return;
    const double through=std::min(clean_.back().t,heads_.back().t);
    const auto sample=[this](double t){
      return *std::min_element(heads_.begin(),heads_.end(),[t](const Head& a,const Head& b){
        return std::abs(a.t-t)<std::abs(b.t-t);
      });
    };
    if(tail_){
      if(heads_.back().t<tail_->t-1.e-7 ||
         clean_.back().t<tail_->t-conditions_.optical_hold-1.e-7) return;
      const auto head=sample(tail_->t);
      if(std::abs(head.t-tail_->t)>.016) tail_->pending.set_value({});
      else tail_->pending.set_value(SweepEnd{{clean_.begin(),clean_.end()},head});
      tail_.reset();
    }
    if(!waiting_) return;
    const double middle=stamp(*waiting_);
    // RollingScanner::add only stores the first snapshot and its measured
    // joint pose as a reference. It emits no points until the next valid
    // pair. Priming immediately avoids losing the first image if Gazebo's
    // following exposure arrives less than one scan period later.
    const bool prime=trace_ && !reference_submitted_;
    const double finish=prime?middle:
        middle+(conditions_.centered?conditions_.after_snapshot:0.)-(trace_?pipeline_lead:0.);
    if(through<finish-1.e-7) return;
    const auto head=sample(middle),end=sample(finish);
    if(std::abs(head.t-middle)>.016 || std::abs(end.t-finish)>.016){
      waiting_.reset();++overload_;if(trace_) ++drops_.history;
      return;
    }
    std::lock_guard guard(mutex_);
    if(task_ && trace_){
      // During a burst of /clock, the renderer can still own the previous
      // exposure. Leave this one in its existing input slot and retry on
      // the next reference callback. A third scan still counts as an
      // overrun if that slot has not been drained. No queue is enlarged.
      if(middle>deferred_stamp_){
        deferred_stamp_=middle;
        ++deferred_scans_;
      }
      return;
    }
    if(task_) ++overload_;
    EndReader read_end;
    if(prime){
      reference_submitted_=true;
    }else if(trace_){
      tail_.emplace(Tail{middle+conditions_.after_snapshot,{}});
      read_end=[this,future=tail_->pending.get_future().share()]()->std::optional<SweepEnd>{
        const auto start=Clock::now();
        if(future.wait_for(std::chrono::seconds(1))!=std::future_status::ready) return {};
        wait_ms_+=1000.*elapsed(start);
        return future.get();
      };
    }
    task_=Task{std::move(waiting_),{clean_.begin(),clean_.end()},head,end,std::move(read_end)};
    ready_.notify_one();
  }
  // Keep the scan registration and resampling off the high-rate IMU and
  // encoder callback thread. Both queues are bounded under CPU overload.
  void render(std::stop_token stop){
    while(!stop.stop_requested()){
      Task job;
      {
        std::unique_lock lock(mutex_);
        if(!ready_.wait(lock,stop,[this](){return bool(task_);})) return;
        job=std::move(*task_);
        task_.reset();
      }
      auto start=Clock::now();
      const double waited=wait_ms_;
      TimedScan input;
      if(decodeCloud(*job.msg,input)!=CloudError::none || input.rolling()){++invalid_;continue;}
      auto result=scanner_.add(std::move(input),job.imu,job.head,job.end,std::move(job.read_end));
      if(!result){++invalid_;continue;}
      if(result->paired) ++matched_; else ++predicted_;
      attached_+=result->attached;
      peak_translation_=std::max(peak_translation_,result->distance);
      peak_rotation_=std::max(peak_rotation_,result->rotation);
      if(conditions_.skip_every && (matched_+predicted_)%conditions_.skip_every==0){++lost_;continue;}
      double ready=result->scan.end()+conditions_.laser_delay;
      if(trace_){
        visible_+=result->visible;
        held_ms_+=1000.*result->held;
        max_held_ms_=std::max(max_held_ms_,1000.*result->held);
        const auto delivery=trace_.laser(result->scan.start);
        if(!delivery){
          render_ms_+=elapsed(start)*1000.-(wait_ms_-waited);
          ++lost_;
          continue;
        }
        ready=*delivery;
      }
      auto msg=encode(result->scan,flatten_,conditions_.centered,profile_=="driver");
      render_ms_+=elapsed(start)*1000.-(wait_ms_-waited);
      std::lock_guard guard(mutex_);
      if(output_.size()>=(trace_?12u:3u)){output_.pop_front();++overload_;if(trace_) ++drops_.output;}
      output_.emplace_back(result->scan.end(),ready,std::move(msg));
    }
  }
  void flush(){
    const double t=now().seconds();
    while(!imu_queue_.empty() && imu_queue_.front().first<=t){
      imu_out_->publish(imu_queue_.front().second);
      imu_queue_.pop_front();
    }
    while(!joint_queue_.empty() && joint_queue_.front().first<=t){
      joints_out_->publish(joint_queue_.front().second);
      joint_queue_.pop_front();
    }
    if(imu_queue_.size()>160){imu_queue_.pop_front();++overload_;if(trace_) ++drops_.imu;}
    if(joint_queue_.size()>400){joint_queue_.pop_front();++overload_;if(trace_) ++drops_.joint;}
    std::unique_lock lock(mutex_);
    if(output_.empty() || t<output_.front().ready) return;
    auto packet=std::move(output_.front());
    output_.pop_front();
    lock.unlock();
    points_+=packet.msg.width;
    const double age=1000.*(t-packet.end);
    age_ms_+=age;
    max_age_ms_=std::max(max_age_ms_,age);
    laser_out_->publish(packet.msg);
    ++published_;
  }

  const std::string profile_;
  Burst trace_;
  const Conditions conditions_;
  const uint32_t seed_;
  const bool flatten_;
  RollingScanner scanner_;
  InertialSensor imu_model_;
  std::deque<Imu> clean_;
  std::deque<Head> heads_;
  double last_joint_=-1.;
  unsigned joint_samples_=0;
  double attached_=0.;
  CloudMsg::ConstSharedPtr waiting_;
  std::deque<std::pair<double,ImuMsg>> imu_queue_;
  std::deque<std::pair<double,JointMsg>> joint_queue_;
  std::deque<Packet> output_;
  std::optional<Tail> tail_;
  double wait_ms_=0.;
  double visible_=0.,held_ms_=0.,max_held_ms_=0.,input_age_ms_=0.;
  std::mutex mutex_;
  std::condition_variable_any ready_;
  std::optional<Task> task_;
  std::atomic<unsigned> overload_=0;
  // Each cause has a single writer (only output is updated in render()).
  // Read the complete breakdown only after joining the renderer.
  struct {unsigned waiting=0,history=0,worker=0,output=0,imu=0,joint=0;} drops_;
  Json replaced_=Json::array();
  unsigned deferred_scans_=0;
  bool reference_submitted_=false;
  double deferred_stamp_=-1.;
  unsigned input_=0,published_=0,imu_loss_=0,lost_=0,invalid_=0,matched_=0,predicted_=0;
  double peak_translation_=0.,peak_rotation_=0.,age_ms_=0.,max_age_ms_=0.,render_ms_=0.,points_=0.;
  rclcpp::Publisher<CloudMsg>::SharedPtr laser_out_;
  rclcpp::Publisher<ImuMsg>::SharedPtr imu_out_;
  rclcpp::Publisher<JointMsg>::SharedPtr joints_out_;
  rclcpp::Subscription<CloudMsg>::SharedPtr lidar_;
  rclcpp::Subscription<ImuMsg>::SharedPtr imu_;
  rclcpp::Subscription<JointMsg>::SharedPtr joints_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::jthread worker_;
};
} // namespace sentry::fixture

int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<sentry::fixture::Relay>());
  rclcpp::shutdown();
  return 0;
}
