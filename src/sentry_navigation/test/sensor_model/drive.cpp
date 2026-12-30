// Evaluation only. Delay the navigator's velocity stream outside Gazebo.
// No feedback, pose, joint, sensor or model access. The observer records
// commands on the original /cmd_vel side, after the delay.
#include <geometry_msgs/msg/twist.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <chrono>
#include <deque>
#include <fstream>

namespace {
using Twist=geometry_msgs::msg::Twist;
class DriveDelay final:public rclcpp::Node {
 public:
  DriveDelay():Node("sentry_drive_delay"),delay_ms_(declare_parameter<int>("delay_ms",0)){
    if(!get_parameter("use_sim_time").as_bool() || delay_ms_<1 || delay_ms_>40)
      throw std::invalid_argument("requires simulated time and 1..40 ms delay");
    output_=create_publisher<Twist>("/cmd_vel",1);
    const auto receive=[this](const Twist& msg,const rclcpp::MessageInfo* info){
      const auto stamp=now().nanoseconds();
      if(stamp<=0) return;
      // In a field run record the last nine arrivals, enough for the entire
      // bounded FIFO plus the triggering sample. Never use these wall or DDS
      // timestamps for delivery, expiry, control or the scoring clock.
      if(info){
        using namespace std::chrono;
        auto& item=arrivals_[arrival_count_++%arrivals_.size()];
        const auto& rmw=info->get_rmw_message_info();
        item={stamp,rmw.source_timestamp,rmw.received_timestamp,
              duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count()};
        // A bridge can deliver several simulated ticks between two wall
        // callbacks. Service commands already due at this ROS time before
        // enqueuing the new one, without relaxing either age or FIFO depth.
        flush(stamp);
      }
      if(!queue_.empty() && queue_.back().first>stamp) stop(stamp,"clock_reset");
      else if(queue_.size()>=8) stop(stamp,"overflow");
      queue_.emplace_back(stamp,msg);
    };
    if(declare_parameter<bool>("field_timing",false)){
      input_=create_subscription<Twist>("/transfer/drive",5,
          [receive](const Twist& msg,const rclcpp::MessageInfo& info){receive(msg,&info);});
      timer_=rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(.001),
          [this](){if(!queue_.empty()) flush(now().nanoseconds());});
    }else{
      input_=create_subscription<Twist>("/transfer/drive",5,[receive](const Twist& msg){receive(msg,nullptr);});
      timer_=create_wall_timer(std::chrono::milliseconds(1),
          [this](){if(!queue_.empty()) flush(now().nanoseconds());});
    }
  }
  ~DriveDelay() override{
    std::ofstream("drive_delay.json")<<nlohmann::json{
      {"delay_ms",delay_ms_},{"forwarded",count_},{"moving",moving_},{"expired",expired_},
      {"dropped_motion",dropped_motion_},{"dropped_stop",dropped_stop_},{"events",events_},
      {"mean_delay_ms",total_ms_/std::max(1u,count_)},{"max_delay_ms",peak_ms_}}.dump(2)<<'\n';
  }
 private:
  void stop(int64_t now_ns,const char* reason){
    double linear=0.,angular=0.;
    for(const auto& entry:queue_){
      const auto& cmd=entry.second;
      const double v=std::hypot(cmd.linear.x,cmd.linear.y),w=std::abs(cmd.angular.z);
      if(v>0. || w>0.) ++dropped_motion_;
      else ++dropped_stop_;
      linear=std::max(linear,v);
      angular=std::max(angular,w);
    }
    // Retain a bounded diagnostic sample even during a long transport
    // outage. Discarding a zero command still invalidates the latency test.
    if(events_.size()<8){
      events_.push_back({{"reason",reason},{"t",now_ns*1.e-9},
                         {"age_ms",(now_ns-queue_.front().first)*1.e-6},
                         {"queued",queue_.size()},{"linear_mps",linear},{"angular_radps",angular}});
      if(arrival_count_){
        using namespace std::chrono;
        const auto base=arrivals_[(arrival_count_-1)%arrivals_.size()];
        auto& event=events_.back();
        event["since_rx_ms"]=duration<double,std::milli>(steady_clock::now().time_since_epoch()-
                                                       nanoseconds(base.wall)).count();
        // Some RMWs do not supply a receive timestamp. Null distinguishes
        // that situation from zero latency.
        const auto relative=[](int64_t a,int64_t b)->nlohmann::json{
          if(a<=0 || b<=0) return nullptr;
          return (a-b)*1.e-6;
        };
        const size_t n=std::min(arrival_count_,arrivals_.size());
        for(size_t i=arrival_count_-n;i<arrival_count_;++i){
          const auto& a=arrivals_[i%arrivals_.size()];
          event["recent_ms"].push_back({{"sim",relative(a.sim,base.sim)},
                                       {"source",relative(a.source,base.source)},
                                       {"received",relative(a.received,base.received)},
                                       {"wall",relative(a.wall,base.wall)}});
        }
      }
    }
    queue_.clear();
    output_->publish(Twist{});
    ++expired_;
  }
  void flush(int64_t t){
    if(queue_.empty()) return;
    if(t<queue_.front().first){stop(t,"clock_reset");return;}
    if(t-queue_.front().first>65000000){stop(t,"stale");return;}
    while(!queue_.empty() && t-queue_.front().first>=delay_ms_*1000000){
      const auto& [when,msg]=queue_.front();
      const double ms=(t-when)*1.e-6;
      peak_ms_=std::max(peak_ms_,ms);total_ms_+=ms;
      ++count_;
      if(std::hypot(msg.linear.x,msg.linear.y)>.001) ++moving_;
      output_->publish(msg);
      queue_.pop_front();
    }
  }
  const int delay_ms_;
  struct Arrival {int64_t sim,source,received,wall;};
  std::array<Arrival,9> arrivals_{};
  size_t arrival_count_=0;
  unsigned count_=0,moving_=0,expired_=0;
  unsigned dropped_motion_=0,dropped_stop_=0;
  nlohmann::json events_=nlohmann::json::array();
  double total_ms_=0.,peak_ms_=0.;
  std::deque<std::pair<int64_t,Twist>> queue_;
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<Twist>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace

int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<DriveDelay>());
  rclcpp::shutdown();
  return 0;
}
