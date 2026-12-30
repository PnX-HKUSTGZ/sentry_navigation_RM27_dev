// Evaluation only. Passively retain the frozen encoder stream for the
// separate CAD and hinge checks. This process never publishes or commands.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
using JointState=sensor_msgs::msg::JointState;
class Recorder final:public rclcpp::Node {
 public:
  Recorder():Node("sentry_joint_recorder"), file_(std::fopen("observer.native","wbx")) {
    static_assert(std::endian::native==std::endian::little && sizeof(double)==8);
    if(!file_ || std::setvbuf(file_.get(),nullptr,_IONBF,0) ||
       std::fwrite("RM27ENC1",1,8,file_.get())!=8)
      throw std::runtime_error("cannot start encoder recording");
    auto qos=rclcpp::SensorDataQoS();
    qos.keep_last(400);
    input_=create_subscription<JointState>("/joint_states",qos,[this](const JointState& m){
      const auto index=[&](const char* key){
        return size_t(std::find(m.name.begin(),m.name.end(),key)-m.name.begin());
      };
      const size_t y=index("gimbal_yaw_joint"),r=index("gimbal_roll_joint");
      if(std::max(y,r)>=std::min({m.name.size(),m.position.size(),m.velocity.size()})) return;
      const auto& stamp=m.header.stamp;
      const std::array<double,5> sample{stamp.sec+stamp.nanosec*1.e-9,
          m.position[y],m.position[r],m.velocity[y],m.velocity[r]};
      if(!std::all_of(sample.begin(),sample.end(),[](double x){return std::isfinite(x);}) ||
         sample.front()<=last_) throw std::runtime_error("invalid encoder sample");
      // Unbuffered writes let the passive evaluator consume a completed
      // prefix when a leg ends. No clock subscription or time conversion
      // from the host is needed. Use the original message stamp.
      if(8+(count_+1)*sizeof(sample)>32*1024*1024 ||
         std::fwrite(sample.data(),sizeof(sample),1,file_.get())!=1)
        throw std::runtime_error("encoder recording overflow or I/O error");
      ++count_;
      last_=sample.front();
    });
  }
 private:
  struct Close {void operator()(std::FILE* file) const {std::fclose(file);}};
  std::unique_ptr<std::FILE,Close> file_;
  double last_=-1.;
  size_t count_=0;
  rclcpp::Subscription<JointState>::SharedPtr input_;
};
}

int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{
    rclcpp::spin(std::make_shared<Recorder>());
    rclcpp::shutdown();
    return 0;
  }catch(const std::exception& e){
    std::fprintf(stderr,"%s\n",e.what());
    rclcpp::shutdown();
    return 1;
  }
}
