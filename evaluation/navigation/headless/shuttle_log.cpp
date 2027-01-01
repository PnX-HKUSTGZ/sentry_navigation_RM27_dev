// Passive offline observer. Same JSONL rows and topic QoS as fleet_log.py
// for one primary robot plus scripted shuttles. No command publishers.
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

using Odom = nav_msgs::msg::Odometry;
using Status = std_msgs::msg::String;
using Json = nlohmann::json;

struct Stream {
  size_t count = 0;
  double first = 0, last = 0, max_gap = 0;
  void sample(double t) {
    if (!count++) first = t;
    else max_gap = std::max(max_gap, t-last);
    last = t;
  }
};

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  std::ofstream log;
  log.exceptions(std::ios::badbit | std::ios::failbit);
  log.open(argv[1]);
  log << std::setprecision(17);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("fleet_observer",
      rclcpp::NodeOptions().enable_rosout(false));
  std::vector<Stream> streams(argc-1);
  std::vector<rclcpp::Subscription<Odom>::SharedPtr> subs;
  for (int i=0; i<argc-1; ++i) {
    const auto topic = i ? "/" + std::string(argv[i+1]) + "/odometry" :
                           "/ground_truth/odometry";
    subs.push_back(node->create_subscription<Odom>(topic, rclcpp::SensorDataQoS(),
      [&, i](Odom::ConstSharedPtr msg) {
        const auto &s = msg->header.stamp;
        const double t = s.sec + 1e-9*s.nanosec;
        const auto &p = msg->pose.pose.position;
        const auto &q = msg->pose.pose.orientation;
        const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
        streams[i].sample(t);
        log << '[' << i << ", " << t << ", " << p.x << ", " << p.y << ", " << yaw;
        if (i) log << ", " << p.z;
        log << "]\n";
      }));
  }
  auto status = node->create_subscription<Status>("/sentry/status", 10,
    [&](Status::ConstSharedPtr msg) {
      const auto s = Json::parse(msg->data);
      log << Json::array({0, s.at("t"), s.at("trusted"), s.at("why"),
                         s.value("pose", Json(nullptr)), s.at("tracks"), s.at("phase")}).dump()
          << '\n';
    });
  // Fail visibly if a missing plugin leaves a run without scoring data.
  auto check = node->create_wall_timer(std::chrono::seconds(30), [&] {
    for (size_t i=0; i<streams.size(); ++i)
      if (!streams[i].count)
        throw std::runtime_error("missing odometry for vehicle " + std::to_string(i));
  });
  rclcpp::spin(node);
  log.close();
  for (size_t i=0; i<streams.size(); ++i) {
    const auto &s = streams[i];
    std::cout << "vehicle=" << i << " samples=" << s.count
              << " first=" << s.first << " last=" << s.last
              << " max_gap_s=" << s.max_gap << '\n';
  }
  rclcpp::shutdown();
}
