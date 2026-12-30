#pragma once
#include "rolling.hpp"
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>

namespace sentry::fixture {
// This optional schedule acts on transmission only. The scanner always
// sees the uninterrupted simulated measurements, even during a blackout.
class Burst {
 public:
  Burst(const std::string& profile,const std::string& path){
    if(path.empty()) return;
    if(profile!="driver") throw std::invalid_argument("field trace requires driver");
    std::ifstream input(path);
    configure(nlohmann::json::parse(input));
  }
  explicit Burst(const nlohmann::json& plan){configure(plan);}
  explicit operator bool()const{return !name.empty();}
  Conditions conditions(const std::string& profile)const{
    auto c=Conditions::profile(profile);
    if(*this){
      c.returns=returns_;
      c.select_visible=visible_;
      c.after_snapshot=after_;
      c.optical_hold=hold_;
      c.imu_loss=0.;  // No independent losses on top of the recorded gaps.
    }
    return c;
  }
  std::optional<double> imu(double sample,double stamp){
    // Select the closest available 200 Hz sample. Keeping the endpoint
    // of a gap also keeps the beginning of the next gap in a burst.
    if(next_<gaps_.size()){
      const auto& g=gaps_[next_];
      if(sample>=g.end-.0025){
        ++next_;
        return std::max(stamp,g.arrival);
      }
      if(sample>g.begin+.0025) return {};
    }
    return stamp+imu_extra_;
  }
  std::optional<double> laser(double start)const{
    const int slot=std::lround((start-.050)*10.);
    if(slot>=first_ && slot<=last_){
      const auto it=ages_.find(slot);
      if(it==ages_.end()) return {};
      return start+it->second;
    }
    // Header age includes the entire 100 ms sweep. Never add these
    // latencies to the end of the scan.
    return start+laser_age_;
  }
  size_t completed()const{return next_;}
  std::string name;
 private:
  struct Gap {double begin,end,arrival;};
  void configure(const nlohmann::json& plan){
    name=plan.at("mode");
    returns_=plan.at("returns");
    imu_extra_=plan.at("imu_extra_s");
    laser_age_=plan.at("lidar_age_s");
    after_=plan.value("after_snapshot_s",.050);
    hold_=plan.value("optical_hold_s",0.);
    visible_=plan.value("select_visible",false);
    if(!(after_>=.050 && after_<=.085 && hold_>=0. && hold_<=.008))
      throw std::invalid_argument("invalid optical timeline");
    if(name.empty() || returns_<1024 || returns_>69120 || !(imu_extra_>=0. && imu_extra_<.01)
       || !(laser_age_>=.1 && laser_age_<=.12)) throw std::invalid_argument("field trace parameters");
    for(const auto& row:plan.at("imu_gaps")){
      Gap g{row.at(0),row.at(1),row.at(2)};
      if(!(g.begin>0. && g.end>g.begin && g.arrival>=g.end && g.arrival<g.end+.2) ||
         (!gaps_.empty() && (g.begin<gaps_.back().end || g.arrival<=gaps_.back().arrival)))
        throw std::invalid_argument("unordered IMU schedule");
      gaps_.push_back(g);
    }
    first_=plan.at("first_slot");last_=plan.at("last_slot");
    double previous=0.;
    for(const auto& row:plan.at("lidar_slots")){
      int slot=row.at(0);
      double age=row.at(1);
      if(slot<first_ || slot>last_ || !(age>=.1 && age<1.) ||
          slot*.1+age<=previous || !ages_.emplace(slot,age).second)
        throw std::invalid_argument("unordered lidar schedule");
      previous=slot*.1+age;
    }
    if(first_<=last_ && (ages_.empty() || previous>=(last_+1)*.1+laser_age_))
      throw std::invalid_argument("overlapping lidar recovery");
  }
  int first_=0,last_=-1;
  size_t next_=0;
  unsigned returns_=0;
  double imu_extra_=0.,laser_age_=0.;
  double after_=.050,hold_=0.;
  bool visible_=false;
  std::vector<Gap> gaps_;
  std::map<int,double> ages_;
};
} // namespace sentry::fixture
