#pragma once
#include "sentry/perception.hpp"

namespace sentry {
class OnlineMap;
// The survey journal contains *only* sensor observations and estimated poses.
// It has an explicit keyframe and size budget. No bag, TF stream or image data.
class Survey {
 public:
  explicit Survey(const Path& folder);
  void observe(const Cloud& raw,const Motion& pose,const std::vector<Track>& tracks,
               double inliers,double innovation,OnlineMap* online=nullptr);
  bool finish();
  bool active() const {return file_.is_open() && !failed_;}
  size_t frames() const {return frames_;}
  size_t points() const {return points_;}
  const std::string& state() const {return state_;}
 private:
  Path folder_;
  std::ofstream file_;
  Pose last_{};
  size_t frames_=0,points_=0;
  bool failed_=false;
  double t_=-1;
  std::string state_="OFF";
};
} // namespace sentry
