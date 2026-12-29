#pragma once
#include "sentry/estimator.hpp"

namespace sentry {

// A conservative live overlay for a single training run. Only the traversal
// grid can change here. The registration volume remains an independent prior.
class OnlineMap {
 public:
  explicit OnlineMap(World& world);
  void observe(const Cloud& scan,const Motion& pose);
  // Call between updates outside a protected manoeuvre. True invalidates
  // the planner's cached costs. The caller must refresh those before use.
  bool apply(double time,const V2& body);
  int supported() const {return surveyed_;}
  int added() const {return added_;}
  int cleared() const {return cleared_;}
  int revisions() const {return revisions_;}
 private:
  struct Vote {
    uint16_t count=0,last=0;
    void see(uint16_t frame) {
      if(last!=frame){++count;last=frame;}
    }
  };
  struct Evidence {
    Vote floor,low,high,head,body,tall,overhang;
    float first_hit=-1;
    uint8_t bearings=0,free_bearings=0;
  };
  World& world_;
  std::vector<Evidence> data_;
  std::vector<uint8_t> eligible_;
  std::vector<uint8_t> anchored_;
  std::vector<std::vector<int>> isolated_;
  std::vector<int> possible_;
  uint16_t frames_=0,checked_=0;
  int surveyed_=0,added_=0,cleared_=0,revisions_=0;
  double last_=-1.,next_=0.;
};
}  // namespace sentry
