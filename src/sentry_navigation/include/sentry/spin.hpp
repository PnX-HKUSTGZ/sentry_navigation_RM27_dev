#pragma once
#include "sentry/common.hpp"

namespace sentry {
// Open-floor final turn, with a full swept envelope and an upright head.
// The frozen drive limits torque and has a finite response even when the
// requested yaw rate changes sign. Use measured chassis rate, never turret
// rate, both to choose the arc and to predict residual travel after braking.
struct ArrivalTurn {
  static double rate(double error,double omega,double hold){
    const double lead=.24*std::clamp(omega,-4.2,4.2);
    const double arc=wrap(error-lead)+lead;
    // At speed, the braking angle grows approximately with omega squared.
    // Blend back to the normal low-rate servo for the last few degrees.
    const double curved=24.*arc-1.68*omega-.46*omega*std::abs(omega);
    const double weight=std::clamp((std::abs(arc)+.28*std::abs(omega)-.06)/.17,0.,1.);
    return std::clamp(std::lerp(hold,curved,weight),-4.2,4.2);
  }
  static bool coastsToRest(double error,double omega){
    return std::abs(error-.115*omega)<.020;
  }
};

// Observe only time-aligned chassis attitude and rate (gyro minus turret rate).
// A moving sensor by itself cannot satisfy the spin contract.
class SpinMonitor {
 public:
  enum class State { untested, rotating, no_response };
  State state() const {return state_;}
  // A previous turn can end while the chassis is reversing its rotation.
  // Use a complete window of this manoeuvre before starting the turret
  // independently in a place where the chassis has room to turn.
  bool failedSince(double begin) const {
    return state_==State::no_response && window_start_>=begin-.02;
  }
  const char* label() const {
    switch(state_){
      case State::rotating: return "ROTATING";
      case State::no_response: return "NO_YAW_RESPONSE";
      default: return "UNTESTED";
    }
  }
  void resetWindow() { since_=-1; }
  void observe(double t,double previous_command,double heading,double rate) {
    if(!std::isfinite(t+previous_command+heading+rate) ||
       std::abs(previous_command)<.65 || previous_command*requested_<0 ||
       t<last_t_ || t-last_t_>.12) resetWindow();
    if(since_<0){
      since_=t; requested_=previous_command; last_t_=t; last_heading_=heading;
      integrated_=change_=demand_=0.;
      return;
    }
    const double dt=t-last_t_;
    integrated_+=rate*dt;
    change_+=wrap(heading-last_heading_);
    demand_+=previous_command*dt;
    last_t_=t;last_heading_=heading;requested_=previous_command;
    if(t-since_>=.46 && std::abs(demand_)>.25) {
      const bool verified=change_/demand_>.22 && integrated_/demand_>.22 &&
                          std::abs(integrated_-change_)<.18;
      window_start_=since_;
      state_=verified ? State::rotating : State::no_response;
      resetWindow();
    }
  }
 private:
  State state_=State::untested;
  double since_=-1,window_start_=-1,last_t_=-1,last_heading_=0,requested_=0;
  double integrated_=0,change_=0,demand_=0;
};
}  // namespace sentry
