#pragma once
#include "sentry/common.hpp"

namespace sentry {
// A speed servo can remember lateral force after a turn. In a busy
// landing we cannot keep a nonzero holding effort after handoff. Trim
// the last braking commands so the predicted coast and the measured
// stop both fit the original goal. Only motion estimates are used.
struct ArrivalDrift {
  V2 request,aim,coast;
  bool hold;
  // The planner projects some wall goals a few mm into free space. A
  // residual velocity towards the wall can then carry a corner out of
  // the swept envelope after we release the servo. Brake along the
  // projection normal only. Neither the projection nor the acceptance
  // radius is changed. A negative reserve can veto an early release.
  static std::optional<ArrivalDrift> edge(const V2& projection,const V2& error,
      const V2& velocity,const V2& previous,const V2& nominal,double delay,
      bool brake_only=false){
    const double offset=projection.norm();
    if(!(offset>=.010 && offset<=.024) || !error.allFinite() ||
       !velocity.allFinite() || !previous.allFinite() || !nominal.allFinite() ||
       !(delay>=0. && delay<=.020) || velocity.norm()>.74 || error.norm()>.17)
      return {};
    const V2 inward=projection/offset;
    const V2 coast=.14*velocity+delay*previous;
    const double reserve=(coast-error).dot(inward);
    if(reserve>=.013 || velocity.dot(inward)>.036) return {};
    double trim=std::clamp(4.5*(.013-reserve),0.,.070);
    if(brake_only){
      // With traffic nearby only remove drive into the wall. Do not
      // start a correction from rest or back into the approaching car.
      const double drive=-nominal.dot(inward);
      if(velocity.dot(inward)>=-.10 || drive<=.001 || nominal.norm()>.580001)
        return {};
      trim=std::min(trim,drive);
    }
    return ArrivalDrift{bounded(nominal+trim*inward,.58),error,coast,reserve<-.001};
  }
  static std::optional<ArrivalDrift> pick(const V2& error,const V2& velocity,
      const V2& previous,const V2& nominal,const V2& load,double age,double delay){
    if(!error.allFinite() || !velocity.allFinite() || !previous.allFinite() ||
       !nominal.allFinite() || !load.allFinite() || !(age>=.12 && age<.72) ||
       !(delay>=0. && delay<=.020) || velocity.norm()>.73 || error.norm()>.115 ||
       load.norm()<.029 || load.norm()>.154) return {};
    const V2 bias=bounded(load,.092);
    // At low speed most of the initial velocity is dissipated in
    // mass / Kp. A smaller offset persists until the velocity servo
    // releases its integral. Bound both terms and re-evaluate per tick.
    const V2 coast=.11*velocity+delay*previous+.42*bias;
    const V2 trim=bounded(-.27*bias,.018);
    const V2 correction=10.5*(error+trim)-.87*velocity-bias;
    const V2 request=bounded(nominal+bounded(correction-nominal,.26),.58);
    return ArrivalDrift{request,error+trim,coast,(error-coast).norm()>.025};
  }
};
} // namespace sentry
