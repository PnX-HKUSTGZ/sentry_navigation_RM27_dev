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
