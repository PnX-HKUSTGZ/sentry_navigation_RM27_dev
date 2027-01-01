#include "sentry/parking_strip.hpp"
#include <algorithm>
#include <cmath>

namespace sentry {
// The rear corner is often clipped just before a departure. Estimate
// the original front, rear and centroid independently so a single bad
// corner cannot mask the onset. Only the last dense, contiguous half
// second is used. This signal may trigger withdrawal, never clearance.
ParkingStrip::Closing ParkingStrip::onset(const Track& o,const Sample& now,
                                           const V2& axis,const V2& anchor){
  const auto baseline=history_;
  const auto& prev=baseline.back();
  if(now.count<320 || now.right-now.left<.26){
    history_={};
    return {};
  }
  if(now.t-prev.t<.055 || now.t-prev.t>.15) history_={};
  std::move(history_.begin()+1,history_.end(),history_.begin());
  history_.back()=now;
  const double offset=now.measured-anchor.dot(axis);
  if(baseline.front().t<0. || now.t-prev.t<.055 || now.t-prev.t>.15 ||
     !o.parked() || o.departing || o.measured.observations<6 ||
     offset<=.018 || offset>=.16 || (o.last_measurement-o.anchor).dot(axis)<=.018 ||
     o.last_step.dot(axis)<=.012 || now.front-prev.front<=.014) return {};
  auto spread=[&](double Sample::*field){
    double lo=now.*field,hi=lo;
    for(const auto& p:baseline){
      lo=std::min(lo,p.*field);hi=std::max(hi,p.*field);
    }
    return hi-lo;
  };
  if(std::min(spread(&Sample::left),spread(&Sample::right))>=.012) return {};
  auto median=[&](auto value){
    std::array<double,5> x;
    std::transform(baseline.begin(),baseline.end(),x.begin(),value);
    std::sort(x.begin(),x.end());
    return x[2];
  };
  const double f=median([](const Sample& p){return p.front;});
  const double b=median([](const Sample& p){return p.back;});
  const double c=median([](const Sample& p){return p.measured;});
  const double df=now.front-f,db=now.back-b;
  if(df<=.023 || db<=.017 || df+db<=.052 || now.measured-c<=.023 ||
     std::min(df,db)<=.36*std::max(df,db) || std::max(df,db)>=.125 ||
     df<=3.*median([&](const Sample& p){return std::abs(p.front-f);}) ||
     db<=1.5*median([&](const Sample& p){return std::abs(p.back-b);})) return {};
  return {std::clamp(.5*(df+db)/(now.t-prev.t),.25,1.12),offset};
}

ParkingStrip::Closing ParkingStrip::observe(const Track& o,const V2& axis,double wall,const V2& anchor){
  const auto& s=o.strip;
  const V2 span=s.high-s.low;
  const int k=std::abs(axis.x())>.5?0:1;
  const int j=1-k;
  if(s.observations<12 || o.split_axis>=0 || o.unseen || o.id<=0 || o.hits<8 ||
     !span.allFinite() || span[k]<.40 || span[k]>.75 || span[j]<.095 || span[j]>.76 ||
     std::abs((o.p-anchor)[j])>.29 || o.stamp<=last_.t){
    *this={};return {};
  }
  const auto point=[&](double x){return axis[k]*x;};
  const Sample now{o.stamp,std::max(point(s.high[k]),point(s.low[k])),
                   std::min(point(s.high[k]),point(s.low[k])),s.low[j],s.high[j],s.observations,
                   o.last_measurement.dot(axis)};
  const auto a=first_,b=last_;
  first_=last_;last_=now;
  const double advance=motion_.advance(o.profile,axis,o.stamp);
  if(auto launch=onset(o,now,axis,anchor);launch.speed>0.) return launch;
  // The nearest raw return is noisy. A previously quiet face can
  // already be approaching in multiple independent strips before
  // either box edge exceeds the full-view envelope. Use a bounded
  // start-from-rest estimate for the existing closing-face veto.
  if(advance>0. && o.shapeKnown() && o.hits>=12 && o.measured.observations>=6 &&
     o.returnSweep(o.stamp).isZero() && now.t>b.t && now.front>=b.front-.006 &&
     o.brake_hint.dot(axis)>=0. && std::abs((o.p-anchor).dot(axis))<.060){
    advance_stamp_=o.stamp;advance_=advance;
    return {std::clamp(2.*advance/(now.t-b.t),.20,1.12),advance};
  }
  if(a.t<0. || b.t-a.t<.055 || b.t-a.t>.15 || now.t-b.t<.055 || now.t-b.t>.15 ||
     std::abs((a.front+a.back)/2.-anchor.dot(axis))>.14) return {};
  const double u=b.front-a.front,v=now.front-b.front;
  const double s1=b.back-a.back,s2=now.back-b.back;
  const double shift=now.front-wall;
  const double center=(now.front+now.back)/2.-anchor.dot(axis);
  // Dense side views can show a real launch before the new front
  // clears the union of all parked returns. Require motion at both
  // ends and an almost fixed transverse edge on every scan. This is
  // evidence for a short withdrawal only, never for a clear goal.
  const auto spread=[](double x,double y,double z){
    return std::max({x,y,z})-std::min({x,y,z});
  };
  const double edge=std::min(spread(a.left,b.left,now.left),spread(a.right,b.right,now.right));
  // After two stable wide views, the first displacement of both
  // ends and the measured centre can already consume a large part
  // of the clearance. A common lateral edge rules out a pivot crop.
  if(std::min({a.count,b.count,now.count})>=420 && edge<=.005 &&
     std::min({a.right-a.left,b.right-b.left,now.right-now.left})>.39 &&
     std::abs(u)<.017 && std::abs(s1)<.023 &&
     v>=.022 && s2>=.020 && v+s2>=.047 && std::max(v,s2)<.086 &&
     std::abs(v-s2)<.021 && std::abs(o.last_step.dot(axis)-.5*(v+s2))<.008 &&
     o.last_step.dot(axis)>.021 && (o.last_measurement-anchor).dot(axis)>.025 &&
     center>.024 && center<.16 && shift>=.010 && shift<=.17)
    return {std::clamp(.5*(v+s2)/(now.t-b.t),.25,1.12),center};
  // When the side has just come back into view, the previous
  // trailing edge can move outwards as the crop opens. Accept a
  // launch only if the front kept advancing, both edges now advance
  // together and the raw centroid corroborates this last step.
  if(std::min({a.count,b.count,now.count})>=320 && edge<=.0045 &&
     u>=.007 && u<.040 && v>=.019 && v<.086 && u+v>=.030 &&
     s1>-.024 && s1<.020 && s2>=.026 && s2<.087 &&
     std::abs(v-s2)<.031 && s1+s2>=.015 && std::abs(u+v-s1-s2)<.026 &&
     o.last_step.dot(axis)>.020 && (o.last_measurement-anchor).dot(axis)>.021 &&
     center>=.021 && center<=.15 && shift>=.010 && shift<=.15)
    return {std::clamp(.5*(v+s2)/(now.t-b.t),.25,1.12),center};
  // A cropped side can show faster motion at the trailing edge.
  // Accept a smaller final front step only when both steps at both
  // ends agree in sign, and the trailing edge clears the noise band.
  const bool paired=u>=.009 && v>=.010 && s1>=.010 && s2>=.017 &&
      u+v+s1+s2>=.060 && edge<=.004;
  if(std::min({a.count,b.count,now.count})>=180 && edge<=.006 &&
     std::min({u,v,s1,s2})>=-.004 && std::max({u,v,s1,s2})<=.09 &&
     u+v>=.024 && s1+s2>=.008 && u+v+s1+s2>=.038 && (v>=.014 || paired) && v+s2>=.030 &&
     std::abs(u+v-s1-s2)<=.039 && std::abs(v+s2-u-s1)<=.080 &&
     center>=.013 && center<=.19 && shift>=-.012 && shift<=.20)
    return {std::clamp(.5*(u+v+s1+s2)/(now.t-a.t),.20,1.12),center};
  // When the far corner leaves the scan, the measured centre moves
  // sideways. Check both ends along the original normal, registered
  // to a common lateral edge. A newly clipped rear corner can shift
  // back on the first exposure. It must advance with the front on
  // the next one. Never apply this evidence to a widening return.
  const double wa=a.right-a.left,wb=b.right-b.left,wc=now.right-now.left;
  if(std::min({a.count,b.count,now.count})>=340 && edge<.006 &&
     wa>.28 && wa-wb>.025 && wb-wc>.035 && wc>=.145 && wc<=.32 &&
     u>=.002 && u<=.035 && s1>-.023 && s1<.035 &&
     v>=.012 && s2>=.016 && v+s2>=.033 && u+v>.019 && std::max(v,s2)<.080 &&
     std::abs(v-s2)<.016 && center>.015 && center<.16 && shift>-.012 && shift<.17){
    // Use the same bounded launch-from-rest estimate as a rigid face.
    return {std::clamp((v+s2)/(now.t-b.t),.20,1.12),center};
  }
  if(std::min({wa,wb,wc})>=.37 ||
     edge>=.030) return {};
  if(u<.009 || v<.017 || s1<.006 || s2<.012 || u+v<.044 || s1+s2<.036 ||
     std::max({u,v,s1,s2})>.115 || std::abs(u-s1)>.027 || std::abs(v-s2)>.027 ||
     std::abs(u+v-s1-s2)>.030 || shift<.026 || shift>.25 ||
     center<.036) return {};
  return {std::clamp(.5*(u+v+s1+s2)/(now.t-a.t),.20,1.12),shift};
}
void ApproachFace::observe(const ParkedApproach& face,const Track& o,const V2& p,double t){
  const int k=face.axis,j=1-k;
  const auto& raw=o.strip;
  const auto reject=[&]{*this={};};
  if(k<0 || k>1 || std::abs(face.sign)!=1 || face.id<=0 || face.id!=o.id ||
     !o.shapeKnown() || o.unseen || o.split_axis>=0 || o.hits<20 ||
     o.measured.observations<5 || o.box.observations<5 || raw.observations<950 ||
     !o.brake_hint.isZero() || !(o.last_step.norm()<.019) ||
     !std::isfinite(t+o.stamp+o.moving_stamp) || t<o.stamp || t-o.stamp>.15 ||
     (o.moving_stamp>=0. && o.stamp-o.moving_stamp<=Track::return_time) ||
     !p.allFinite() || !raw.low.allFinite() || !raw.high.allFinite() ||
     !(face.margin(o,p,t)>=.16)) return reject();
  const V2 size=raw.high-raw.low;
  if(size[k]<.035 || size[k]>.13 || size[j]<.55 || size[j]>.78 ||
     std::abs(p[j]-.5*(raw.low[j]+raw.high[j]))>.080) return reject();
  const double range=face.sign*p[k];
  if(id_!=o.id || axis_!=k || sign_!=face.sign || o.stamp<last_ ||
     o.stamp-last_>.15 || range>previous_+.018 ||
     (raw.low-reference_.low).cwiseAbs().maxCoeff()>.018 ||
     (raw.high-reference_.high).cwiseAbs().maxCoeff()>.018){
    id_=o.id;axis_=k;sign_=face.sign;reference_=raw;
    start_=previous_=range;views_=1;first_=last_=o.stamp;
  } else if(o.stamp>last_){
    last_=o.stamp;previous_=range;++views_;
  }
}

bool ApproachFace::matches(const ParkedApproach& face,const Track& o,const V2& p) const {
  return id_>0 && id_==face.id && id_==o.id && axis_==face.axis && sign_==face.sign &&
         last_==o.stamp && views_>=10 && last_-first_>=.88 &&
         start_-sign_*p[axis_]>=.11;
}

// A remote occupancy reservation is not a second observation in the
// current scan. It must still veto release. Keep counting independent
// views of the stationary face while the distant patch is outstanding.
bool HeadOnDwell::ready(const ParkedApproach& face,const std::vector<Track>& tracks,
                        const V2& p,double brake,double t,const ApproachFace& history){
  const Track* observed=nullptr;
  for(const auto& o:tracks){
    if(o.id==face.id && !observed) observed=&o;
    else if(!o.unseen || o.id==face.id || o.id<=0 || !o.p.allFinite() ||
            !(o.radius>0. && t>=o.stamp && t-o.stamp<=o.lifetime() &&
              (o.p-p).norm()>3.+kRadius+o.radius)){
      *this={};
      return false;
    }
  }
  if(!observed){*this={};return false;}
  const bool confirmed=stationary(face,*observed,p,brake,t,&history);
  return confirmed && tracks.size()==1;
}

bool HeadOnDwell::stationary(const ParkedApproach& face,const Track& o,const V2& p,
                            double brake,double t,const ApproachFace* history){
  const int k=face.axis,j=1-k;
  const auto& raw=o.strip;
  const auto& seen=o.measured;
  const auto reject=[this](){*this={};return false;};
  if(k<0 || k>1 || face.id<=0 || face.id!=o.id || std::abs(face.sign)!=1 ||
     !o.shapeKnown() || o.unseen || o.split_axis>=0 || o.hits<12 ||
     !o.brake_hint.isZero() || !(o.last_step.norm()<.019) ||
     !std::isfinite(brake+t+o.stamp+o.moving_stamp) || brake<0. || o.stamp<brake ||
     t<o.stamp || t-o.stamp>.15 || o.stamp<last_ ||
     (o.moving_stamp>=0. && o.stamp-o.moving_stamp<=Track::return_time) ||
     ((seen.observations<8 || o.box.observations<8) &&
      !(history && history->matches(face,o,p))) || raw.observations<500 ||
     !seen.low.allFinite() || !seen.high.allFinite() ||
     !raw.low.allFinite() || !raw.high.allFinite() ||
     !p.allFinite() || !(face.margin(o,p,t)>=.14)) return reject();

  const V2 extent=seen.high-seen.low,size=raw.high-raw.low;
  const auto front=[&](const Track::Bounds& b){
    return face.sign>0?b.high[k]:-b.low[k];
  };
  // Require both transverse corners and the same close edge as the
  // earlier full views. A cropped side cannot replace a frontal scan.
  if(extent.minCoeff()<.40 || extent.maxCoeff()>.83 || size[k]<.035 || size[k]>.15 ||
     size[j]<.50 || size[j]<.84*extent[j] ||
     std::abs(p[j]-.5*(raw.low[j]+raw.high[j]))>.085 ||
     std::abs(front(raw)-front(seen))>.038 ||
     std::abs(raw.low[j]-seen.low[j])>.085 || std::abs(raw.high[j]-seen.high[j])>.085)
    return reject();
  if(id_!=o.id || axis_!=k || sign_!=face.sign || first_<brake ||
     o.stamp-last_>.15 || (raw.low-reference_.low).cwiseAbs().maxCoeff()>.018 ||
     (raw.high-reference_.high).cwiseAbs().maxCoeff()>.018 ||
     front(raw)-front(reference_)>.010){
    id_=o.id;axis_=k;sign_=face.sign;
    reference_=raw;first_=last_=o.stamp;views_=1;
    return false;
  }
  if(o.stamp>last_){++views_;last_=o.stamp;}
  return views_>=5 && last_-first_>=.38;
}
} // namespace sentry
