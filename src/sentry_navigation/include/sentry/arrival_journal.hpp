#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>

namespace sentry {
// Optional, passive evaluation stream. Timestamp the entrance to the
// subscriber callback, including packets rejected by the clock checks.
// No additional ROS subscriptions. Cap at about 18 minutes of 310 Hz.
class ArrivalJournal {
 public:
  void start(){
    file_.exceptions(std::ios::failbit|std::ios::badbit);
    file_.open("arrivals.bin",std::ios::binary);
    file_.write("RM27ARR1",8);
    enabled_=true;
  }
  explicit operator bool()const{return enabled_;}
  void imu(int64_t t,int64_t source){write(t,source,0,0);}
  void laser(int64_t t,int64_t source,const auto& m){
    // Decimation for comparison with archived raw_points only. Measure
    // the delivered packed driver layout before any navigation filters.
    if(m.point_step!=26 || m.height!=1 || m.width>360*192 ||
       m.width*26!=m.data.size()) return;
    uint32_t valid=0,kept=0;
    for(unsigned i=1;i<m.width;++i){
      const auto* p=m.data.data()+26*i;
      if(p[17]>=4 || (p[16]&0x30)>0x10 || ++valid%8) continue;
      float q[3];
      std::memcpy(q,p,sizeof(q));
      const double d2=q[0]*q[0]+q[1]*q[1]+q[2]*q[2];
      if(d2>=.36 && d2<=32.*32.) ++kept;
    }
    write(t,source,1,kept);
  }
  void control(int64_t t,bool trusted,bool published,bool active,const auto& v){
    const bool moving=v.linear.x!=0. || v.linear.y!=0. || v.angular.z!=0.;
    write(t,0,2,trusted+2*published+4*moving+8*active);
  }
 private:
  void write(int64_t t,int64_t source,uint32_t kind,uint32_t value){
    if(count_>=349524) return;
    struct Row {int64_t received,source;uint32_t kind,value;};
    static_assert(sizeof(Row)==24);
    const Row r{t,source,kind,value};
    file_.write(reinterpret_cast<const char*>(&r),sizeof(r));
    ++count_;
  }
  bool enabled_=false;
  unsigned count_=0;
  std::ofstream file_;
};
} // namespace sentry
