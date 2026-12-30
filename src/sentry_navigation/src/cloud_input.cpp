#include "sentry/cloud_input.hpp"
#include <bit>
#include <cstring>

namespace sentry {
namespace {
using Field=sensor_msgs::msg::PointField;
template<typename T>
T load(const uint8_t* p){
  T value;
  std::memcpy(&value,p,sizeof(T));
  return value;
}
}

Eigen::Matrix3d InputConvention::nativeFromDriver() const{
  if(!(std::abs(driver_roll_rad)<=kPi)) throw std::invalid_argument("invalid driver_roll_rad");
  return Eigen::AngleAxisd(-driver_roll_rad,V3::UnitX()).toRotationMatrix();
}

Imu InputConvention::nativeImu(const Imu& sample) const{
  if(!driver_roll_rad) return sample;
  const auto r=nativeFromDriver();
  return {sample.t,r*sample.omega,r*sample.acc};
}

CloudError decodeCloud(const sensor_msgs::msg::PointCloud2& m,TimedScan& result,
                       double minimum_exposure,const InputConvention& input){
  static_assert(std::endian::native==std::endian::little);
  result={};
  if(m.header.frame_id!="left_mid360" || m.is_bigendian || m.point_step<12 ||
     m.height!=1 || m.width>360*192 || uint64_t(m.width)*m.point_step!=m.row_step ||
     m.row_step!=m.data.size() || m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000u)
    return CloudError::layout;
  const int64_t stamp=int64_t(m.header.stamp.sec)*1000000000+m.header.stamp.nanosec;
  int xyz=0,extra=0;
  const Field* time=nullptr;
  for(const auto& f:m.fields){
    if(f.name=="x" || f.name=="y" || f.name=="z"){
      const int i=f.name[0]-'x';
      if(f.datatype!=Field::FLOAT32 || f.count!=1 || f.offset!=4u*i || (xyz&(1<<i)))
        return CloudError::layout;
      xyz|=1<<i;
    }else if(f.name=="time" || f.name=="offset_time" || f.name=="timestamp"){
      const bool relative=f.name=="time" && f.datatype==Field::FLOAT32;
      const bool offset=f.name=="offset_time" && f.datatype==Field::UINT32;
      const bool absolute=f.name=="timestamp" && f.datatype==Field::FLOAT64;
      if(time || f.count!=1 || (!relative && !offset && !absolute) ||
         f.offset<12 || f.offset>m.point_step-(absolute?8u:4u))
        return CloudError::clock;
      time=&f;
    }else if(input.livox_dual){
      // Driver2's dual PointCloud2 is packed: reflectivity, two bytes
      // of return metadata and a non-aligned 64-bit timestamp at byte 18.
      const int bit=f.name=="intensity"?1:f.name=="tag"?2:f.name=="line"?4:0;
      if(!bit || (extra&bit) || f.count!=1 || f.offset!=(bit==1?12u:bit==2?16u:17u) ||
         f.datatype!=(bit==1?Field::FLOAT32:Field::UINT8)) return CloudError::layout;
      extra|=bit;
    }
  }
  if(xyz!=7) return CloudError::layout;
  if(!time) return CloudError::clock;
  if(input.livox_dual){
    if(time->name!="timestamp" || time->offset!=18) return CloudError::clock;
    if(extra!=7 || m.point_step!=26) return CloudError::layout;
  }
  const Eigen::Matrix3f native=input.nativeFromDriver().cast<float>();
  TimedScan out;
  out.start=stamp*1.e-9;
  out.points.reserve(m.width);
  out.offsets.reserve(m.width);
  double lo=1.,hi=0.;
  std::array<size_t,1+size_t(maxExposure*100.)> bins{};
  for(size_t i=0;i<m.width;++i){
    const uint8_t* p=m.data.data()+i*m.point_step;
    const auto field=p+time->offset;
    double dt;
    if(time->datatype==Field::FLOAT32) dt=load<float>(field);
    else if(time->datatype==Field::UINT32) dt=load<uint32_t>(field)*1.e-9;
    else {
      // Livox driver2 dual PointCloud2: absolute nanoseconds in a double.
      // Epoch values may round by up to 128 ns in either direction.
      const double ns=load<double>(field)-double(stamp);
      if(!(ns>=-256. && ns<=maxExposure*1.e9+256.)) return CloudError::clock;
      dt=std::clamp(ns*1.e-9,0.,maxExposure);
    }
    if(!(dt>=0. && dt<=maxExposure+1.e-9)) return CloudError::clock;
    lo=std::min(lo,dt);
    hi=std::max(hi,dt);  // keep the original packet end even when the last return is blind
    // Match the four-line MID360 return mask in the archived frontend.
    if(input.livox_dual && (p[17]>=4 || (p[16]&0x30)>0x10)) continue;
    Eigen::Vector3f point;
    std::memcpy(point.data(),p,12);
    const float d2=point.squaredNorm();
    if(d2>.145f*.145f && d2<32*32){
      if(minimum_exposure>0.) ++bins[size_t(dt*100.)];
      if(input.driver_roll_rad!=0.) point=native*point;
      out.points.push_back(point);
      out.offsets.push_back(float(dt));
    }
  }
  if(out.points.empty()) return CloudError::empty;
  if(time->datatype==Field::FLOAT32 && hi==lo && hi==double(1.e-9f) && minimum_exposure==0.){
    // Explicit Gazebo snapshot sentinel, never spread it over a sweep.
    out.offsets.clear();
  }else{
    if(hi-lo<std::max(1.e-6,minimum_exposure)) return CloudError::clock;
    // Non-returns can define the exposure boundary, but cannot prove
    // timing diversity. A few individually timestamped points among
    // thousands of duplicates must not qualify a frozen packet clock.
    if(minimum_exposure>=.070 && m.width>=256){
      const size_t support=std::max<size_t>(2,out.points.size()/100);
      if(std::count_if(bins.begin(),bins.end(),[&](size_t n){return n>=support;})<6)
        return CloudError::clock;
    }
    out.duration=std::min(hi,maxExposure);
  }
  result=std::move(out);
  return CloudError::none;
}
} // namespace sentry
