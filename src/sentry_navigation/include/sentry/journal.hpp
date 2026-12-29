#pragma once
#include "sentry/estimator.hpp"
#include <bit>

namespace sentry {
// Optional bounded diagnostic input. No ROS messages, goals, commands,
// orientation hints, estimated poses, world state or scoring data.
class Journal {
 public:
  explicit Journal(const Path& file,bool dense=false,bool stops=false,bool views=false)
      :dense_(dense),stops_(stops),views_(views) {
    if(int(dense)+int(stops)+int(views)>1)
      throw std::invalid_argument("choose one raw scan recording mode");
    static_assert(std::endian::native==std::endian::little);
    if(file.empty()) return;
    if(std::filesystem::exists(file)) throw std::runtime_error("journal already exists");
    stream_.open(file,std::ios::binary);
    if(!stream_) throw std::runtime_error("cannot open journal");
    stream_.write("RM27IN01",8);
  }
  bool recording() const {return stream_.is_open();}
  void write(const Imu& v){
    if(stream_.is_open()) line('i',std::array{v.t,v.omega.x(),v.omega.y(),v.omega.z(),v.acc.x(),v.acc.y(),v.acc.z()});
  }
  void write(const Joints& v){
    if(stream_.is_open()) line('j',std::array{v.t,v.yaw,v.roll,v.dyaw,v.droll});
  }
  // An action event changes only the sampling policy. No action, pose or
  // goal information is written into the sensor stream.
  void stopped(double t) {stop_=t;}
  void write(double t,const Cloud& raw,bool initialized,bool waiting_for_view=false){
    if(!stream_.is_open()) return;
    // By default only the points consumed by registration are retained
    // after acquisition. Short detector studies may retain all valid
    // returns. Once the dense budget is spent, revert to sampled frames.
    const auto bytes_in=12*raw.size();
    const bool burst=((stops_ && t>=stop_ && t<stop_+.85) || (views_ && waiting_for_view)) &&
                     extra_+bytes_in<=40*1024*1024;
    if(burst) extra_+=bytes_in;
    const bool sampled=initialized && !burst && (!dense_ || size_+bytes_in>=64*1024*1024);
    const Cloud selected=sampled?sampleScan(raw,.065,1700):Cloud{};
    const Cloud& data=sampled?selected:raw;
    static_assert(sizeof(Eigen::Vector3f)==12);
    const auto bytes=data.size()*12;
    if(!line(sampled?'s':'a',std::array{t,double(data.size())},bytes)) return;
    stream_.write(reinterpret_cast<const char*>(data.data()),bytes);size_+=bytes;
  }
 private:
  template<size_t N>
  bool line(char tag,const std::array<double,N>& data,size_t more=0) {
    if(size_+sizeof(data)+1+more>=96*1024*1024){
      stream_.put('!');stream_.close();return false;
    }
    stream_.put(tag);
    stream_.write(reinterpret_cast<const char*>(data.data()),sizeof(data));size_+=sizeof(data)+1;
    if(!stream_) throw std::runtime_error("diagnostic journal I/O");
    return true;
  }
  std::ofstream stream_;
  size_t size_=8,extra_=0;
  bool dense_,stops_,views_;
  double stop_=-1.;
};
}  // namespace sentry
