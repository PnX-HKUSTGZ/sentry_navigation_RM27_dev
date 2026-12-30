#pragma once
#include "sentry/estimator.hpp"
#include <bit>

namespace sentry {
// Independent, bounded geometric replay for discontinuities. No odometry,
// action data or simulator pose. Retain only the first four fresh checks.
class ViewJournal {
 public:
  void write(bool fresh,double anchor,double t,double yaw,const Cloud& cloud,
             const std::vector<float>& times){
    if(times.size()!=(fresh?0:cloud.size()) ||
       !std::all_of(times.begin(),times.end(),ExposureEdges::valid))
      throw std::invalid_argument("invalid view times");
    // This bounded diagnostic describes one interruption only. Do not
    // mix later anchors or append delayed scans after current ones.
    if(!out_.is_open() && !fresh) anchor_=anchor;
    if(anchor!=anchor_ || (fresh && !out_.is_open()) || (!fresh && fresh_)) return;
    if(fresh && ++fresh_>4) return;
    const size_t bytes=cloud.size()*12+times.size()*sizeof(float);
    if(written_+bytes+33>16*1024*1024) return;
    if(!out_.is_open()){
      out_.exceptions(std::ios::failbit|std::ios::badbit);
      if(std::filesystem::exists("gap_views.bin")) throw std::runtime_error("gap journal exists");
      out_.open("gap_views.bin",std::ios::binary);
      out_.write("RM27GAP2",8);
    }
    out_.put(fresh?'f':'d');
    const double header[]={anchor,t,yaw,double(cloud.size())};
    out_.write(reinterpret_cast<const char*>(header),sizeof(header));
    static_assert(sizeof(Cloud::value_type)==12);
    out_.write(reinterpret_cast<const char*>(cloud.data()),cloud.size()*12);
    if(!fresh) out_.write(reinterpret_cast<const char*>(times.data()),times.size()*sizeof(float));
    written_+=bytes+33;
  }
 private:
  std::ofstream out_;
  double anchor_=-1.;
  size_t written_=8;
  int fresh_=0;
};

// Optional bounded diagnostic input. No ROS messages, goals, commands,
// orientation hints, estimated poses, world state or scoring data.
class Journal {
 public:
  explicit Journal(const Path& file,bool dense=false,bool stops=false,bool views=false,bool timed=false)
      :dense_(dense),stops_(stops),views_(views),timed_(timed) {
    if(int(dense)+int(stops)+int(views)+int(timed)>1)
      throw std::invalid_argument("choose one raw scan recording mode");
    static_assert(std::endian::native==std::endian::little);
    if(file.empty()) return;
    if(std::filesystem::exists(file)) throw std::runtime_error("journal already exists");
    stream_.open(file,std::ios::binary);
    if(!stream_) throw std::runtime_error("cannot open journal");
    stream_.write(timed_?"RM27TM01":"RM27IN01",8);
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
  // Only the opt-in rolling journal retains the complete, pre-mask,
  // pre-deskew cloud. Both formats store normalized IMU samples.
  void write(const TimedScan& v){
    if(!timed_ || !stream_.is_open()) return;
    if(!v.rolling() || v.offsets.size()!=v.points.size())
      throw std::invalid_argument("timed recording needs per-return timestamps");
    const size_t n=v.points.size();
    if(!line('r',std::array{v.start,double(n),v.duration},16*n)) return;
    stream_.write(reinterpret_cast<const char*>(v.points.data()),12*n);
    stream_.write(reinterpret_cast<const char*>(v.offsets.data()),4*n);
    if(!stream_) throw std::runtime_error("timed journal I/O");
    size_+=16*n;
  }
  void write(double t,const Cloud& raw,bool initialized,bool waiting_for_view=false){
    if(timed_ || !stream_.is_open()) return;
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
  bool dense_,stops_,views_,timed_;
  double stop_=-1.;
};
}  // namespace sentry
