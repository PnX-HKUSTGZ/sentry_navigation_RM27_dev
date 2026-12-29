#include "sentry/survey.hpp"
#include "sentry/online_map.hpp"
#include <bit>

namespace sentry {
namespace {
constexpr size_t kMaximumFrames=1350;
constexpr size_t kPointsPerFrame=5200;
static_assert(std::endian::native==std::endian::little);
static_assert(sizeof(Eigen::Vector3f)==12);
}

Survey::Survey(const Path& folder):folder_(folder) {
  if(folder.empty()) return;
  std::filesystem::create_directories(folder);
  if(std::filesystem::exists(folder/"observations.bin") ||
     std::filesystem::exists(folder/"observations.part"))
    throw std::runtime_error("refusing to overwrite previous observations");
  file_.open(folder/"observations.part",std::ios::binary);
  if(!file_) throw std::runtime_error("cannot write survey");
  file_.write("RM27SV01",8);
  state_="MAPPING";
}

void Survey::observe(const Cloud& raw,const Motion& m,const std::vector<Track>& tracks,
                     double inliers,double innovation,OnlineMap* online) {
  if(!active() || frames_>=kMaximumFrames || inliers<.57 || innovation>.095) return;
  // Space out views of the same structure. Include a full revolution and
  // short stationary stops for calibrating repeatability and map coverage.
  if(t_>0 && (m.t-t_<.18 || (m.t-t_<1.5 && (m.base.p-last_.p).norm()<.23 &&
                              m.sensor.q.angularDistance(last_.q)<.53))) return;
  auto cloud=sampleScan(raw,.043,kPointsPerFrame);
  const auto r=m.sensor.q.toRotationMatrix();
  std::vector<std::pair<V2,double>> moving;
  for(const auto& o:tracks)
    if(!o.surface() && o.v.squaredNorm()>.11*.11)
      moving.emplace_back(o.position(m.t),(o.radius+.20)*(o.radius+.20));
  std::erase_if(cloud,[&](const auto& v){
    const V3 point=m.sensor.p+r*v.template cast<double>();
    if((point.head<2>()-m.base.xy()).squaredNorm()<.43*.43 ||
        point.z()<-.35 || point.z()>3.7) return true;
    // Keep newly observed fixed structures. Moving detections have a wider
    // exclusion region, including the unobserved back face of the target.
    for(const auto& [p,r2]:moving)
      if((p-point.head<2>()).squaredNorm()<r2) return true;
    return false;
  });
  if(cloud.size()<180) return;
  const auto& b=m.base;
  const auto joint=yaw(b.q.conjugate()*m.sensor.q);
  const std::array<double,12> header{m.t,double(cloud.size()),b.p.x(),b.p.y(),b.p.z(),
    b.q.x(),b.q.y(),b.q.z(),b.q.w(),joint,inliers,innovation};
  file_.write(reinterpret_cast<const char*>(header.data()),sizeof(header));
  file_.write(reinterpret_cast<const char*>(cloud.data()),12*cloud.size());
  if(!file_) {failed_=true;state_="WRITE_ERROR";return;}
  if(online) online->observe(cloud,m);
  t_=m.t;last_={m.base.p,m.sensor.q};points_+=cloud.size();
  if(++frames_==kMaximumFrames) state_="FULL";
}
bool Survey::finish(){
  if(!active() || !frames_) return false;
  file_.close();
  std::error_code ec;
  if(file_) std::filesystem::rename(folder_/"observations.part",folder_/"observations.bin",ec);
  failed_=!file_ || bool(ec);
  state_=failed_?"WRITE_ERROR":"SEALED";
  return !failed_;
}
} // namespace sentry
