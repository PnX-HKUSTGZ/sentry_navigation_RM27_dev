#include "sentry/cloud_input.hpp"
#include "sentry/body_echo.hpp"
#include "sentry/estimator.hpp"
#include "sentry/scan_pair.hpp"
#include <gtest/gtest.h>
#include <cstring>
#include <random>

using namespace sentry;
namespace {
using Msg=sensor_msgs::msg::PointCloud2;
using Field=sensor_msgs::msg::PointField;

template<class T>
void write(Msg& m,int i,int pos,T v){
  std::memcpy(m.data.data()+m.point_step*i+pos,&v,sizeof(v));
}
Msg packet(std::string field,uint8_t type){
  Msg m;
  m.header.frame_id="left_mid360";
  m.header.stamp.sec=1798284155;
  m.header.stamp.nanosec=123456789;
  m.height=1;m.width=4;m.point_step=22;m.row_step=88;
  m.data.resize(m.row_step);
  for(int i=0;i<4;++i){
    auto& f=m.fields.emplace_back();
    f.name=i==3 ? field : std::string(1,'x'+i);
    f.count=1;f.datatype=i==3 ? type : Field::FLOAT32;
    f.offset=i==3 ? 14 : 4*i;
    write(m,i,0,float(i+1));
  }
  return m;
}

TEST(CloudInput, FrozenSnapshotUnchanged){
  auto m=packet("time",Field::FLOAT32);
  for(int i=0;i<4;++i) write(m,i,14,1.e-9f);
  TimedScan s;
  ASSERT_EQ(decodeCloud(m,s),CloudError::none);
  EXPECT_FALSE(s.rolling());
  EXPECT_TRUE(s.offsets.empty());
  EXPECT_DOUBLE_EQ(s.end(),s.start);
  EXPECT_TRUE(deskew(s,{},{}));
  ASSERT_EQ(s.points.size(),4u);
  for(int i=0;i<4;++i) EXPECT_EQ(s.points[i],Eigen::Vector3f(i+1,0,0));
}
TEST(CloudInput, LivoxDualChecksPackedMetadataAndRemovesDriverRotationExactlyOnce){
  auto m=packet("timestamp",Field::FLOAT64);
  m.point_step=26;m.row_step=26*m.width;m.data.assign(m.row_step,0);
  m.fields.back().offset=18;
  const InputConvention input{true,kPi/6};
  EXPECT_STREQ(input.imuFrame(),"livox_frame");
  EXPECT_STREQ(InputConvention{}.imuFrame(),"imu_link");
  const V3 raw(0.,1.,0.);
  const V3 rotated(0.,std::sqrt(.75),.5);
  auto native=input.nativeImu({5.,rotated,-rotated});
  EXPECT_NEAR((native.omega-raw).norm(),0.,1.e-12);
  EXPECT_NEAR((native.acc+raw).norm(),0.,1.e-12);
  for(const auto& key:{"intensity","tag","line"}){
    auto& f=m.fields.emplace_back();
    f.name=key;
    f.datatype=f.name=="intensity"?Field::FLOAT32:Field::UINT8;
    f.offset=f.name=="intensity"?12:f.name=="tag"?16:17;
    f.count=1;
  }
  for(int i=0;i<4;++i){
    write(m,i,4,float(rotated.y()));
    write(m,i,8,float(rotated.z()));
    write(m,i,16,uint8_t(i==2?0x20:i==1?0x10:0));
    write(m,i,17,uint8_t(i==3?4:3));
    write(m,i,18,double(1798284155123456789ll+33333333*i));
  }
  TimedScan s;
  ASSERT_EQ(decodeCloud(m,s,.07,input),CloudError::none);
  ASSERT_EQ(s.points.size(),2u);
  EXPECT_NEAR((s.points[0].cast<double>()-raw).norm(),0.,1.e-7);
  EXPECT_NEAR(s.duration,.1,3.e-7); // filtered last return still marks the packet end
  EXPECT_NEAR(s.offsets.back(),1./30.,3.e-7);
  m.fields.back().offset=16;
  EXPECT_EQ(decodeCloud(m,s,.07,input),CloudError::layout);
  m.fields.pop_back();
  EXPECT_EQ(decodeCloud(m,s,.07,input),CloudError::layout);
  EXPECT_EQ(decodeCloud(packet("offset_time",Field::UINT32),s,.07,input),CloudError::clock);
  EXPECT_THROW((InputConvention{true,NAN}.nativeFromDriver()),std::invalid_argument);
}
TEST(CloudInput, UnsortedUnalignedClocksAndLastReturnMasked){
  for(int variant=0;variant<3;++variant){
    auto m=variant==0?packet("time",Field::FLOAT32):
          variant==1?packet("offset_time",Field::UINT32):packet("timestamp",Field::FLOAT64);
    int i=0;
    for(uint32_t ns:{20000000u,100000000u,0u,50000000u}){
      if(variant==0) write(m,i,14,ns*1.e-9f);
      if(variant==1) write(m,i,14,ns);
      if(variant==2) write(m,i,14,double(1798284155123456789ll+ns));
      ++i;
    }
    write(m,1,0,std::numeric_limits<float>::quiet_NaN());
    TimedScan s;
    ASSERT_EQ(decodeCloud(m,s),CloudError::none);
    ASSERT_EQ(s.offsets.size(),3u);
    EXPECT_NEAR(s.duration,.1,3.e-7);
    EXPECT_NEAR(s.offsets[0],.02,3.e-7);
    EXPECT_NEAR(s.offsets[1],0.,3.e-7);
    EXPECT_NEAR(s.offsets[2],.05,3.e-7);
    EXPECT_EQ(s.points[2].x(),4.);
  }
}
TEST(CloudInput, RejectMissingInvalidOrAmbiguousTime){
  TimedScan s;
  auto m=packet("time",Field::FLOAT32);
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  for(int i=0;i<4;++i) write(m,i,14,1.e-9f);
  EXPECT_EQ(decodeCloud(m,s,.07),CloudError::clock);
  write(m,1,14,1.e-4f);
  EXPECT_EQ(decodeCloud(m,s,.07),CloudError::clock);
  for(float x:{-1.f,.121f,1000000.f,std::numeric_limits<float>::quiet_NaN()}){
    write(m,2,14,x);
    EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
    EXPECT_TRUE(s.points.empty());
  }
  m=packet("timestamp",Field::FLOAT64);
  write(m,0,14,1798284155.123);
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  m=packet("offset_time",Field::UINT32);
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  write(m,3,14,100000000u);
  m.fields.push_back(m.fields.back());
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  m.fields.pop_back();
  m.fields.back().offset=0xffffffff;
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  m.fields.pop_back();
  EXPECT_EQ(decodeCloud(m,s),CloudError::clock);
  m.data.pop_back();
  EXPECT_EQ(decodeCloud(m,s),CloudError::layout);
}
TEST(CloudInput, AnOutlierDoesNotTurnAStuckClockIntoASweep){
  auto m=packet("offset_time",Field::UINT32);
  m.width=1024;m.row_step=m.point_step*m.width;m.data.resize(m.row_step);
  for(int i=0;i<1024;++i) write(m,i,0,2.f);
  write(m,1023,14,100000000u);
  TimedScan scan;
  ASSERT_EQ(decodeCloud(m,scan,.07),CloudError::clock);
  for(int i=1;i<10;++i) write(m,i,14,10000000u*unsigned(i));
  EXPECT_EQ(decodeCloud(m,scan,.07),CloudError::clock);
  // Empty ranges spread over all ten bins are not timing evidence.
  for(int i=0;i<512;++i){
    write(m,i,0,0.f);
    write(m,i,14,200000u*unsigned(i));
  }
  EXPECT_EQ(decodeCloud(m,scan,.07),CloudError::clock);
  for(int i=0;i<1024;++i) write(m,i,0,2.f);
  for(int i=0;i<1024;++i) write(m,i,14,100000u*unsigned(i));
  EXPECT_EQ(decodeCloud(m,scan,.07),CloudError::none);
}
TEST(ImuInput, ALeverArmRequiresOneWarmupAfterEachGap){
  ImuCalibration calibration;
  calibration.imu_in_laser.p=V3(.02,0.,0.);
  ImuAdapter sensor(calibration);
  Imu sample{1.,V3::Zero(),9.81*V3::UnitZ()};
  EXPECT_FALSE(sensor.convert(sample));
  EXPECT_EQ(sensor.warmups(),1u);
  sample.t+=.005;
  EXPECT_TRUE(sensor.convert(sample));
  EXPECT_FALSE(sensor.convert(sample));
  EXPECT_EQ(sensor.warmups(),1u);
  sample.t+=.060;
  EXPECT_FALSE(sensor.convert(sample));
  EXPECT_EQ(sensor.warmups(),2u);
  sample.t+=.005;
  EXPECT_TRUE(sensor.convert(sample));
}
TEST(ImuInput, UnitBiasFrameClockAndLeverArm){
  ImuCalibration c;
  c.imu_in_laser={V3(.016,-.04,.026),rz(.3)};
  c.scale=9.81;c.gyro_bias=V3(.01,0.,.02);c.acc_bias=V3(-.03,.015,-.08);
  c.clock_offset=-.002;
  ImuAdapter convert(c);
  for(int i=0;i<20;++i){
    const V3 w(0.,0.,2.4+3.*i*.005),alpha(0.,0.,3.);
    const V3 force(1.,.8,9.81);
    const V3 d=c.imu_in_laser.p;
    const V3 acc=force+alpha.cross(d)+w.cross(w.cross(d));
    const Q r=c.imu_in_laser.q.conjugate();
    Imu raw{1.002+.005*i,r*w+c.gyro_bias,(r*acc+c.acc_bias)/9.81};
    auto sample=convert.convert(raw);
    if(!i){EXPECT_FALSE(sample);continue;}
    ASSERT_TRUE(sample);
    EXPECT_NEAR(sample->t,1.+.005*i,1.e-12);
    EXPECT_LT((sample->omega-w).norm(),1.e-10);
    EXPECT_LT((sample->acc-force).norm(),1.e-10);
    EXPECT_FALSE(convert.convert(raw));
  }
  convert.clear();
  EXPECT_FALSE(convert.convert({1.,V3::Zero(),V3::UnitZ()}));
  c.scale=0.;
  EXPECT_THROW(ImuAdapter{c},std::invalid_argument);
  c.scale=1.;
  c.clock_offset=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(ImuAdapter{c},std::invalid_argument);
}
TEST(Deskew, NeverBridgeMissingImuOrPartialScan){
  TimedScan scan{.001,.1,{Eigen::Vector3f(2,4,0),Eigen::Vector3f(6,1,0)},{0.f,.1f}};
  const auto original=scan.points;
  std::vector<Imu> a;
  for(int i=0;i<=21;++i) a.push_back({i*.005,V3(0,0,2),V3(0,0,9.81)});
  EXPECT_FALSE(deskew(scan,std::span(a).subspan(1),{}));
  EXPECT_FALSE(deskew(scan,std::span(a).first(21),{}));
  std::swap(a[3],a[4]);
  EXPECT_FALSE(deskew(scan,a,{}));
  std::swap(a[3],a[4]);
  a.erase(a.begin()+3,a.begin()+10);
  EXPECT_FALSE(deskew(scan,a,{}));
  scan.offsets.pop_back();
  EXPECT_FALSE(deskew(scan,a,{}));
  EXPECT_EQ(scan.points,original);
}

TEST(Deskew, FastYawKeepsMillimetreAccuracyAcrossShortPacketLoss){
  std::vector<Imu> m;
  for(double t:{0.,.03,.06,.09,.10}) m.push_back({t,V3(0,0,8.),V3(0,0,9.81)});
  TimedScan scan{0.,.10,{},{}};
  for(int i=0;i<=100;++i){
    scan.offsets.push_back(.001f*i);
    scan.points.emplace_back((rz(-.008*i)*V3(10.,0.,0.)).cast<float>());
  }
  ASSERT_TRUE(deskew(scan,m,InertialState{.1,Pose{V3::Zero(),rz(.8)},V3::Zero()}));
  for(const auto& p:scan.points) EXPECT_LT((p.cast<double>()-rz(-.8)*V3(10.,0.,0.)).norm(),.00055);
}

TEST(Standstill, IndependentScanPairPreservesCreepAndRejectsCoasting){
  Cloud scene;
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j){
    scene.emplace_back(.07*i,.07*j,-.6);
    scene.emplace_back(.07*i,-1.35,.07*j+.8);
    scene.emplace_back(1.54,.07*i,.07*j+.8);
  }
  const Pose a{V3(5.,3.,.05),rz(-.7)},p=a*mount(.08),r=mount(.089);
  const auto observe=[&](double speed,double spin){
    const Pose b{a.p+V3(.5*speed,0.,0.),a.q*rz(spin)};
    const Pose delta=(b*r).inverse()*p;
    Cloud now;
    for(const auto& x:scene) now.push_back((delta*x.cast<double>()).cast<float>());
    return registerPair(scene,p,now,a*r);
  };
  const auto stationary=observe(0.,0.);
  const auto v=stationary.slowVelocity(a,r,.5);
  ASSERT_TRUE(v);
  EXPECT_LT(v->norm(),.0001);
  const auto creep=observe(.010,0.).slowVelocity(a,r,.5);
  ASSERT_TRUE(creep);
  EXPECT_NEAR(creep->x(),.010,.0006);
  EXPECT_FALSE(observe(.031,0.).slowVelocity(a,r,.5));
  EXPECT_FALSE(observe(0.,.05).slowVelocity(a,r,.5));
  EXPECT_FALSE(stationary.slowVelocity(a,r,1.2));
  auto weak=stationary;
  weak.planar=.003;
  EXPECT_FALSE(weak.slowVelocity(a,r,.5));
  weak=stationary;
  weak.pairs=199;
  EXPECT_FALSE(weak.slowVelocity(a,r,.5));
  weak=stationary;
  weak.residual=.024;
  EXPECT_FALSE(weak.slowVelocity(a,r,.5));
  EXPECT_FALSE(stationary.slowVelocity(a,r,.349));
}

TEST(Standstill, RockingCannotConcealUnobservableOrInconsistentMotion){
  const Pose origin{V3(-4.,1.,.08),rz(.3)};
  const Pose old_arm=mount(.011),arm=mount(.009);
  PairMatch a,b;
  for(auto* m:{&a,&b}){
    m->pairs=850;m->planar=.046;m->residual=.012;m->horizontal_info=22.;m->support=.72;
  }
  const Pose delta{V3(.004,0.,0.),Q(Eigen::AngleAxisd(.006,V3::UnitY()))};
  a.pose=origin*delta*arm;
  b.pose=origin*delta.inverse()*old_arm;
  auto agrees=[&]{return BrakingViews::agreesAtRest(a,b,origin,old_arm,arm,.5);};
  ASSERT_TRUE(agrees());
  b.horizontal_info=0.;
  EXPECT_FALSE(agrees());
  b.horizontal_info=22.;
  b.pose=origin*old_arm;
  EXPECT_FALSE(agrees());
  b.pose=origin*delta*old_arm;
  EXPECT_FALSE(agrees());
  b.pose=origin*delta.inverse()*old_arm;
  a.pose.p.x()+=.006;
  EXPECT_FALSE(agrees());
}

// The independent test trajectory gives each ray a different pose. Derive
// gyro and specific force by differentiation, never by the code under test.
Pose rig(double t,bool moving){
  const double yaw=2.4*t+3.5*t*t;
  Pose base{V3::Zero(),rz(yaw)};
  if(moving){
    base.p=V3(2.35*t+.5*t*t,.6*t-1.8*t*t,.4*t+.1*t*t);
    base.q=base.q*Eigen::AngleAxisd(.22+1.1*t,V3::UnitY())*
        Eigen::AngleAxisd(.05*std::sin(t*9.),V3::UnitX());
  }
  return base*mount(.4+.7*t);
}

InertialState exact(double t,bool moving){
  const double h=1.e-5;
  const V3 v=(rig(t+h,moving).p-rig(t-h,moving).p)/(2*h);
  return {t,rig(t,moving),v};
}

Imu measure(double t,bool moving){
  const double h=1.e-5;
  const auto a=rig(t-h,moving),b=rig(t,moving),c=rig(t+h,moving);
  const V3 rate=(a.q.conjugate()*c.q).vec()/h;
  const V3 acc=(a.p-2.*b.p+c.p)/(h*h)+V3(0.,0.,9.81);
  return {t,rate,b.q.conjugate()*acc};
}

void movingWall(bool motion){
  TimedScan s{.002,.100,{},{}};
  std::vector<Imu> samples;
  for(int i=0;i<22;++i) samples.push_back(measure(i*.005,motion));
  const auto end=exact(s.end(),motion);
  std::mt19937 rng(27);
  std::uniform_real_distribution<double> f(0.,1.);
  std::vector<V3> targets;
  double raw=0.,corrected=0.,peak=0.;
  for(int i=0;i<12288;++i){
    const double dt=s.duration*f(rng);
    const Pose pose=rig(s.start+dt,motion);
    // Ray intersection with the plane x=6.
    const V3 ray=pose.q*V3(1.,f(rng)*.7-.35,f(rng)*.36-.18);
    const V3 target=pose.p+ray*((6.-pose.p.x())/ray.x());
    targets.push_back(target);
    s.points.push_back((pose.inverse()*target).cast<float>());
    s.offsets.push_back(float(dt));
    raw+=(end.sensor*s.points.back().cast<double>()-target).squaredNorm();
  }
  const auto start=Clock::now();
  ASSERT_TRUE(deskew(s,samples,motion?std::optional(end):std::nullopt));
  const auto ms=elapsed(start)*1000.;
  for(size_t i=0;i<targets.size();++i){
    const V3 delta=end.sensor*s.points[i].cast<double>()-targets[i];
    corrected+=delta.squaredNorm();
    peak=std::max(peak,delta.norm());
  }
  raw=std::sqrt(raw/targets.size());corrected=std::sqrt(corrected/targets.size());
  std::cout<<"trajectory="<<(motion?"sloped":"pivot")<<" raw_xyz_rmse_m="<<raw
           <<" deskew_xyz_rmse_m="<<corrected<<" max_m="<<peak<<" cpu_ms="<<ms<<std::endl;
  EXPECT_GT(raw,.5);
  EXPECT_LT(corrected,.001);
  EXPECT_LT(peak,.002);
}
TEST(Deskew, SpinBeforeMapLock){movingWall(false);}
TEST(Deskew, AcceleratingAcrossGrade){movingWall(true);}
} // namespace
TEST(BodyEcho, RemoveBodyBeforeWarpWithoutMaskingDoorway){
  const auto scanner=mount(0.).inverse();
  const BodyEcho neutral(0.,0.);
  auto classify=[&](double x,double y,double z){
    return neutral.identify((scanner*V3(x,y,z)).cast<float>(),.020);
  };
  EXPECT_EQ(classify(-.27,-.16,.02),Echo::chassis);
  EXPECT_EQ(classify(-.12,.11,.16),Echo::yaw);
  EXPECT_EQ(classify(.26,.00,.12),Echo::roll);
  EXPECT_EQ(classify(0.,.35,.08),Echo::outside);
  EXPECT_EQ(classify(.35,.00,.08),Echo::outside);
  EXPECT_EQ(classify(0.,.05,.173),Echo::outside);
  EXPECT_EQ(classify(.20,.04,.173),Echo::outside);
  EXPECT_EQ(classify(.31,.31,.065),Echo::outside);
}
TEST(BodyEcho, RigidLinkCoordinatesFollowMeasuredJoints){
  const BodyEcho a(.1,.6),b(-.4,1.2);
  const V3 chassis(.28,-.21,.02);
  V3 point=mount(.1).inverse()*chassis;
  const auto carried=a.carry(point,Echo::chassis,b);
  EXPECT_LT((mount(-.4)*carried-chassis).norm(),1.e-9);
  const V3 target=mount(0.).inverse()*V3(.25,-.14,.20);
  EXPECT_LT((b.carry(a.carry(target,Echo::roll,b),Echo::roll,a)-target).norm(),1.e-9);
  EXPECT_LT((a.carry(point,Echo::yaw,b)-point).norm(),1.e-9);
}
