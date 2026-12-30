#include "rolling.hpp"
#include "burst.hpp"
#include <gtest/gtest.h>

namespace sentry::fixture {
namespace {
// Analytical room with three planes. No generated poses or map data enter
// the fixture. Only the synthetic range samples and gyro / force are given.
Pose trajectory(double t){
  return {V3(.30*t,0.,.35),rz(4.*t)*mount(0.).q};
}
TimedScan packet(double t){
  TimedScan frame{t,0.,{},{}};
  const Pose local=trajectory(t).inverse();
  for(int i=-37;i<=37;++i) for(int j=0;j<36;++j){
    for(const auto& p:{V3(3.,.05*i,.04*j),V3(2.+.05*i,2.,.04*j),V3(2.+.05*i,-2.,.04*j)})
      frame.points.push_back((local*p).cast<float>());
  }
  return frame;
}
std::vector<Imu> measurements(){
  std::vector<Imu> imu;
  for(int i=0;i<=32;++i){
    const Q inverse=trajectory(i*.005).q.conjugate();
    imu.push_back({i*.005,inverse*V3(0.,0.,4.),inverse*V3(0.,0.,9.81)});
  }
  return imu;
}
double error(const TimedScan& cloud){
  double sum=0;
  for(const auto& v:cloud.points){
    const V3 p=trajectory(cloud.end())*v.cast<double>();
    const double d=std::min(std::abs(p.x()-3.),std::abs(std::abs(p.y())-2.));
    sum+=d*d;
  }
  return std::sqrt(sum/cloud.points.size());
}
TEST(SensorModel, WarpUsesOnlyMeasuredMotionAndMatchesAnIndependentRoom){
  const auto imu=measurements();
  for(bool center:{false,true}){
    auto conditions=Conditions::profile("rolling");
    conditions.centered=center;
    RollingScanner sensor(conditions,1234);
    EXPECT_FALSE(sensor.add(packet(0.),imu,{},{}));
    auto output=sensor.add(packet(.1),imu,{},{});
    ASSERT_TRUE(output);
    ASSERT_TRUE(output->paired);
    auto& cloud=output->scan;
    ASSERT_GT(cloud.points.size(),1500u);
    ASSERT_EQ(cloud.offsets.size(),cloud.points.size());
    EXPECT_NEAR(cloud.start,center?.05:0.,1.e-9);
    EXPECT_NEAR(cloud.duration,.100,1.e-9);
    EXPECT_NEAR(output->rotation,.4,.0001);
    EXPECT_GT(error(cloud),.08);
    ASSERT_TRUE(deskew(cloud,imu,InertialState{cloud.end(),trajectory(cloud.end()),V3(.30,0.,0.)}));
    EXPECT_LT(error(cloud),.006);
  }
}
TEST(SensorModel, NoInventedScanAcrossAClockOrMeasurementGap){
  const auto imu=measurements();
  RollingScanner missing(Conditions::profile("field"),103);
  EXPECT_FALSE(missing.add(packet(0.),imu,{},{}));
  EXPECT_FALSE(missing.add(packet(.10),std::span(imu).first(18),{},{}));
  EXPECT_FALSE(missing.add(packet(.30),imu,{},{}));
  RollingScanner centered(Conditions::profile("centered"),103);
  EXPECT_FALSE(centered.add(packet(0.),imu,{},{}));
  EXPECT_FALSE(centered.add(packet(.1),std::span(imu).first(22),{},{}));
  EXPECT_THROW(Conditions::profile("unknown"),std::invalid_argument);
}
TEST(SensorModel, FieldConfigDoesNotAffectOrdinaryProfiles){
  Burst none("driver","");
  EXPECT_FALSE(none);
  const auto driver=none.conditions("driver"),stress=none.conditions("stress");
  EXPECT_EQ(driver.returns,18432u);
  EXPECT_DOUBLE_EQ(driver.imu_loss,.005);
  EXPECT_DOUBLE_EQ(driver.encoder_period,.01);
  EXPECT_DOUBLE_EQ(driver.encoder_delay,.008);
  EXPECT_DOUBLE_EQ(driver.laser_delay,.003);
  EXPECT_EQ(driver.skip_every,0u);
  EXPECT_EQ(stress.returns,7680u);
  EXPECT_EQ(stress.skip_every,53u);
  EXPECT_DOUBLE_EQ(stress.imu_loss,.025);
  EXPECT_DOUBLE_EQ(stress.laser_delay,.032);
  EXPECT_THROW(Burst("stress","never-opened.json"),std::invalid_argument);
}
TEST(SensorModel, BurstKeepsBothEndpointsAndUsesAgeFromFirstPoint){
  auto plan=nlohmann::json::parse(R"({
    "mode":"blocked","returns":22528,"imu_extra_s":0.0005,"lidar_age_s":0.102,
    "first_slot":10,"last_slot":19,"lidar_slots":[[12,0.65],[14,0.59]],
    "imu_gaps":[[1.0,1.5,1.524],[1.5,2.455,2.481]]})");
  Burst trace(plan);
  ASSERT_TRUE(trace);
  EXPECT_DOUBLE_EQ(trace.conditions("driver").imu_loss,0.);
  EXPECT_DOUBLE_EQ(*trace.laser(.95),1.052);
  EXPECT_FALSE(trace.laser(1.05));
  EXPECT_DOUBLE_EQ(*trace.laser(1.25),1.90);
  EXPECT_DOUBLE_EQ(*trace.laser(1.45),2.04);
  EXPECT_FALSE(trace.laser(1.55));
  EXPECT_DOUBLE_EQ(*trace.laser(2.05),2.152);
  std::vector<double> released;
  for(int i=0;i<=292;++i){
    const double t=.998+i*.005;
    if(auto at=trace.imu(t,t+.0023)) released.push_back(*at);
  }
  ASSERT_EQ(released.size(),4u);
  EXPECT_DOUBLE_EQ(released[1],1.524);
  EXPECT_DOUBLE_EQ(released[2],2.481);
  EXPECT_EQ(trace.completed(),2u);
  plan["imu_gaps"][1][0]=1.4;
  EXPECT_THROW(Burst{plan},std::invalid_argument);
  plan["imu_gaps"][1][0]=1.5;
  plan["lidar_slots"][1][1]=.1;
  EXPECT_THROW(Burst{plan},std::invalid_argument);
}
TEST(SensorModel, PipelinedExposureRequiresTheFinalMeasurements){
  const auto imu=measurements();
  const auto driver=Conditions::profile("driver");
  auto render=[&](bool complete,bool pipelined){
    RollingScanner sensor(driver,19);
    EXPECT_FALSE(sensor.add(packet(0.),imu,{},{}));
    if(!pipelined) return sensor.add(packet(.1),imu,{},{});
    return sensor.add(packet(.1),std::span(imu).first(28),{},{},[&]()->std::optional<SweepEnd>{
      if(!complete) return {};
      return SweepEnd{imu,{}};
    });
  };
  EXPECT_FALSE(render(false,true));
  auto a=render(true,true),b=render(true,false);
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->scan.points,b->scan.points);
  EXPECT_EQ(a->scan.offsets,b->scan.offsets);
}
TEST(SensorModel, OpticalHoldIsBoundedAndDoesNotInventDeliveredSamples){
  auto conditions=Conditions::profile("driver");
  conditions.after_snapshot=.070;
  conditions.optical_hold=.0075;
  conditions.select_visible=true;
  auto render=[&](size_t last){
    auto imu=measurements();
    for(size_t k=imu.size();k<=35;++k){
      auto next=imu.back();
      next.t=k*.005;
      imu.push_back(next);
    }
    RollingScanner sensor(conditions,93);
    EXPECT_FALSE(sensor.add(packet(0.),imu,{},{}));
    return sensor.add(packet(.1),std::span(imu).first(30),{},{},[&]()->std::optional<SweepEnd>{
      return SweepEnd{{imu.begin(),imu.begin()+last+1},{}};
    });
  };
  EXPECT_FALSE(render(32));
  auto a=render(33),b=render(34);
  ASSERT_TRUE(a && b);
  EXPECT_NEAR(a->held,.005,1.e-8);
  EXPECT_EQ(b->held,0.);
  EXPECT_NEAR(a->scan.start,.070,1.e-8);
  EXPECT_NEAR(a->scan.end(),.170,1.e-8);
  EXPECT_EQ(a->scan.points,b->scan.points);
  EXPECT_EQ(a->scan.offsets,b->scan.offsets);
}
TEST(SensorModel, ReplayingTheSameSeedPreservesMeasurementErrors){
  const auto imu=measurements();
  auto render=[&](int seed){
    RollingScanner sensor(Conditions::profile("sparse"),seed);
    sensor.add(packet(0.),imu,{},{});
    return sensor.add(packet(.10),imu,{},{});
  };
  const auto a=render(7),b=render(7),c=render(42);
  ASSERT_TRUE(a && b && c);
  EXPECT_GT(a->scan.points.size(),900u);
  EXPECT_LE(a->scan.points.size(),4096u);
  EXPECT_EQ(a->scan.points,b->scan.points);
  EXPECT_EQ(a->scan.offsets,b->scan.offsets);
  EXPECT_NE(a->scan.points,c->scan.points);
  InertialSensor one(Conditions::profile("stress"),221),two(Conditions::profile("stress"),221);
  int complete=0;
  for(const auto& input:imu){
    auto x=one.measure(input),y=two.measure(input);
    ASSERT_EQ(bool(x),bool(y));
    if(!x) continue;
    ++complete;
    EXPECT_DOUBLE_EQ(x->t,y->t);
    EXPECT_EQ(x->omega,y->omega);
    EXPECT_EQ(x->acc,y->acc);
    EXPECT_NEAR(x->acc.norm(),1.,.15);
  }
  EXPECT_GT(complete,24);
}
} // namespace
} // namespace sentry::fixture
