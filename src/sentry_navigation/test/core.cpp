#include "sentry/navigator.hpp"
#include "sentry/survey.hpp"
#include "sentry/online_map.hpp"
#include <gtest/gtest.h>
#include <numeric>
#include <set>

namespace sentry {
namespace {
World hall(bool gate=false){
  World w;
  w.w=161; w.h=101; w.res=.05;w.origin={-4.025,-2.525};w.mode="reference";
  w.terrain.assign(w.w*w.h,{0.,5.,0.,0.});
  w.volume.res=.1; w.volume.origin={-5,-3,-1}; w.volume.dims={100,60,30};
  w.volume.nearest.assign(w.volume.dims.prod(),-1);
  w.volume.scores.assign(w.volume.dims.prod(),0);
  for(int i=0;i<w.w*w.h;++i){
    V2 p=w.center(i);
    auto& cell=w.terrain[i];
    if(i<w.w || i%w.w==0 || i%w.w==w.w-1 || i>=w.w*(w.h-1)) cell.blocked=1;
    if(gate && std::abs(p.x())<.18) {
      if(std::abs(p.y())>.38) cell.blocked=1;
      else cell.headroom=.26;
    }
  }
  if(gate) w.gates.push_back({V2::Zero(),V2::UnitX(),.35,.75,0.,.26});
  w.distances();
  return w;
}
Motion stationary(V2 xy,double yaw_value=0,double joint=0){
  Motion m;
  m.base={{xy.x(),xy.y(),kAxle},rz(yaw_value)};
  m.sensor=m.base*mount(joint);
  return m;
}
TEST(RouteHold, BrakeBrieflyForAnApproachingVehicleWithoutRenewingTheDeadline){
  Plan route,detour;
  route.crossing.emplace();route.crossing->gate=2;route.crossing->entry=V2::Zero();
  route.estimate=9.;
  detour=route;detour.points.push_back({V2(0.,1.),0.,0.});
  detour.crossing->gate=3;detour.estimate=14.;
  auto m=stationary({-1.80,0.},-kPi/2);
  m.velocity.x()=1.35;
  Track track{1,5,{-.50,-1.35},{0.,.46},.45,2.,1.5};
  RouteHold delay;
  EXPECT_FALSE(delay.wait(route,detour,stationary({-1.8,0.},kPi/2),{track},2.));
  EXPECT_FALSE(delay.wait(route,detour,m,{track},2.4));
  auto cheap=detour;cheap.estimate=10.;
  EXPECT_FALSE(delay.wait(route,cheap,m,{track},2.));
  auto stopped=track;stopped.v.setZero();
  EXPECT_FALSE(delay.wait(route,detour,m,{stopped},2.));
  ASSERT_TRUE(delay.wait(route,detour,m,{track},2.));
  EXPECT_FALSE(delay.safe(m,{},2.05));
  auto threat=track;threat.v=V2(-1.,1.);
  EXPECT_FALSE(delay.safe(m,{track,threat},2.05));
  m.velocity.setZero();
  track.stamp=3.3;track.p.y()=-.95;
  EXPECT_TRUE(delay.wait(route,detour,m,{track},3.3));
  EXPECT_FALSE(delay.wait(route,detour,m,{track},3.5));
  delay.clear();
  EXPECT_FALSE(delay.active());
  auto sideways=stationary({-1.65,0.},-3.0);
  EXPECT_TRUE(delay.wait(route,detour,sideways,{track},3.35));
  delay.clear();
  EXPECT_FALSE(delay.wait(route,detour,stationary({-1.65,0.},0.),{track},3.35));
}

TEST(VoxelSelection, KeepsFirstValidReturnInStreamOrder){
  const float bad=std::numeric_limits<float>::quiet_NaN();
  Cloud scan{{bad,0,0},{0,0,0},{33,0,0},{-32,0,0},{32,0,0},
             {-1.01f,0,0},{-1.02f,.01f,0},{1.01f,0,0}};
  for(int i=0;i<16000;++i)
    scan.emplace_back((i%99-49)*.049f,(i%87-43)*.049f,(i%11-5)*.047f);
  for(float step:{.125f,1.f/128}){
    std::set<std::array<int,3>> seen;
    Cloud reference;
    for(auto p:scan){
      if(!p.allFinite() || p.norm()<.34f || p.norm()>32) continue;
      const auto key=(p/step).array().floor().cast<int>().eval();
      if(seen.insert({key.x(),key.y(),key.z()}).second) reference.push_back(p);
    }
    EXPECT_EQ(sampleScan(scan,step,scan.size()),reference);
    const auto reduced=sampleScan(scan,step,311);
    EXPECT_EQ(reduced.size(),311u);
    EXPECT_EQ(reduced,sampleScan(scan,step,311));
  }
  EXPECT_TRUE(sampleScan(scan,.12,0).empty());
  EXPECT_THROW(sampleScan(scan,.001,100),std::invalid_argument);
  EXPECT_THROW(sampleScan(scan,bad,100),std::invalid_argument);
}
TEST(Extrinsics, TurretCannotRotateOrTranslateTheChassis){
  const auto expected=stationary({.65,-.79},2.8);
  for(double j=-10;j<10;j+=.3){
    const auto rel=mount(j);
    const auto sensor=expected.base*rel;
    const auto base=sensor*rel.inverse();
    EXPECT_NEAR(base.heading(),2.8,1e-12);
    EXPECT_LT((base.p-expected.base.p).norm(),1e-12);
    EXPECT_NEAR(yaw(expected.base.q.conjugate()*sensor.q),wrap(j),1e-12);
  }
}
TEST(Spin, RequiresMeasuredRotationAndCorrectDirection){
  SpinMonitor monitor;
  for(int k=0;k<35;++k) monitor.observe(k*.02,2.4,0.,0.);
  EXPECT_EQ(monitor.state(),SpinMonitor::State::no_response);
  for(int k=35;k<90;++k) monitor.observe(k*.02,2.4,wrap(k*.048),2.4);
  EXPECT_EQ(monitor.state(),SpinMonitor::State::rotating);
  for(int k=90;k<150;++k) monitor.observe(k*.02,2.4,wrap(k*.048),0.);
  EXPECT_EQ(monitor.state(),SpinMonitor::State::no_response);
  for(int k=150;k<190;++k) monitor.observe(k*.02,-2.4,wrap(-k*.048),-2.4);
  EXPECT_EQ(monitor.state(),SpinMonitor::State::rotating);
}
TEST(Spin, IndependentSweepRequiresEvidenceFromThisTurn){
  SpinMonitor monitor;
  for(int k=0;k<32;++k) monitor.observe(.02*k,2.4,0.,0.);
  ASSERT_TRUE(monitor.failedSince(0.));
  monitor.observe(1.2,0.,0.,0.);
  for(int k=1;k<18;++k){
    monitor.observe(1.2+.02*k,-2.4,-.048*k,-2.4);
    EXPECT_FALSE(monitor.failedSince(1.2));
  }
  for(int k=18;k<33;++k) monitor.observe(1.2+.02*k,-2.4,-.048*k,-2.4);
  EXPECT_EQ(monitor.state(),SpinMonitor::State::rotating);
  monitor.observe(2.1,0.,0.,0.);
  for(int k=1;k<32;++k) monitor.observe(2.1+.02*k,2.4,0.,0.);
  EXPECT_TRUE(monitor.failedSince(2.1));
}
TEST(Envelope, AxialSupportIsSymmetricAndConservative){
  EXPECT_DOUBLE_EQ(axialSupport(0.),kHalfWidth);
  EXPECT_NEAR(axialSupport(kPi/4),kRadius,1.e-9);
  EXPECT_LT(axialSupport(.07),.320);
  for(double a=-3.2;a<3.2;a+=.001){
    EXPECT_GE(axialSupport(a),kHalfWidth);
    EXPECT_NEAR(axialSupport(a),axialSupport(a+kPi/2),1.e-10);
    EXPECT_GE(axialSupport(a),.31217536*std::abs(std::cos(a))+.10743075*std::abs(std::sin(a)));
  }
}
TEST(Grid, InvalidCoordinatesCannotWrap){
  const auto w=hall();
  EXPECT_LT(w.cell({NAN,0}),0);
  EXPECT_LT(w.cell(w.origin+V2(-.0001,.1)),0);
  EXPECT_LT(w.index(w.w,0),0);
  for(int i=0;i<w.h*w.w;++i) ASSERT_EQ(w.cell(w.center(i)),i);
  for(int y=0;y<w.h;++y)for(int x=0;x<w.w;++x)
    ASSERT_EQ(w.cell(w.origin+w.res*V2(x,y)),w.index(x,y));
}
TEST(Estimator, EmptyAndReorderedInputCannotEstablishTrust){
  auto w=hall();Estimator filter(w,false,-1);
  EXPECT_FALSE(filter.trusted(1.));
  for(int k=1;k<=150;++k){
    const double t=.005*k;
    filter.push(Joints{t,0.,0.,0.,0.});
    filter.push(Imu{t,V3::Zero(),mount(0).q.conjugate()*V3(0,0,9.81)});
  }
  filter.push(Imu{.6,V3::Zero(),V3::Zero()});
  filter.push(Imu{.9,V3(0,NAN,0),V3::Zero()});
  filter.push(Joints{.8,NAN,0.,0.,0.});
  EXPECT_DOUBLE_EQ(filter.imuStamp(),.75);
  EXPECT_DOUBLE_EQ(filter.jointStamp(),.75);
  EXPECT_FALSE(filter.correct(.65,Cloud{}));
  EXPECT_FALSE(filter.trusted(.75));
  EXPECT_FALSE(filter.predict(.9));
  filter.reset(true);
  EXPECT_LT(filter.imuStamp(),0.);
}
TEST(Estimator, StartViewRequiresRepeatedObstructionLevelGroundAndFreshMeasurements){
  const auto w=hall();
  // Sparse returns are still real observations. No empty scan, tilted
  // landing, stale stream or unknown half may authorise a boot sweep.
  for(int mode=0;mode<4;++mode){
    Estimator e(w,false,mode==1?0:-1);
    const Q surface=expQ({mode==2?.16:0.,0.,0.});
    const Cloud sparse(mode==3?0:80,V3(.4,.4,-.6).cast<float>());
    for(int i=1;i<=240;++i){
      const double t=i*.005;
      e.push(Imu{t,V3::Zero(),mount(0.).q.conjugate()*(surface*(9.81*V3::UnitZ()))});
      e.push(Joints{t,0.,0.,0.,0.});
      if(i==80 || i==220){
        EXPECT_FALSE(e.correct(t,sparse));
        EXPECT_EQ(e.needsStartView(t),i==220 && mode==0);
        EXPECT_FALSE(e.trusted(t));
      }
    }
    EXPECT_FALSE(e.needsStartView(1.3));
    e.reset(false);
    EXPECT_FALSE(e.needsStartView(1.2));
  }
}
TEST(Estimator, SweepSurvivesGravityRejectionButRequiresLiveLidarAndLevelGround){
  const auto w=hall();
  for(int mode=0;mode<3;++mode){
    Estimator e(w,false,-1);
    const Cloud sparse(80,V3(.4,.4,-.6).cast<float>());
    for(int i=1;i<=460;++i){
      const double t=i*.005;
      const bool started=i>220;
      const Q surface=expQ({mode==2 && started?.16:0.,0.,0.});
      // No stationary IMU window during acceleration. This cannot
      // authorize any fix, even with a live, synchronized scan stream.
      const double rate=mode!=2 && started?1.:0.;
      e.push(Imu{t,V3(0.,0.,rate),mount(0.).q.conjugate()*(surface*(9.81*V3::UnitZ()))});
      e.push(Joints{t,0.,0.,0.,0.});
      if(i%20==0 && i>=80){
        EXPECT_FALSE(e.correct(t,started && mode==1?Cloud{}:sparse));
        EXPECT_FALSE(e.trusted(t));
        if(i==220){EXPECT_TRUE(e.needsStartView(t));}
      }
    }
    EXPECT_EQ(e.needsStartView(2.30),mode==0);
    EXPECT_FALSE(e.initialized());
    if(mode!=2){EXPECT_EQ(e.acquisitions,2);}
  }
}
TEST(Estimator, VisibleNearWallContradictsBackFaceAlignment){
  auto w=hall();auto& vol=w.volume;
  for(int y=-9;y<9;++y){
    const float center=(y+.5f)*.1f;
    vol.planes.push_back({{1.f,center,.0f},{-1.f,0.f,0.f},1.f});
    for(double x=.91;x<1.19;x+=.1)
      vol.nearest.at(vol.lookup(V3(x,center,0)))=int(vol.planes.size())-1;
  }
  Cloud near_face,far_face;
  for(int i=-46;i<=46;++i){
    near_face.emplace_back(1.f,i*.015f,0.f);
    far_face.emplace_back(1.2f,i*.018f,0.f);
  }
  Localizer loc(w);
  EXPECT_FALSE(loc.visibility(near_face,Pose{}).occluded());
  const auto conflict=loc.visibility(far_face,Pose{});
  EXPECT_TRUE(conflict.occluded());
  EXPECT_GT(conflict.separation(),.035);
  EXPECT_FALSE(loc.visibility(Cloud(80,far_face.at(37)),Pose{}).occluded());
  w.mode="coarse";
  EXPECT_FALSE(loc.visibility(far_face,Pose{}).occluded());
}
TEST(Estimator, BootRequiresAFullRestingTailAfterTheTurretStops){
  auto w=hall();
  const auto attempts=[&](int moving){
    Estimator e(w,false,-1);
    for(int k=0;k<64;++k){
      const double t=1.+.005*k;
      const double angle=std::min(k-moving,0)*.005;
      const double rate=k<moving?1.:0.;
      const auto inverse=mount(angle).q.conjugate();
      e.push(Imu{t,inverse*(rate*V3::UnitZ()),inverse*(9.81*V3::UnitZ())});
      e.push(Joints{t,angle,kPi/2,rate,0.});
    }
    EXPECT_FALSE(e.correct(1.315,{}));
    EXPECT_FALSE(e.trusted(1.315));
    return e.acquisitions;
  };
  EXPECT_EQ(attempts(19),1);
  EXPECT_EQ(attempts(20),0);
}

TEST(Estimator, RestingGravityRequiresImpactCancellationWithinOneSample){
  auto w=hall();
  const V3 up=mount(0.).q.conjugate()*V3::UnitZ();
  auto searches=[&](double recoil,int offset,bool repeated){
    Estimator e(w,false,-1);
    for(int k=0;k<64;++k){
      const double t=1.+k*.005;
      double a=k==17?2.4:(k==17+offset?recoil:0.);
      if(repeated && k==45) a=2.4;
      e.push(Imu{t,V3::Zero(),up*(9.81+a)});
      e.push(Joints{t,0.,kPi/2,0.,0.});
    }
    EXPECT_FALSE(e.correct(1.315,{}));
    EXPECT_FALSE(e.trusted(1.315));
    return e.acquisitions;
  };
  EXPECT_EQ(searches(-1.8,1,false),1);
  EXPECT_EQ(searches(-1.8,-1,false),1);
  EXPECT_EQ(searches(0.,1,false),0);
  EXPECT_EQ(searches(1.8,1,false),0);
  EXPECT_EQ(searches(-1.8,2,false),0);
  EXPECT_EQ(searches(-1.8,1,true),0);
}

TEST(Estimator, AlternatingWheelContactsRequireTwoStationaryViewsAndContinuousSensors){
  const auto world=hall();
  const V3 vertical=mount(0.).q.conjugate()*V3::UnitZ();
  Cloud flat,corner;
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j){
    flat.emplace_back(.08*i,.08*j,-.6);
    corner.emplace_back(.08*i,-1.35,.08*j+.8);
    corner.emplace_back(1.54,.08*i,.08*j+.8);
  }
  corner.insert(corner.end(),flat.begin(),flat.end());
  enum Event { Rocking, Drifting, Plane, Reset, Shock, Sustained, MissingImu,
               MissingJoint, Raising, MovingYaw, HighRate, UnknownSide };
  const auto attempts=[&](Event event){
    Estimator filter(world,false,event==UnknownSide?0:-1);
    const Cloud& reference=event==Plane?flat:corner;
    for(int i=0;i<64;++i){
      const double t=1.+.005*i;
      double impact=(i==31 || i==48)?5.:((i==32 || i==49)?-5.:0.);
      if(event==Shock && i==32) impact=-9.;
      if(event==Sustained && i>=32) impact=0.;
      const double omega=event==HighRate && i==50?.5:0.;
      if(event!=MissingImu || i!=45)
        filter.push(Imu{t,vertical*omega,vertical*(9.81+impact)});
      if(event!=MissingJoint || i<44 || i>55)
        filter.push(Joints{t,0.,kPi/2-(event==Raising && i==50?.01:0.),
                           event==MovingYaw && i==51?.22:0.,0.});
      if(i==43){
        EXPECT_FALSE(filter.correct(t,reference));
        if(event==Reset) filter.reset(false);
      }
    }
    Cloud latest=reference;
    if(event==Drifting) for(auto& p:latest) p.x()-=.021f;
    EXPECT_FALSE(filter.correct(1.315,latest));
    EXPECT_FALSE(filter.trusted(1.315));
    EXPECT_FALSE(filter.initialized());
    return filter.acquisitions;
  };
  EXPECT_EQ(attempts(Rocking),1);
  for(auto event:{Drifting,Plane,Reset,Shock,Sustained,MissingImu,MissingJoint,
                  Raising,MovingYaw,HighRate,UnknownSide})
    EXPECT_EQ(attempts(event),0) << event;
}

TEST(Estimator, EarlyLidarFrameOnlyAddsAnIndependentSearchAfterGravityIsAvailable){
  const auto w=hall();
  const V3 up=mount(0.).q.conjugate()*V3::UnitZ();
  Cloud scan;
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j){
    scan.emplace_back(.08*i,.08*j,-.6);
    scan.emplace_back(.08*i,-1.35,.08*j+.8);
    scan.emplace_back(1.54,.08*i,.08*j+.8);
  }
  enum Event { Complete, TooEarly, Drift, Gap, Unknown, Reset };
  const auto searches=[&](Event ev){
    Estimator e(w,false,ev==Unknown?0:-1);
    const int end=ev==TooEarly?53:63;
    for(int k=0;k<=end;++k){
      const double t=1.+k*.005;
      if(k!=50 || ev!=Gap) e.push(Imu{t,V3::Zero(),9.81*up});
      e.push(Joints{t,0.,kPi/2,0.,0.});
      if(k==end-20){
        EXPECT_FALSE(e.correct(t,scan));
        EXPECT_EQ(e.acquisitions,0);
        if(ev==Reset) e.reset(false);
      }
    }
    auto current=scan;
    if(ev==Drift) for(auto& p:current) p.y()+=.012f;
    const double t=1.+end*.005;
    EXPECT_FALSE(e.correct(t,current));
    EXPECT_FALSE(e.trusted(t));
    return e.acquisitions;
  };
  EXPECT_EQ(searches(Complete),2);
  for(auto event:{TooEarly,Drift,Gap,Unknown,Reset}) EXPECT_EQ(searches(event),1) << event;
}

TEST(Estimator, RotatingScannerRequiresSynchronousYawAndAStationaryChassis){
  auto world=hall();
  auto attempts=[&](double gyro,double encoder,double travel,bool hole){
    Estimator state(world,false,-1);
    double t=0.;
    for(int i=0;i<64;++i){
      t=1.+.005*i;
      const double angle=wrap(3.+travel*(t-1.));
      auto rel=mount(angle);
      const Q inverse=rel.q.conjugate();
      V3 acc=9.81*V3::UnitZ();
      acc.head<2>()-=travel*travel*rel.p.head<2>();
      state.push(Imu{t,inverse*(gyro*V3::UnitZ()),inverse*acc});
      if(!hole || i<=18 || i>=29) state.push(Joints{t,angle,kPi/2,encoder,0.});
    }
    EXPECT_FALSE(state.correct(t,{}));
    EXPECT_FALSE(state.trusted(t));
    return state.acquisitions;
  };
  EXPECT_EQ(attempts(1.5,1.5,1.5,false),1);
  EXPECT_EQ(attempts(-1.5,-1.5,-1.5,false),1);
  EXPECT_EQ(attempts(1.5,0.,0.,false),0);
  EXPECT_EQ(attempts(0.,1.5,1.5,false),0);
  EXPECT_EQ(attempts(1.5,1.5,0.,false),0);
  EXPECT_EQ(attempts(1.5,1.5,1.5,true),0);
  EXPECT_EQ(attempts(1.59,1.5,1.5,false),0);
}

TEST(Estimator, AuthorizedSweepDistinguishesVibrationFromChassisAcceleration){
  const auto w=hall();
  const Cloud sparse(80,V3(.4,.4,-.6).cast<float>());
  const auto attempt=[&](bool authorized,int period,double bias,bool gap,double roll){
    Estimator e(w,false,-1);
    for(int k=0;k<=220;++k){
      const double t=1.+k*.005;
      e.push(Joints{t,0.,0.,0.,0.});
      e.push(Imu{t,V3::Zero(),mount(0.).q.conjugate()*(9.81*V3::UnitZ())});
      if(authorized && (k==80 || k==220)){EXPECT_FALSE(e.correct(t,sparse));}
    }
    for(int k=1;k<=150;++k){
      const double t=2.1+k*.005,angle=1.5*(t-2.1);
      const auto rel=mount(angle);
      const V3 spin=1.5*V3::UnitZ();
      V3 a=9.81*V3::UnitZ()+spin.cross(spin.cross(rel.p));
      a.x()+=((k/period)%2?.74:-.74)+bias;
      e.push(Joints{t,angle,roll,1.5,0.});
      if(!gap || k!=113) e.push(Imu{t,rel.q.conjugate()*spin,rel.q.conjugate()*a});
    }
    const auto before=e.acquisitions;
    EXPECT_FALSE(e.correct(2.85,sparse));
    EXPECT_FALSE(e.trusted(2.85));
    return e.acquisitions-before;
  };
  EXPECT_EQ(attempt(true,1,0.,false,kPi/2),1);
  EXPECT_EQ(attempt(false,1,0.,false,kPi/2),0);
  EXPECT_EQ(attempt(true,16,0.,false,kPi/2),0);
  EXPECT_EQ(attempt(true,1,.18,false,kPi/2),0);
  EXPECT_EQ(attempt(true,1,0.,true,kPi/2),0);
  EXPECT_EQ(attempt(true,1,0.,false,0.),0);
}
TEST(Estimator, AReturningUprightScannerNeedsLevelAndDeceleratingEncoderEvidence){
  auto w=hall();
  auto attempt=[&](double end,double acc,double bias,int period){
    Estimator e(w,false,-1);
    for(int k=0;k<64;++k){
      const double dt=.005*(k-63);
      const double angle=end+.85*dt+.5*acc*dt*dt;
      const auto pose=mount(angle);
      const V3 spin=(.85+acc*dt)*V3::UnitZ();
      V3 a=9.81*V3::UnitZ()+spin.cross(spin.cross(pose.p))+
            (acc*V3::UnitZ()).cross(pose.p);
      a.x()+=((k/period)%2?.70:-.70)+bias;
      e.push(Imu{1.+dt,pose.q.conjugate()*spin,pose.q.conjugate()*a});
      e.push(Joints{1.+dt,angle,kPi/2,spin.z(),0.});
    }
    EXPECT_FALSE(e.correct(1.,{}));
    EXPECT_FALSE(e.trusted(1.));
    return e.acquisitions;
  };
  EXPECT_EQ(attempt(2*kPi-.10,-2.,0.,1),1);
  EXPECT_EQ(attempt(1.20,-2.,0.,1),0);
  EXPECT_EQ(attempt(-.10,0.,0.,1),0);
  EXPECT_EQ(attempt(-.10,-2.,.12,1),0);
  EXPECT_EQ(attempt(-.10,-2.,0.,16),0);
}
TEST(Estimator, DeceleratingTurretNeedsEncoderTravelAndAConsistentLeverArm){
  auto world=hall();
  auto attempts=[&](double drift,double bias){
    Estimator e(world,false,-1);
    for(int i=0;i<=60;++i){
      const double dt=.005*i;
      const double rate=-1.2+4.*dt;
      const double angle=-1.2*dt+2.*dt*dt;
      const auto rel=mount(angle);
      const Q inverse=rel.q.conjugate();
      const V3 w=rate*V3::UnitZ();
      const V3 acc=9.81*V3::UnitZ()+w.cross(w.cross(rel.p))+
                   (4.*V3::UnitZ()).cross(rel.p);
      e.push(Imu{1.+dt,inverse*(w+bias*V3::UnitZ()),inverse*acc});
      e.push(Joints{1.+dt,angle+drift*dt,kPi/2,rate,0.});
    }
    EXPECT_FALSE(e.correct(1.3,{}));
    EXPECT_FALSE(e.trusted(1.3));
    return e.acquisitions;
  };
  EXPECT_EQ(attempts(0.,0.),1);
  EXPECT_EQ(attempts(.10,0.),0);
  EXPECT_EQ(attempts(0.,.06),0);
}

TEST(Estimator, SmallAlternatingRatesAtRestDoNotLookLikeASustainedTurn){
  auto world=hall();
  auto attempts=[&](double rate,bool alternating,double shake,bool missing){
    Estimator e(world,false,-1);
    double t=0;
    for(int k=0;k<64;++k){
      t=1.+k*.005;
      if(missing && k>=25 && k<30) continue;
      const double sign=k%2?1.:-1.;
      e.push(Imu{t,{0.,0.,rate*(alternating?sign:1.)},
                 {shake*sign,-4.905,8.496}});
      e.push(Joints{t,0.,kPi/2,0.,0.});
    }
    // Absence of returns makes a fix impossible. Count attempted global
    // searches to isolate the initial gravity test from the matcher.
    EXPECT_FALSE(e.correct(t,{}));
    EXPECT_FALSE(e.trusted(t));
    return e.acquisitions;
  };
  EXPECT_EQ(attempts(0.,true,0.,false),1);
  EXPECT_EQ(attempts(.26,true,.24,false),1);
  EXPECT_EQ(attempts(.26,false,.24,false),0);
  EXPECT_EQ(attempts(.26,true,.80,false),0);
  EXPECT_EQ(attempts(.26,true,.24,true),0);
  EXPECT_EQ(attempts(.58,true,.24,false),0);
}

TEST(Estimator, DistantOneSidedFacesAmplifyAnUnresolvedHeading){
  Eigen::Matrix3d h=Eigen::Matrix3d::Zero();
  h.diagonal()<<24.,36.,2400.;
  // A 0.01 radian rotation at ten metres moves the only visible patch by
  // roughly two cells, even though this view has plenty of plane inliers.
  h(0,2)=h(2,0)=240.;
  auto unverified=HorizontalSupport::fromGeometry(h,80,std::nullopt,.05);
  EXPECT_LT(unverified.observations,.001);
  auto distant=HorizontalSupport::fromGeometry(h,80,.01,.05);
  EXPECT_TRUE(distant.inconsistent);
  EXPECT_NEAR(distant.axis_shift,.096,1.e-6);
  EXPECT_LT(distant.observations,.001);
  auto precise=HorizontalSupport::fromGeometry(h,80,-.002,.05);
  EXPECT_FALSE(precise.inconsistent);
  EXPECT_GT(precise.observations,unverified.observations);
  h(0,2)=h(2,0)=0.;
  auto balanced=HorizontalSupport::fromGeometry(h,80,.01,.05);
  EXPECT_FALSE(balanced.inconsistent);
  EXPECT_NEAR(balanced.axis_shift,0.,1.e-6);
  EXPECT_NEAR(balanced.observations,24.,1.e-6);
}

TEST(Estimator, TwoFreshGlobalFixesMustAgreeInChassisFrame){
  auto make=[](double t,double y,double angle,double joint) -> BootFix {
    const auto body=stationary({1.,y},angle,joint);
    return {t,body.sensor*mount(joint).inverse()};
  };
  const auto first=make(.6,.01,3.13,1.);
  EXPECT_TRUE(make(.7,.04,-3.13,.65).corroborates(first));
  EXPECT_FALSE(make(.6,.01,3.13,1.).corroborates(first));
  EXPECT_FALSE(make(1.2,.01,-3.13,1.).corroborates(first));
  EXPECT_FALSE(make(.7,.19,3.13,1.).corroborates(first));
  EXPECT_FALSE(make(.7,.01,2.96,1.).corroborates(first));
}
TEST(Estimator, ReachableMirrorMustVetoAnOtherwiseGoodLocalFit){
  const V2 middle(0.,1.6);
  Pose old{{-3.2,1.6,0.},rz(.3)};
  const Pose candidate{{-2.9,1.4,0.},rz(.4)};
  EXPECT_FALSE(Reach::afterLoss(.8).admitsTwin(middle,old,candidate,{.3,kPi}));
  EXPECT_TRUE(Reach::afterLoss(2.).admitsTwin(middle,old,candidate,{.3,kPi}));
  old.p.x()=-.2;
  EXPECT_TRUE(Reach::afterLoss(.8).admitsTwin(middle,old,candidate,{.3,kPi}));
  EXPECT_FALSE(Reach::afterLoss(.8).admitsTwin(middle,old,candidate,{.3,.6}));
}

TEST(Estimator, ManyReturnsFromOneCornerCannotAuthorizeBoot){
  const auto w=hall();
  Localizer matcher(w);
  Cloud rays;
  // Cross the -pi boundary. Two isolated rays do not create a fifth bin.
  for(double deg:{165.,175.,-175.,-165.})
    for(int i=0;i<100;++i)
      rays.emplace_back(std::cos(deg*kPi/180.),std::sin(deg*kPi/180.),.002*i);
  rays.emplace_back(1.,0.,0.);
  rays.emplace_back(1.,0.,.1);
  const auto four=matcher.visibility(rays,{});
  EXPECT_EQ(four.sectors,4);
  EXPECT_FALSE(four.bearingDiversity());
  rays.emplace_back(1.,0.,.2);
  EXPECT_TRUE(matcher.visibility(rays,{}).bearingDiversity());
}

TEST(Estimator, LongitudinalAmbiguityRequiresDistinctVerticalSurfaces){
  auto w=hall();
  Cloud scan;
  for(int k=-13;k<=13;++k) for(int j=0;j<3;++j){
    V3 point(2.05,.1*k+.05,.25+.10*j);
    scan.push_back(point.cast<float>());
    w.volume.nearest[w.volume.lookup(point)]=int(w.volume.planes.size());
    w.volume.planes.push_back({{float(point.x()),float(point.y()),float(point.z())},{1.f,0.f,0.f},1.f});
  }
  Localizer local(w);
  Pose shifted;
  shifted.p.y()=.15;
  auto parallel=local.faces(scan,{},V3::UnitY());
  EXPECT_EQ(parallel.accurate,0);
  EXPECT_FALSE(parallel.dominates({}));
  auto front=local.faces(scan,{},V3::UnitX());
  EXPECT_FALSE(front.dominates(local.faces(scan,shifted,V3::UnitX())));
  shifted.p.x()=.2;
  EXPECT_TRUE(front.dominates(local.faces(scan,shifted,V3::UnitX())));
  FaceSupport patch=front;
  patch.sectors=1;
  EXPECT_FALSE(patch.dominates({}));
  patch=front;patch.tiles=1;
  EXPECT_FALSE(patch.dominates({}));
}

TEST(Estimator, SeparateDepthsMustRuleOutTheCompetingPoseOnBothSurfaces){
  auto w=hall();
  Cloud scan;
  auto panel=[&](double x,int count,bool visible=true){
    for(int i=0;i<count;++i){
      V3 p(x,.10*i-.85,.25);
      if(visible) scan.push_back(p.cast<float>());
      w.volume.nearest[w.volume.lookup(p)]=int(w.volume.planes.size());
      w.volume.planes.push_back({{float(p.x()),float(p.y()),.25f},{1.f,0.f,0.f},1.f});
    }
  };
  Localizer local(w);
  Pose shifted;
  shifted.p.x()=.2;
  auto resolves=[&](){return local.separatedFaces(scan,{},shifted,V3::UnitX());};
  panel(1.05,27);
  EXPECT_FALSE(resolves());
  panel(1.45,12);
  EXPECT_FALSE(resolves());
  panel(3.45,4);
  EXPECT_FALSE(resolves());
  scan.resize(39);
  panel(3.45,14);
  EXPECT_TRUE(resolves());
  EXPECT_FALSE(local.separatedFaces(scan,{},shifted,V3::UnitY()));
  panel(3.65,14,false);
  EXPECT_FALSE(resolves());
}

TEST(Estimator, SymmetricDetourProvidesOnlyALowerBoundAfterLoss){
  auto w=hall();
  const V2 start(-.4,0.),other(.4,0.);
  for(int i=0;i<w.w*w.h;++i){
    const V2 p=w.center(i);
    if(std::abs(p.x())<.15 && std::abs(p.y())<1.6) w.terrain[i].blocked=1;
  }
  TravelBounds obstacle;
  obstacle.prepare(w,start);
  EXPECT_GT(obstacle.lower(w,other),3.);
  EXPECT_LT(obstacle.lower(w,other),3.8);
  // A single possible opening, on either side of the symmetry centre,
  // must keep both halves plausible. No chassis inflation or fold cost.
  for(int x=0;x<w.w;++x) w.terrain[w.index(x,w.h/2+1)].blocked=0;
  TravelBounds opening;
  opening.prepare(w,start);
  EXPECT_LE(opening.lower(w,other),.8);
  EXPECT_NEAR(opening.lower(w,{-.4,0.}),0.,1e-9);
  EXPECT_EQ(opening.lower(w,{10.,0.}),0.);
  opening.prepare(w,other);
  EXPECT_EQ(opening.lower(w,other),0.);
  for(int y=0;y<w.h;++y) w.terrain[w.index(w.w/2,y)].blocked=1;
  TravelBounds unknown;
  unknown.prepare(w,start);
  EXPECT_EQ(unknown.lower(w,other),0.);
}

TEST(Estimator, ExtendedVerticalFacesIndicateHeadingButNotFieldSide){
  const auto sensor=stationary({.07,.38},.49,-1.85).sensor;
  Cloud scan;
  for(double y=-2.;y<2.;y+=.07)
    for(double z=.08;z<.62;z+=.07){
      scan.push_back((sensor.inverse()*V3(2.2,y,z)).cast<float>());
      scan.push_back((sensor.inverse()*V3(y,-1.8,z)).cast<float>());
    }
  for(double error:{-.052,.033}){
    for(double alias:{0.,kPi/2,kPi}){
      const auto cue=wallAxes(scan,rz(error+alias)*sensor.q);
      ASSERT_TRUE(cue.supported());
      EXPECT_NEAR(cue.error,error,1.e-5);
    }
  }
  EXPECT_FALSE(wallAxes(scan,rz(.4)*sensor.q).supported());
  Cloud box;
  for(double y=-.27;y<.27;y+=.025) for(double z=.08;z<.24;z+=.025)
    box.push_back((sensor.inverse()*V3(1.8,y,z)).cast<float>());
  EXPECT_FALSE(wallAxes(box,sensor.q).supported());
  EXPECT_FALSE(wallAxes({},sensor.q).supported());
}
TEST(CloudPair, GradeTransitionCannotUseAnIsolatedMapFit){
  auto a=stationary({1.,-.25},.6).sensor;
  PairMatch pair;
  pair.pose=a;pair.pairs=745;pair.planar=.065;pair.support=.57;pair.residual=.011;
  EXPECT_TRUE(pair.supportsTransition(a,.1,.29));
  EXPECT_FALSE(pair.supportsTransition(a,.1,.41));
  EXPECT_FALSE(pair.supportsTransition(a,.06,.29));
  EXPECT_FALSE(pair.supportsTransition(a,.3,.29));
  pair.planar=.008;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.planar=.065;pair.support=.28;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.support=.36;
  EXPECT_TRUE(pair.supportsTransition(a,.1,.29));
  pair.pairs=264;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.pairs=745;pair.pose.p.x()+=.024;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.pose=a;
  pair.support=.57;pair.residual=.024;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.residual=.008;pair.pose.q=rz(.032)*a.q;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
  pair.pose=a;pair.pose.p.y()+=.05;
  EXPECT_FALSE(pair.supportsTransition(a,.1,.29));
}

TEST(CloudPair, RigidRelativeTransformAndDegeneratePlane){
  Pose reference{{.42,.53,.24},rz(.51)};
  Pose real{{.54,.33,.28},rz(.73)*expQ({.02,.01,0.})};
  const auto relative=real.inverse()*reference;
  Pose seed=real;
  seed.p+=V3(.035,-.043,.021);
  seed.q=rz(.014)*seed.q;
  Cloud current,last;
  auto add=[&](const V3& p) {
    last.push_back(p.cast<float>());
    current.push_back((relative*p).cast<float>());
  };
  EXPECT_FALSE(registerPair(last,reference,current,seed).valid());
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j)
    add({.07*i,.07*j,-.2});
  auto flat=registerPair(last,reference,current,seed);
  ASSERT_TRUE(flat.valid());
  EXPECT_LT(flat.planar,1.e-6);
  EXPECT_NEAR(flat.pose.p.z(),real.p.z(),.002);
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j){
    add({.07*i,-1.35,.07*j+.8});
    add({1.54,.07*i,.07*j+.8});
  }
  auto fit=registerPair(last,reference,current,seed);
  ASSERT_TRUE(fit.valid());
  EXPECT_GT(fit.planar,.12);
  EXPECT_LT((fit.pose.p-real.p).norm(),.002);
  EXPECT_LT(fit.pose.q.angularDistance(real.q),.002);
}

TEST(Correlation, AContinuousHeadingDisambiguatesMirroredCandidates){
  HeadingWindow east{kPi-.06,.15};
  EXPECT_TRUE(east.includes(-kPi+.05));
  EXPECT_TRUE(east.includes(3*kPi));
  EXPECT_FALSE(east.includes(kPi-.3));
  EXPECT_FALSE(east.includes(-.06));
}

TEST(Correlation, DiscretizationAndBounds){
  auto w=hall();auto& v=w.volume;
  v.scores[0]=41;v.scores[1]=128;v.scores[v.dims.x()]=17;
  Correlation cpu(false);
  const auto scores=cpu.run(v,{{0,0,0},{1,0,0}},{{0,0,0},{0,1,0},{0,0,0},{-1,0,0}},2);
  EXPECT_EQ(scores,(std::vector<int>{58,128,41,169}));
  EXPECT_THROW(cpu.run(v,{},{{1,2,3}},1),std::invalid_argument);
}
TEST(Planner, StraightCruiseSkipsSearchOnlyAcrossAnOpenUnreservedChord){
  auto w=hall();
  const V2 a(-2.,-.94), b(2.4,1.1);
  Planner planner(w,{});
  const auto route=planner.plan(a,b,{},1.);
  ASSERT_TRUE(route.valid());
  EXPECT_EQ(route.expanded,0);
  EXPECT_NEAR(route.points.back().s,(b-a).norm(),1.e-6);
  EXPECT_NEAR(route.estimate,(b-a).norm()/PlannerConfig{}.speed,1.e-6);
  EXPECT_DOUBLE_EQ(route.points.back().speed,0.);
  const Track block{1,8,(a+b)*.5,V2::Zero(),.38,1.1,1.};
  const auto detour=planner.plan(a,b,{block},1.1);
  ASSERT_TRUE(detour.valid());
  EXPECT_GT(detour.expanded,0);
  EXPECT_GT(detour.points.back().s,route.points.back().s);
  EXPECT_EQ(planner.plan(a,b,{},1.2).expanded,0);
  w.terrain[w.cell((a+b)*.5)].slope=.20;
  planner.refresh();
  EXPECT_GT(planner.plan(a,b,{},1.3).expanded,0);
}

TEST(Planner, PortalIsAnExplicitBidirectionalLink){
  auto world=hall(true);
  Planner p(world,{});
  ASSERT_EQ(p.links().size(),2u);
  EXPECT_FALSE(p.segment({-2.,0.},{2.,0.}));
  for(int sign:{1,-1}){
    auto route=p.plan({-2.*sign,0.},{2.*sign,0.},{},0);
    ASSERT_TRUE(route.valid());
    ASSERT_TRUE(route.crossing);
    EXPECT_EQ(route.crossing->gate,0);
    EXPECT_NEAR(route.crossing->dir().x(),sign,1.e-9);
    EXPECT_LT((route.points.back().p-route.crossing->entry).norm(),1.e-8);
    EXPECT_EQ(route.points.back().speed,0.);
    EXPECT_FALSE(p.plan({-2.*sign,0.},{2.*sign,0.},{},0,0).valid());
  }
  world.gates[0].clearance=.238;
  Planner low(world,{});
  EXPECT_FALSE(low.plan({-2.,0.},{2.,0.},{},0.).valid());
  world.gates[0].clearance=.26;world.gates[0].width=.630;
  Planner narrow(world,{});
  EXPECT_TRUE(narrow.links().empty());
}
TEST(Planner, ComponentBoundsIncludeBothCrossingsAndCleanlyForgetMovingBlockages){
  auto w=hall();
  for(double x:{-1.50,1.50}){
    w.gates.push_back({V2(x,0.),V2::UnitX(),.35,.75,0.,.26});
    for(int i=0;i<w.w*w.h;++i){
      const auto p=w.center(i);
      if(std::abs(p.x()-x)>.175) continue;
      if(std::abs(p.y())>.38) w.terrain[i].blocked=1;
      else w.terrain[i].headroom=.26;
    }
  }
  w.distances();
  for(bool measured:{false,true}) for(bool shortest:{false,true}){
    w.mode=measured?"adapted":"reference";
    PlannerConfig cfg;cfg.shortest=shortest;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),4u);
    for(int sign:{-1,1}){
      const V2 a(-sign*3.2,0.),b(sign*3.2,0.);
      const int first=sign>0?0:1;
      const auto route=planner.plan(a,b,{},1.);
      ASSERT_TRUE(route.valid() && route.crossing.has_value());
      EXPECT_EQ(route.crossing->gate,first);
      if(shortest) {EXPECT_NEAR(route.estimate,6.4,2.e-5);}
      const auto second=planner.plan(route.crossing->exit,b,{},1.);
      ASSERT_TRUE(second.valid() && second.crossing.has_value());
      EXPECT_EQ(second.crossing->gate,1-first);
      const auto before=planner.plan(a,route.crossing->entry,{},1.);
      const double cross=shortest?(route.crossing->exit-route.crossing->entry).norm():
                                cfg.handshake_cost+route.crossing->travel_time;
      EXPECT_NEAR(route.estimate,before.estimate+cross+second.estimate,.0001);
      for(int gate:{0,1}){
        const auto avoided=planner.plan(a,b,{},1.,gate);
        EXPECT_EQ(avoided.error,"NO_CONNECTION");
        EXPECT_EQ(avoided.expanded,0);
        Track obstruction{1,8,w.gates[gate].center,V2::Zero(),.36,1.,.3};
        EXPECT_FALSE(planner.plan(a,b,{obstruction},1.).valid());
        EXPECT_TRUE(planner.plan(a,b,{},1.1).valid());
      }
    }
  }
}
TEST(Planner, WalkingTablesPreserveCostsWithDetoursAndTransientReservations){
  auto measured=hall(true);
  for(int i=0;i<int(measured.terrain.size());++i){
    const V2 p=measured.center(i);
    if(std::abs(p.x()+1.85)<.12 && p.y()>-.55 && p.y()<.45)
      measured.terrain[i].blocked=1;
  }
  measured.distances();
  auto standard=measured;
  measured.mode="adapted";
  Planner cached(measured,{}),plain(standard,{});
  Track car{2,8,{-1.8,-1.14},{.22,-.15},.29,1.,.3};
  int baseline=0,accelerated=0;
  for(double y:{-.8,.2,1.1}){
    const V2 a(-3.2,y),b(3.2,-y);
    for(int sign:{-1,1}) for(int k=0;k<3;++k){
      std::vector<Track> cars;
      if(k==1) cars.push_back(car);
      auto test=cached.plan(sign*a,sign*b,cars,1.);
      auto expected=plain.plan(sign*a,sign*b,cars,1.);
      ASSERT_TRUE(test.valid() && expected.valid());
      ASSERT_TRUE(test.crossing && expected.crossing);
      EXPECT_EQ(test.crossing->gate,expected.crossing->gate);
      EXPECT_NEAR(test.estimate,expected.estimate,1.e-4);
      accelerated+=test.expanded;
      baseline+=expected.expanded;
    }
  }
  EXPECT_LT(accelerated,baseline);
}
TEST(Planner, WalkingTablesResetWhenTheMapOrConnectivityChanges){
  auto w=hall(true);
  w.mode="adapted";
  Planner planner(w,{});
  const V2 a(-3.,0.),b(2.,0.);
  auto first=planner.plan(a,b,{},0.);
  ASSERT_TRUE(first.valid());
  auto empty=w.terrain;
  for(int i=0;i<int(w.terrain.size());++i)
    if(std::abs(w.center(i).x()+2.)<.10) w.terrain[i].blocked=1;
  w.distances();
  planner.refresh();
  EXPECT_EQ(planner.plan(a,b,{},0.).error,"NO_CONNECTION");
  w.terrain=empty;
  w.distances();
  planner.refresh();
  auto restored=planner.plan(a,b,{},0.);
  ASSERT_TRUE(restored.valid());
  EXPECT_NEAR(restored.estimate,first.estimate,1.e-4);
}
TEST(Planner, CachedSweptHullAgreesWithFullRectangleSearch){
  auto w=hall(true);
  // Include a bare map edge, a low beam, a freestanding post and gates
  // with different wall lengths. Exercise off-grid, not just cell centres.
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(p.x()<-3.9) w.terrain[i].blocked=0;
    if((p-V2(-1.3,-.5)).norm()<.12) w.terrain[i].headroom=.32;
    if((p-V2(2.1,1.)).norm()<.28) w.terrain[i].blocked=1;
  }
  w.gates[0].plus_wall=.93;
  w.gates[0].minus_wall=.35;
  w.distances();Planner planner(w,{});
  auto expected=[&](const V2& p,double extent,double diagonal){
    const int cell=w.cell(p);
    if(!planner.standable(cell)) return false;
    for(auto& g:w.gates) if(g.confined(p,extent+.021)) return false;
    const double radius=std::max(kRadius+.001,extent);
    const int reach=int(std::ceil(radius/w.res))+1;
    for(int x=-reach;x<=reach;++x) for(int y=-reach;y<=reach;++y){
      const int j=w.index(cell%w.w+x,cell/w.w+y);
      if(j>=0 && !w.terrain[j].blocked && w.terrain[j].headroom>=kUpright+.015) continue;
      const auto delta=V2(w.center(cell)+w.res*V2(x,y)-p);
      const double dx=std::max(0.,std::abs(delta.x())-.5*w.res);
      const double dy=std::max(0.,std::abs(delta.y())-.5*w.res);
      if(std::max(dx,dy)<extent && std::hypot(dx,dy)<radius &&
         (dx+dy)/std::sqrt(2.)<diagonal) return false;
    }
    return true;
  };
  for(int i=0;i<6500;++i){
    const V2 p(-4.+std::fmod(.337131*i,8.),-2.5+std::fmod(.12829*i,5.));
    const double heading=.0013*(i%405);
    EXPECT_EQ(planner.poseClear(p,heading),expected(p,axialSupport(heading)+.001,
              axialSupport(heading-kPi/4)+.001))<<p.transpose();
    EXPECT_EQ(planner.spinClear(p),expected(p,kRadius+.009,1.))<<p.transpose();
  }
}
TEST(Planner, DiagonalSupportOnlyGrantsTranslationAtTheCheckedHeading){
  auto w=hall();
  w.terrain[w.cell({0.,0.})].blocked=1.;
  w.distances();
  Planner planner(w,{});
  for(double x:{-1.,1.}) for(double y:{-1.,1.}){
    const V2 a(.285*x,.285*y),b(.32*x,.28*y);
    EXPECT_TRUE(planner.poseClear(a,kPi/4));
    EXPECT_FALSE(planner.poseClear(a,0.));
    EXPECT_FALSE(planner.spinClear(a));
    EXPECT_TRUE(planner.fixedHeading(a,b,-kPi/4));
    EXPECT_FALSE(planner.fixedHeading(a,b,0.));
    EXPECT_FALSE(planner.fixedHeading(a,-a,kPi/4));
    const V2 start(1.3*x,1.3*y);
    const auto arrival=planner.plan(start,a,{},1.,-1,0.,kPi/4);
    ASSERT_TRUE(arrival.valid());
    ASSERT_TRUE(arrival.approach);
    EXPECT_TRUE(planner.pivotClear(*arrival.approach));
    EXPECT_TRUE(planner.bayStep(*arrival.approach,a,kPi/4));
    EXPECT_EQ(arrival.points.back().p,*arrival.approach);
    const auto exit=planner.plan(a,start,{},2.,-1,kPi/4,0.);
    ASSERT_TRUE(exit.valid());
    ASSERT_TRUE(exit.departure);
    EXPECT_TRUE(planner.bayStep(a,*exit.departure,kPi/4));
    EXPECT_EQ(exit.points.front().p,*exit.departure);
  }
}
TEST(Planner, LevelDetourSurvivesSmoothingAndDoesNotMakeTheHillInaccessible){
  auto w=hall();
  // A bank across the direct line is avoidable on the south side.
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    const double distance=std::min(1.15-std::abs(p.x()),p.y()+.62);
    w.terrain[i].z=std::clamp(distance*.33,0.,.20);
    w.terrain[i].slope=(distance>0. && distance<.61)?.33:0.;
  }
  Planner planner(w,{});
  const V2 west(-3.,0.),east(3.,0.);
  for(double sign:{-1.,1.}){
    const auto plan=planner.plan(sign*west,sign*east,{},1.);
    ASSERT_TRUE(plan.valid());
    EXPECT_GT(plan.points.back().s,6.15);
    EXPECT_LT(plan.points.back().s,7.25);
    for(const auto& point:plan.points){
      EXPECT_LT(w.terrain[w.cell(point.p)].z,.015);
      if(std::abs(point.p.x())<.6) {EXPECT_LT(point.p.y(),-.79);}
    }
    const auto upper=planner.plan(sign*west,{0.,.75},{},1.);
    ASSERT_TRUE(upper.valid());
    EXPECT_NEAR(w.terrain[w.cell(upper.points.back().p)].z,.20,1.e-6);
  }
  PlannerConfig distance;
  distance.shortest=true;
  const auto direct=Planner(w,distance).plan(west,east,{},1.);
  ASSERT_TRUE(direct.valid());
  EXPECT_NEAR(direct.points.back().s,6.,1.e-4);
  // A continuous ridge must remain traversable in both directions.
  for(int i=0;i<w.w*w.h;++i){
    const double d=1.15-std::abs(w.center(i).x());
    w.terrain[i].z=std::clamp(d*.33,0.,.20);
    w.terrain[i].slope=(d>0. && d<.61)?.33:0.;
  }
  planner.refresh();
  for(double sign:{-1.,1.}){
    const auto route=planner.plan(sign*west,sign*east,{},1.);
    ASSERT_TRUE(route.valid());
    EXPECT_NEAR(route.points.back().s,6.,.05);
    EXPECT_GT(route.estimate,4.);
  }
}

TEST(Planner, AvoidsLoadingOneWheelWhenTheChassisCentreIsLevel){
  auto w=hall();
  // The centreline at y=0 never touches a sloped cell.
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    const double d=std::min(1.20-std::abs(p.x()),p.y()-.10);
    w.terrain[i].z=std::clamp(d*.4,0.,.20);
    w.terrain[i].slope=(d>0. && d<.50)?.4:0.;
  }
  Planner planner(w,{});
  const auto plan=planner.plan({-3.,0.},{3.,0.},{},1.);
  ASSERT_TRUE(plan.valid());
  for(const auto& p:plan.points)
    if(std::abs(p.p.x())<.70) {EXPECT_LT(p.p.y(),-.11);}
  // Small height noise in a new drawing must not trigger long detours.
  for(auto& c:w.terrain){c.z*=.04;c.slope*=.04;}
  planner.refresh();
  const auto clean=planner.plan({-3.,0.},{3.,0.},{},1.);
  ASSERT_TRUE(clean.valid());
  EXPECT_EQ(clean.expanded,0);
  EXPECT_NEAR(clean.points.back().s,6.,1.e-5);
}

TEST(Planner, ARequestedClimbDoesNotExcuseAnExtraDescentToTheFoot){
  Passage link;
  link.grade_cost=.15*kGradeWeight;
  for(double s:{-1.,1.}){
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,0.,s*.20,s*.20),1.);
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,s*.10,s*.30,s*.35),1.);
    EXPECT_DOUBLE_EQ(link.requiredGrade(s*.08,0.,s*.20,s*.30),0.);
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,0.,s*.20,s*.10),0.);
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,0.,s*.20,0.),0.);
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,0.,-s*.20,s*.20),0.);
    EXPECT_NEAR(link.requiredGrade(0.,0.,s*.20,s*.17),.5,1.e-9);
    EXPECT_NEAR(link.requiredGrade(0.,0.,s*.075,s*.30),.5,1.e-9);
    EXPECT_DOUBLE_EQ(link.requiredGrade(0.,s*.30,s*.30,s*.20),0.);
  }
  link.grade_cost=0.;
  EXPECT_EQ(link.requiredGrade(0.,0.,.15,.20),0.);
}

World alternatePassages(double dip,double extra=0.){
  auto w=hall();
  for(double y:{-1.75,1.75}) w.gates.push_back({{0.,y},V2::UnitX(),.35,.75,.20,.26});
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(std::abs(p.x())<.18){
      if(std::abs(std::abs(p.y())-1.75)>.38) w.terrain[i].blocked=1;
      else w.terrain[i].headroom=.26;
    }
    w.terrain[i].z=.20+extra*std::clamp(p.x()-1.,0.,1.);
    if(p.x()>1. && p.x()<2.) w.terrain[i].slope=extra;
    if(p.y()<0. && std::abs(p.x())<.44){
      w.terrain[i].z-=dip*(1.-std::abs(p.x())/.44);
      w.terrain[i].slope=dip/.44;
    }
  }
  w.distances();
  return w;
}

TEST(Planner, DisconnectedPlatformsPreferALevelLinkOnlyWithTimeToSpare){
  PlannerConfig cfg;
  cfg.gate_profile=false;
  // Both passages are available. The nearer one adds a 5 cm dip and
  // climb. A short level trip warrants the longer, level crossing.
  for(double extra:{0.,.020,.080}){
    auto w=alternatePassages(.050,extra);
    Planner planner(w,cfg);
    for(double sign:{-1.,1.}){
      const V2 a(3.*sign,-1.75),b(-3.*sign,-1.75);
      for(double spent:{0.,20.}){
        const auto route=planner.plan(a,b,{},215.,-1,0.,0.,spent);
        ASSERT_TRUE(route.valid());
        ASSERT_TRUE(route.crossing);
        EXPECT_EQ(route.crossing->gate,extra<.025 && spent==0. ? 1:0);
      }
    }
  }
}

TEST(Planner, OnlyTimeSpentOnThisGoalReducesTheExtraAllowanceForALevelPassage){
  auto w=alternatePassages(.058);
  PlannerConfig cfg;
  cfg.gate_profile=false;
  Planner planner(w,cfg);
  for(double sign:{-1.,1.}){
    const V2 a(3.*sign,-1.75),b(-3.*sign,-1.75);
    auto gate=[&](double t,double spent,int avoid=-1){
      const auto route=planner.plan(a,b,{},t,avoid,0.,0.,spent);
      return route.valid() && route.crossing ? route.crossing->gate : -1;
    };
    EXPECT_EQ(gate(215.,0.),1);
    EXPECT_EQ(gate(215.,18.),0);
    EXPECT_EQ(gate(218.,0.),1);
    EXPECT_EQ(gate(218.,0.,1),0);
    EXPECT_EQ(gate(218.,18.,0),1);
  }
}

TEST(Planner, ShortTransfersAvoidADipButLeaveTheDirectPassageAvailable){
  for(bool measured:{true,false}){
    auto w=hall();
    if(measured) w.mode="adapted";
    for(double y:{-1.58,1.58}) w.gates.push_back({{0.,y},V2::UnitX(),.35,.75,.20,.26});
    for(int i=0;i<w.w*w.h;++i){
      const auto p=w.center(i);
      if(std::abs(p.x())<.18){
        if(std::abs(std::abs(p.y())-1.58)>.38) w.terrain[i].blocked=1;
        else w.terrain[i].headroom=.26;
      }
      w.terrain[i].z=.20;
      if(p.y()<0. && std::abs(p.x())<.44){
        w.terrain[i].z=.20-.075*(1.-std::abs(p.x())/.44);
        w.terrain[i].slope=.075/.44;
      }
    }
    w.distances();
    PlannerConfig cfg;
    cfg.gate_profile=false;
    Planner planner(w,cfg);
    cfg.handshake_cost=19.;
    Planner expensive(w,cfg);
    for(double sign:{-1.,1.}){
      const V2 a(3.*sign,-1.58),b(-3.*sign,-1.58);
      const auto local=planner.plan(a,b,{},1.);
      ASSERT_TRUE(local.valid() && local.crossing);
      EXPECT_EQ(local.crossing->gate,1);
      auto direct=planner.plan(a,b,{},1.,1);
      ASSERT_TRUE(direct.valid() && direct.crossing);
      EXPECT_EQ(direct.crossing->gate,0);
      // The preference must not leak into an ordinary same-side request.
      const auto side=planner.plan(a,{3.*sign,1.58},{},2.);
      ASSERT_TRUE(side.valid());
      EXPECT_FALSE(side.crossing);
      const auto late=expensive.plan(a,b,{},1.);
      ASSERT_TRUE(late.valid() && late.crossing);
      EXPECT_EQ(late.crossing->gate,0);
    }
  }
}
TEST(Planner, PricesTheWholeCoveredProfileButLeavesTimingAndFallbackIntact){
  auto w=hall();
  for(double y:{-.80,.80}) w.gates.push_back({{0.,y},V2::UnitX(),.35,.75,0.,.26});
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(std::abs(p.x())<.18){
      if(std::abs(std::abs(p.y())-.80)>.38) w.terrain[i].blocked=1;
      else w.terrain[i].headroom=.26;
    }
    if(p.y()<0. && std::abs(p.x())<.44){
      w.terrain[i].z=.15-.34*std::abs(p.x());
      w.terrain[i].slope=.34;
    }
  }
  w.distances();
  PlannerConfig cfg;
  cfg.gate_profile=false;
  Planner planner(w,cfg);
  ASSERT_EQ(planner.links().size(),4u);
  for(const auto& edge:planner.links()){
    EXPECT_NEAR(edge.travel_time,(edge.exit-edge.entry).norm()/cfg.gate_speed,1e-7);
    EXPECT_NEAR(edge.duration(cfg.handshake_cost),edge.travel_time+cfg.handshake_cost+
                                                   edge.departure_delay,1e-7);
    if(edge.gate==0) {EXPECT_GT(edge.grade_cost,1.);}
    else {EXPECT_NEAR(edge.grade_cost,0.,1.e-5);}
  }
  for(double sign:{1.,-1.}){
    const V2 a(sign*3.,-.8),b(-sign*3.,-.8);
    const auto flat=planner.plan(a,b,{},1.);
    ASSERT_TRUE(flat.valid() && flat.crossing);
    EXPECT_EQ(flat.crossing->gate,1);
    Track car{1,8,{0.,.8},V2::Zero(),.36,1.,.2};
    const auto detour=planner.plan(a,b,{car},1.);
    ASSERT_TRUE(detour.valid() && detour.crossing);
    EXPECT_EQ(detour.crossing->gate,0);
    const auto cleared=planner.plan(a,b,{},2.);
    ASSERT_TRUE(cleared.valid() && cleared.crossing);
    EXPECT_EQ(cleared.crossing->gate,1);
    const auto avoided=planner.plan(a,b,{},2.,1);
    ASSERT_TRUE(avoided.valid() && avoided.crossing);
    EXPECT_EQ(avoided.crossing->gate,0);
  }
}

TEST(Planner, TimeObjectivePrefersFasterDetour){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    auto xy=w.center(i);
    if(std::abs(xy.y())<.65 && std::abs(xy.x())<1.9) w.terrain[i].slope=.24;
  }
  PlannerConfig distance;
  distance.shortest=true;
  Planner time(w,{}),length(w,distance);
  const auto fast=time.plan({-3.,0.},{3.,0.},{},1.);
  const auto direct=length.plan({-3.,0.},{3.,0.},{},1.);
  ASSERT_TRUE(fast.valid() && direct.valid());
  EXPECT_GT(fast.points.back().s,direct.points.back().s+.1);
  EXPECT_LT(fast.estimate,3.4);
  EXPECT_NEAR(direct.points.back().s,6.,1.e-6);
}

TEST(Planner, SmoothTurnsRetainTheWholeRotatingEnvelopeAndBrakingDistance){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(std::abs(p.x())<.15 && std::abs(p.y())<.35) w.terrain[i].blocked=1;
  }
  w.distances();
  PlannerConfig cfg;
  Planner planner(w,cfg);
  const auto plan=planner.plan({-3.,0.},{3.,0.},{},1.);
  ASSERT_TRUE(plan.valid());
  EXPECT_GT(plan.points.back().s,6.);
  EXPECT_DOUBLE_EQ(plan.points.back().speed,0.);
  for(size_t i=1;i<plan.points.size();++i){
    const auto& a=plan.points[i-1];
    const auto& b=plan.points[i];
    EXPECT_TRUE(planner.spinSegment(a.p,b.p));
    EXPECT_GT(b.s,a.s);
    EXPECT_LE(a.speed,cfg.speed);
    EXPECT_LE(a.speed*a.speed,b.speed*b.speed+2.*cfg.braking*(b.s-a.s)+1e-8);
  }
}

TEST(Planner, FasterLevelStraightDoesNotOverrideAParkedVehicleOrShortBrakingRun){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i) if(std::abs(w.center(i).y())>.58) w.terrain[i].blocked=1;
  w.distances();
  Planner planner(w,{});
  const V2 start(-3.,0.),goal(3.,0.);
  const auto peak=[&](const V2& from,const std::vector<Track>& tracks){
    const auto route=planner.plan(from,goal,tracks,1.);
    EXPECT_TRUE(route.valid());
    double speed=0.;
    for(const auto& sample:route.points) if(sample.s>.10) speed=std::max(speed,sample.speed);
    return speed;
  };
  const Track parked{1,8,{-2.,1.75},V2::Zero(),.36,1.,.1};
  EXPECT_GT(peak(start,{}),peak(start,{parked})+.10);
  EXPECT_LE(peak({2.,0.},{}),2.55);
}

TEST(Planner, OpenGradeSpeedRequiresHeightChangeAlongTheRouteAndBrakingRoom){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const double x=w.center(i).x();
    w.terrain[i].z=std::clamp(.10+.25*x,0.,.20);
    w.terrain[i].slope=std::abs(x)<.40?.25:0.;
  }
  PlannerConfig cfg;
  cfg.shortest=true;
  Planner planner(w,cfg);
  auto centre_speed=[&](V2 a,V2 b,const std::vector<Track>& tracks={}){
    const auto route=planner.plan(a,b,tracks,1.);
    EXPECT_TRUE(route.valid());
    double nearest=10.,limit=0.;
    for(const auto& point:route.points) if(point.p.norm()<nearest){
      nearest=point.p.norm();limit=point.speed;
    }
    EXPECT_LT(nearest,.055);
    return limit;
  };
  for(double sense:{1.,-1.}){
    const V2 start(-3.*sense,0.),end=-start;
    EXPECT_NEAR(centre_speed(start,end),cfg.slope_speed,1e-5);
    EXPECT_LE(centre_speed(start,.3*end),2.);
    EXPECT_LE(centre_speed({0.,-1.8},{0.,1.8}),2.);
    Track parked{1,5,{0.,1.6},V2::Zero(),.35,1.,.8};
    EXPECT_LE(centre_speed(start,end,{parked}),2.);
  }
}

TEST(Planner, ProtectFirstAxleAtTheFarRailInEitherDirection){
  auto w=hall(true);
  auto& g=w.gates[0];g.minus_wall=1.36;g.plus_wall=1.55;
  for(int mode:{0,1,2}){
    PlannerConfig cfg;
    if(mode==1) cfg.gate_profile=false;
    if(mode==2) cfg.gate_speed=.55;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& lane:planner.links()){
      const double sign=lane.dir().dot(g.axis);
      const double shoulder=sign*g.along(lane.exit)-g.extent(sign);
      for(double delta:{.17,.218,.27}){
        const double limit=lane.speed(shoulder+delta);
        if(mode==1) EXPECT_NEAR(limit,cfg.gate_speed,1.e-6);
        else EXPECT_LE(limit,std::min(cfg.gate_speed,.68)+1.e-6);
      }
      if(mode==0){
        EXPECT_GT(lane.speed(shoulder-.20),.90);
        EXPECT_GT(lane.speed((lane.exit-lane.entry).norm()-.6),1.08);
      }
    }
  }
}

TEST(Planner, FlatPassageRequiresEqualWheelHeightsAndNoLocalBreakInGrade){
  for(int defect:{0,1,2,3}){
    auto w=hall(true);
    auto& g=w.gates.front();
    g.minus_wall=g.plus_wall=1.45;
    for(int i=0;i<w.w*w.h;++i){
      const auto p=w.center(i);
      if(defect==1 && p.y()<-.15) w.terrain[i].z=.018;
      if(defect==2 && p.y()>.15 && std::abs(p.x())<.11) w.terrain[i].slope=.045;
      if(defect==3 && p.x()>.2) w.terrain[i].z=.022;
    }
    PlannerConfig cfg;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& lane:planner.links()){
      const double length=(lane.exit-lane.entry).norm();
      EXPECT_LT(lane.speed(.52),.96);
      if(!defect){
        EXPECT_NEAR(lane.speed(length-.52),1.15,1.e-6);
        EXPECT_NEAR(lane.speed(.5*length),cfg.gate_speed,1.e-6);
      } else {
        EXPECT_LT(lane.speed(length-.52),.96);
        EXPECT_GT(lane.travel_time,length/cfg.gate_speed+.25);
      }
    }
  }
}

TEST(Planner, LevelCruiseIsConfinedToMeasuredInteriorsWithLevelWheelTracks){
  for(int defect=0;defect<=8;++defect){
    SCOPED_TRACE(defect);
    auto w=hall(true);
    auto& g=w.gates.front();
    w.mode=defect==1?"coarse":"adapted";
    g.minus_wall=g.plus_wall=defect==2?.95:1.45;
    g.face_spacing=defect==3?0.:.80;
    if(defect==4) w.terrain[w.cell({.15,.215})].z=.020;
    if(defect==5) w.terrain[w.cell({-.15,-.215})].slope=.045;
    if(defect==6) g.width=.70;
    PlannerConfig cfg;
    if(defect==7) cfg.gate_profile=false;
    if(defect==8) cfg.speed=1.35;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& lane:planner.links()){
      const double length=(lane.exit-lane.entry).norm();
      const double peak=*std::max_element(lane.limits.begin(),lane.limits.end());
      if(defect==0 || defect==8){
        EXPECT_NEAR(peak,std::min(cfg.speed,cfg.level_gate_speed),1.e-6);
        EXPECT_LE(lane.speed(.54),.951);
        EXPECT_LE(lane.speed(length-.54),1.151);
        for(size_t i=1;i<lane.limits.size();++i){
          const double lo=lane.limits[i-1],hi=lane.limits[i];
          EXPECT_LE(hi*hi-lo*lo,2.4*lane.spacing+1.e-8);
          EXPECT_LE(lo*lo-hi*hi,3.6*lane.spacing+1.e-8);
        }
      } else EXPECT_LE(peak,cfg.gate_speed);
    }
  }
}

TEST(Planner, LongDescentKeepsRearWheelsSlowUntilTheyClearTheLanding){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    w.gates.front().minus_wall=w.gates.front().plus_wall=1.55;
    for(int i=0;i<w.w*w.h;++i){
      const double d=sign*w.center(i).x();
      w.terrain[i].z=std::clamp(.10-.20*d,0.,.20);
      w.terrain[i].slope=std::abs(d)<.51?.20:0.;
    }
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& lane:planner.links()){
      const double exit=std::abs(lane.exit.x());
      if(lane.dir().x()*sign>0.){
        EXPECT_LE(lane.speed(exit-.69),.471);
        EXPECT_LE(lane.speed(exit-.77),.49);
        EXPECT_GT(lane.speed(exit-1.23),.80);
      } else EXPECT_GT(lane.speed(exit+.69),.68);
    }
  }
}

World axialAisle(){
  auto w=hall();
  w.gates.push_back({V2(-2.8,0.),V2::UnitX(),.35,.75,0.,.26});
  for(int i=0;i<w.w*w.h;++i){
    const V2 p=w.center(i);
    if(std::abs(p.x()+2.8)<.18){
      if(std::abs(p.y())>.38) w.terrain[i].blocked=1;
      else w.terrain[i].headroom=.26;
    } else if(p.x()>-2.8 && p.x()<-.70 && std::abs(p.y())>.42){
      w.terrain[i].blocked=1;
    }
  }
  w.distances();
  return w;
}

TEST(Planner, AxialApproachAndDepartureRejectABankUnderEitherWheel){
  for(double bank:{0.,-.215,.215}){
    SCOPED_TRACE(bank);
    auto w=axialAisle();
    if(bank) w.terrain[w.cell({-1.35,bank})].slope=.09;
    w.distances();
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    const auto& passage=planner.links()[0];
    const V2 open_floor(3.44,-.44);
    for(bool toward:{false,true}){
      const auto trip=toward?planner.plan(open_floor,passage.entry,{},1.):
                             planner.plan(passage.exit,open_floor,{},1.);
      ASSERT_TRUE(trip.valid());
      ASSERT_EQ(trip.lane.has_value(),bank==0.);
      if(bank) continue;
      EXPECT_EQ(trip.lane->incoming,toward);
      EXPECT_DOUBLE_EQ(trip.lane->axis.x(),toward?-1.:1.);
      EXPECT_GE(trip.lane->length,1.65);
      EXPECT_EQ(trip.crossing.has_value(),toward);
      const V2 end=toward?trip.points.back().p:trip.points.front().p;
      EXPECT_NEAR((end-passage.exit).norm(),0.,1.e-6);
    }
  }
}

TEST(Planner, ObliqueArrivalMergesOnOpenFloorBeforeTheTightAxialStrip){
  for(double sign:{-1.,1.}){
    auto w=axialAisle();
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    const auto& gate=planner.links().front();
    const V2 source(3.44,sign*1.72);
    const auto trip=planner.plan(source,gate.entry,{},1.);
    ASSERT_TRUE(trip.valid());
    ASSERT_TRUE(trip.lane);
    EXPECT_TRUE(trip.lane->incoming);
    ASSERT_TRUE(trip.crossing);
    EXPECT_TRUE(trip.lane->axis.isApprox(-V2::UnitX()));
    EXPECT_GT(trip.lane->length,1.60);
    const double merge=trip.points.back().s-trip.lane->length;
    for(const auto& x:trip.points){
      if(x.s<merge) EXPECT_TRUE(planner.spinClear(x.p));
      else EXPECT_NEAR(x.p.y(),gate.exit.y(),.001);
    }
  }
}

TEST(Planner, ObservationCostAppliesToSustainedNarrowAislesOnly){
  for(bool enclosed:{false,true}){
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const auto y=w.center(i).y();
      if(y>.425 || (enclosed && y<-.425)) w.terrain[i].blocked=1.;
    }
    w.distances();
    PlannerConfig cfg;
    Planner active(w,cfg);
    cfg.sweep=false;
    Planner passive(w,cfg);
    cfg.shortest=true;cfg.sweep=true;
    Planner length(w,cfg);
    const auto a=active.plan({-2.,0.},{2.,0.},{},1.);
    const auto b=passive.plan({-2.,0.},{2.,0.},{},1.);
    const auto c=length.plan({-2.,0.},{2.,0.},{},1.);
    ASSERT_TRUE(a.valid() && b.valid() && c.valid());
    EXPECT_NEAR(c.estimate,4.,1.e-5);
    EXPECT_DOUBLE_EQ(active.speed(w.cell(V2::Zero())),passive.speed(w.cell(V2::Zero())));
    if(enclosed) EXPECT_GT(a.estimate,b.estimate+1.);
    else EXPECT_NEAR(a.estimate,b.estimate,1.e-5);
  }
}

TEST(Planner, ShallowDescentRecoversSpeedOnlyOnTheLongFlatRunout){
  for(bool steep:{false,true}){
    auto w=hall(true);
    auto& gate=w.gates.front();
    gate.minus_wall=.72;gate.plus_wall=1.60;
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      w.terrain[i].z=std::clamp(.20*(p.x()-.5),0.,.20);
      if(p.x()>.5 && p.x()<1.5)
        w.terrain[i].slope=steep && p.y()>.15?.29:.20;
    }
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& edge:planner.links()) if(edge.dir().x()<0.){
      EXPECT_LE(edge.speed(.7-edge.exit.x()),.70);
      EXPECT_LE(edge.speed(.3-edge.exit.x()),.70);
      const double level=edge.speed(-.65-edge.exit.x());
      if(steep) EXPECT_LE(level,.951);
      else EXPECT_GT(level,1.05);
      EXPECT_LE(edge.speed(.29),.951);
    }
  }
}

TEST(Planner, UpperDescentNeedsFullTyreEvidenceAndKeepsBothLandingsSlow){
  for(int defect:{0,1,2,3}){
    auto w=hall(true);
    auto& g=w.gates.front();
    g.minus_wall=1.55;g.plus_wall=1.10;
    for(int i=0;i<w.w*w.h;++i){
      const auto p=w.center(i);
      const double x=p.x()+(defect==3?.55:0.);
      w.terrain[i].z=std::clamp(-.19*(x+.12),0.,.19);
      if(x> -1.12 && x<-.12) w.terrain[i].slope=.19;
      if(p.y()<-.15 && std::abs(p.x()+.80)<.05){
        if(defect==1) w.terrain[i].slope=.26;
        if(defect==2) w.terrain[i].z+=.075;
      }
    }
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    const auto& edge=planner.links().front();
    const auto at=[&](double x){return edge.speed(edge.exit.x()-x);};
    if(!defect){
      EXPECT_GT(at(-1.18),1.10);
      EXPECT_LE(at(-1.18),1.22);
      EXPECT_LE(at(-.51),.70);
      EXPECT_LE(at(.09),.70);
      EXPECT_LT(edge.command(edge.exit.x()+1.18,1.42,true),.95);
    } else EXPECT_LE(at(-1.18),.85);
  }
}

TEST(Planner, OnlyTheConfinedExitPaysForASeparateObservationStep){
  auto w=hall(true);
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(p.x()>.27 && std::abs(p.y())>.38) w.terrain[i].blocked=1.;
  }
  w.distances();
  Planner timed(w,{});
  ASSERT_EQ(timed.links().size(),2u);
  const auto& confined=timed.links().front();
  const auto& open=timed.links().back();
  ASSERT_FALSE(timed.pivotClear(confined.exit));
  EXPECT_FALSE(timed.exitPivot(confined.exit,confined.exit,V2::UnitY(),0.,0.));
  EXPECT_GT(confined.departure_delay,.0);
  EXPECT_DOUBLE_EQ(open.departure_delay,0.);
  EXPECT_DOUBLE_EQ(confined.travel_time,open.travel_time);
  PlannerConfig cfg;cfg.sweep=false;
  Planner passive(w,cfg);
  ASSERT_EQ(passive.links().size(),2u);
  EXPECT_DOUBLE_EQ(passive.links().front().departure_delay,0.);
  cfg.shortest=true;cfg.sweep=true;
  Planner shortest(w,cfg);
  const auto route=shortest.plan({-2.,0.},{2.,0.},{},1.);
  ASSERT_TRUE(route.valid());
  EXPECT_NEAR(route.estimate,4.,.00005);
}

TEST(Planner, PassageTimingUsesTheSameLimitsInBothDirections){
  auto w=hall(true);
  auto& gate=w.gates.front();
  gate.minus_wall=1.4;
  gate.plus_wall=1.4;
  for(int i=0;i<w.w*w.h;++i){
    if(std::abs(w.center(i).x()-.8)<.25) w.terrain[i].slope=.22;
  }
  PlannerConfig cfg;
  Planner timed(w,cfg);
  ASSERT_EQ(timed.links().size(),2u);
  const auto& positive=timed.links().front();
  double length=(positive.exit-positive.entry).norm();
  EXPECT_GT(positive.travel_time,length/cfg.gate_speed);
  for(auto edge:timed.links()){
    double d=std::abs(edge.exit.x()-.8);
    EXPECT_LE(edge.speed(d),.96);
    EXPECT_LT(edge.command(d,1.12,true),edge.speed(d)-.20);
    EXPECT_DOUBLE_EQ(edge.command(d,.56,true),edge.speed(d));
    EXPECT_EQ(edge.command(d,1.12,false),edge.speed(d));
    EXPECT_GT(edge.command(d,1.88,true),0.);
    EXPECT_LT(edge.command(.025,.65,true),0.);
    EXPECT_GT(edge.speed(std::abs(edge.exit.x()+.5)),1.10);
    EXPECT_LE(edge.speed(std::abs(edge.exit.x()+1.4)),.98);
    edge.entry-=.12*edge.dir();
    EXPECT_LE(edge.speed(d),.96);
    EXPECT_GT(edge.speed(100.),.9);
    EXPECT_GT(edge.speed(-2.),.9);
  }
  cfg.gate_profile=false;cfg.gate_speed=.80;
  Planner flat(w,cfg);
  for(const auto& edge:flat.links()){
    EXPECT_NEAR(edge.travel_time,length/.80,1.e-7);
    EXPECT_DOUBLE_EQ(edge.speed(.15),.80);
  }
}
TEST(Planner, DescendingFrontAxleBrakesBeforeTheLastSteepCell){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    auto& gate=w.gates.front();
    gate.minus_wall=1.3;
    gate.plus_wall=1.3;
    for(int i=0;i<w.w*w.h;++i){
      const auto p=w.center(i);
      const double d=sign*p.x();
      w.terrain[i].z=std::clamp(.12-.27*d,0.,.24);
      // One wheel track reaches the break slightly beyond the centre.
      w.terrain[i].slope=std::abs(d)<.45+(p.y()>.15?.10:0.)?.27:0.;
    }
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    for(const auto& lane:planner.links()){
      const auto at=[&](double d){return lane.speed(std::abs(sign*lane.exit.x()-d));};
      if(lane.dir().x()*sign>0.){
        EXPECT_LE(at(-.02),.62);
        EXPECT_LE(at(.20),.61);
        EXPECT_LE(at(.65),.70);
        EXPECT_GT(at(-.83),.70);
      } else {
        EXPECT_GT(at(.20),.65);
      }
    }
  }
}

TEST(Planner, OnlyAConfirmedShallowAscentUsesTheClimbProfile){
  auto w=hall(true);
  auto& gate=w.gates.front();
  gate.minus_wall=1.2;gate.plus_wall=1.2;
  for(int i=0;i<w.w*w.h;++i){
    const double x=w.center(i).x();
    w.terrain[i].z=std::clamp(.10+.18*x,0.,.20);
    w.terrain[i].slope=std::abs(x)<.56?.18:0.;
  }
  Planner p(w,{});
  ASSERT_EQ(p.links().size(),2u);
  for(const auto& edge:p.links()){
    const double speed=edge.speed(std::abs(edge.exit.x()));
    if(edge.dir().x()>0){
      EXPECT_GT(speed,1.0);
      EXPECT_LE(edge.speed(edge.exit.x()+.76),.711);
      EXPECT_LE(edge.speed(edge.exit.x()+.36),.841);
    }
    else {
      EXPECT_LE(speed,.85);
      EXPECT_LE(edge.speed(-.76-edge.exit.x()),.551);
    }
  }
  w.terrain[w.cell({.10,.215})].slope=.29;
  Planner steep(w,{});
  ASSERT_EQ(steep.links().size(),2u);
  for(const auto& edge:steep.links()) EXPECT_LE(edge.speed(std::abs(edge.exit.x())),.85);
}

TEST(Planner, RearAxleLandingIsProtectedInBothDirections){
  auto w=hall(true);
  w.gates.front().minus_wall=1.25;
  w.gates.front().plus_wall=1.25;
  for(int i=0;i<w.w*w.h;++i){
    const double x=w.center(i).x();
    w.terrain[i].z=std::clamp(.10+.28*x,0.,.20);
    w.terrain[i].slope=std::abs(x)<.36?.28:0.;
  }
  Planner p(w,{});
  ASSERT_EQ(p.links().size(),2u);
  for(const auto& edge:p.links()){
    const double exit=std::abs(edge.exit.x());
    const bool up=edge.dir().x()>0;
    // The body centre is already on the flat when the rear axle lands.
    EXPECT_LE(edge.speed(exit-.57),up?.681:.701);
    EXPECT_GT(edge.speed(exit-1.1),.86);
    EXPECT_LE(edge.speed(exit-.12),up?.85:.701);
    EXPECT_GT(edge.speed(exit+.49),.76);
  }
}

TEST(Planner, AShortSteepLandingBrakesBeforeTheTrailingAxleRecontacts){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    for(int i=0;i<w.w*w.h;++i){
      const double x=sign*w.center(i).x();
      w.terrain[i].z=std::clamp(.15-.27*x,0.,.20);
      w.terrain[i].slope=x>-.19 && x<.56?.27:0.;
    }
    Planner p(w,{});
    ASSERT_EQ(p.links().size(),2u);
    for(const auto& edge:p.links()){
      if(sign*edge.dir().x()>0.){
        EXPECT_LT(std::abs(edge.exit.x())-.55,.50);
        EXPECT_LE(edge.speed(.13),.37);
        EXPECT_GT(edge.speed(.64),.55);
      } else {
        EXPECT_LE(edge.speed(std::abs(edge.exit.x())-.38),.61);
      }
    }
  }
}

TEST(Planner, DynamicObstacleDoesNotPoisonTheStaticMap){
  auto w=hall();Planner p(w,{});
  Track obstacle{1,3,{0,0},{0,.3},.36,4.,3.7};
  auto detour=p.plan({-2,0},{2,0},{obstacle},4.1);
  ASSERT_TRUE(detour.valid());
  for(const auto& a:detour.points) EXPECT_GT((a.p-obstacle.p).norm(),.79);
  auto direct=p.plan({-2,0},{2,0},{obstacle},5.3);
  ASSERT_TRUE(direct.valid());
  EXPECT_NEAR(direct.points.back().s,4.,1e-6);
  auto blocked=p.plan({-2,0},{0,0},{obstacle},4.);
  EXPECT_EQ(blocked.error,"GOAL_OCCUPIED");
}

TEST(Planner, ApproachesACrossingFromOutsideItsSweptWidth){
  auto w=hall();
  Planner planner(w,{});
  for(double sign:{-1.,1.}){
    Track car{8,6,{0.,-1.12*sign},{0.,1.35*sign},.43,2.,1.5};
    auto wait=planner.plan({-2.3,0.},{2.,0.},{car},2.05);
    ASSERT_TRUE(wait.valid());
    ASSERT_TRUE(wait.yielding);
    EXPECT_GT(wait.points.back().s,.65);
    EXPECT_NEAR(wait.points.back().speed,0.,1.e-6);
    EXPECT_NEAR(wait.points.back().p.y(),0.,1.e-6);
    for(const auto& p:wait.points) EXPECT_LT(p.p.x(),-kRadius-car.radius-.14);
    // A changed movement or a cleared view must restore a complete route.
    for(const V2& velocity:{V2(0.,-sign),V2(0.,0.)}){
      car.v=velocity;
      auto clear=planner.plan(wait.points.back().p,{2.,0.},{car},2.06);
      ASSERT_TRUE(clear.valid());
      EXPECT_FALSE(clear.yielding);
      EXPECT_NEAR(clear.points.back().p.x(),2.,1.e-6);
    }
  }
}

TEST(Planner, ReservesAnApproachingTrackAcrossTheBrakingHorizon){
  auto w=hall();
  Planner planner(w,{});
  Track car{7,8,{.65,0.},{-.7,0.},.40,3.,2.3};
  const V2 start(-2.,0.);
  auto route=planner.plan(start,{2.,0.},{car},3.1);
  ASSERT_TRUE(route.valid());
  for(const auto& p:route.points){
    for(double t=3.1;t<4.55;t+=.05)
      EXPECT_GT((p.p-car.position(t)).norm(),kRadius+car.radius+.09);
  }
  // The extra horizon may cause a detour, but cannot occupy the
  // current position while immediate stopping room is available.
  car.p={-.45,0.};
  EXPECT_TRUE(planner.plan(start,{2.,0.},{car},3.1).valid());
  car.p={-1.,0.};
  EXPECT_EQ(planner.plan(start,{2.,0.},{car},3.1).error,"START_OCCUPIED");
}

TEST(Planner, SlowBeforeTheLeadingWheelReachesAnOffCentreGrade){
  auto w=hall(true);
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(std::abs(p.x()-.13)<.04 && std::abs(p.y()-.215)<.04)
      w.terrain[i].slope=.22;
  }
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  for(const auto& link:planner.links()){
    const V2 braking=V2(.13,0.)-.48*link.dir();
    EXPECT_LE(link.speed((braking-link.exit).norm()),.94);
  }
}
TEST(Planner, YieldBeforeAClosingVehicleOccupiesTheStartWhileGoalIsBlocked){
  auto w=hall();
  Planner planner(w,{});
  const V2 from(-1.,0.);
  std::vector<Track> cars={{1,10,{.8,0.},{-.66,.02},.4,1.,0.},
                           {2,8,{2.,0.},{0.,0.},.38,1.,0.}};
  EXPECT_EQ(planner.plan(from,{2.,0.},cars,1.).error,"GOAL_OCCUPIED");
  const V2 slide=planner.yieldVelocity(from,V2::Zero(),cars,1.);
  EXPECT_GT(slide.norm(),.85);
  EXPECT_GE(-slide.x(),-.025);
  auto visible=[&](const V2& candidate){return slide.y()*candidate.y()<0.;};
  const V2 alternative=planner.yieldVelocity(from,V2::Zero(),cars,1.,visible);
  EXPECT_GT(alternative.norm(),.75);
  EXPECT_TRUE(visible(alternative));
  EXPECT_TRUE(planner.yieldVelocity(from,V2::Zero(),cars,1.,
                                   [](const V2&){return false;}).isZero());
  for(int j=1;j<=24;++j){
    const V2 p=from+slide*(.04*j);
    EXPECT_TRUE(planner.spinClear(p));
    EXPECT_GT((p-cars[0].position(1.14+.04*j)).norm(),kRadius+cars[0].radius);
  }
  cars[0].v.x()=.64;
  EXPECT_TRUE(planner.yieldVelocity(from,V2::Zero(),cars,1.).isZero());
  cars[0].v={0.,.65};
  EXPECT_TRUE(planner.yieldVelocity(from,V2::Zero(),cars,1.).isZero());
  cars[0].v={-.65,0.};
  EXPECT_TRUE(planner.yieldVelocity(from,V2::Zero(),cars,2.).isZero());
  w.terrain[w.cell(from)].blocked=1;w.distances();
  EXPECT_TRUE(Planner(w,{}).yieldVelocity(from,V2::Zero(),cars,1.).isZero());
}

TEST(Planner, LeaveRoomToScanWhenALargeCrossingTrackStartsMoving){
  const V2 start(-1.28,-.4),velocity(1.45,-1.1),command(.75,-.6);
  Track car{1,20,V2::Zero(),{0.,-.45},.45,2.,.4};
  // At closest approach the swept disks miss by 9 cm. Replanning
  // after the next exposure can put the start inside the other car.
  const V2 stop=start+.1275*velocity+.24*command;
  EXPECT_GT(std::abs(stop.x())-car.radius-kRadius,.055);
  EXPECT_TRUE(car.crossesStop(start,velocity,command,2.16));
  EXPECT_FALSE(car.crossesStop(start,velocity,-command,2.16));
  EXPECT_FALSE(car.crossesStop(start,velocity,command,2.75));
  car.hits=4;
  EXPECT_FALSE(car.crossesStop(start,velocity,command,2.16));
  car.hits=20;car.v=-car.v;
  EXPECT_FALSE(car.crossesStop(start,velocity,command,2.16));
}

TEST(Planner, ACarCanReachTheStoppingPointAfterTheVelocityRollout){
  const V2 start(-1.02,-.70),velocity(1.16,-1.00),command(.87,-.72);
  Track car{1,30,V2::Zero(),{0.,-.51},.46,4.20,1.};
  const V2 stop=start+.1275*velocity+.24*command;
  EXPECT_GT(car.separation(stop,4.90),kRadius+.055);
  EXPECT_TRUE(car.crossesStop(start,velocity,command,4.30));
  EXPECT_FALSE(car.crossesStop(start,velocity,-command,4.30));
  EXPECT_FALSE(car.crossesStop(start,velocity,V2::Zero(),4.30));
  EXPECT_FALSE(car.crossesStop(start,velocity,command,4.95));
  car.v=-car.v;
  EXPECT_FALSE(car.crossesStop(start,velocity,command,4.30));
  car.v=-car.v;car.hits=1;
  EXPECT_FALSE(car.crossesStop(start,velocity,command,4.30));
}

TEST(Planner, CannotYieldByRacingIntoACrossingVehiclesLane){
  auto w=hall();
  Planner planner(w,{});
  for(int sign:{-1,1}){
    const V2 p(-.95*sign,-.67),v(.95*sign,-.79);
    Track car{1,34,V2::Zero(),{0.,-.51},.458,6.20,3.};
    const auto closing=[&](const V2& u){return u.x()*sign>.02 && u.y()<-.20;};
    // A transient increase in radial distance does not justify giving
    // up lateral clearance while the other vehicle advances.
    EXPECT_TRUE(planner.yieldVelocity(p,v,{car},6.36,closing).isZero());
    const V2 clear=planner.yieldVelocity(p,v,{car},6.36);
    ASSERT_GT(clear.norm(),.55);
    const V2 coast=p+.14*v+.48*clear.normalized();
    EXPECT_LT(sign*coast.x(),-kRadius-car.radius-.088);
    // If the fast yield direction is blind, the slow withdrawal must
    // still stay on this side of the track.
    const V2 slow=planner.escape({-.76*sign,-.46},{2.*sign,-2.},{car},6.36);
    EXPECT_LE(sign*slow.x(),1.e-6);
  }
}

TEST(Planner, WithdrawalCannotDriveThroughAnOccupiedStart){
  auto w=hall();
  Planner planner(w,{});
  const V2 start(-.71,0),goal(2,0);
  std::vector<Track> objects={{1,4,{0,0},{0,0},.44,1.,.7}};
  EXPECT_EQ(planner.plan(start,goal,objects,1.).error,"START_OCCUPIED");
  EXPECT_LT(planner.escape(start,goal,objects,1.).x(),-.08);
  objects.push_back({2,4,{-1.42,0},{0,0},.44,1.,.7});
  EXPECT_TRUE(planner.escape(start,goal,objects,1.).isZero());
  w.terrain[w.cell(start)].blocked=1;w.distances();
  EXPECT_TRUE(Planner(w,{}).escape(start,goal,{objects[0]},1.).isZero());
}

TEST(OnlineMap, ClearingRequiresSupportAndIndependentRaysAtAllHeights){
  for(int missing:{0,1,2,3,4}){
    auto w=hall();
    std::vector<int> patch;
    for(int dx=-3;dx<=3;++dx) for(int dy=-3;dy<=3;++dy){
      int i=w.cell({dx*.05,dy*.05});
      patch.push_back(i); w.terrain[i].blocked=1;w.terrain[i].headroom=.05;
    }
    w.distances();
    OnlineMap live(w);
    Planner p(w,{});
    ASSERT_FALSE(p.segment({-2,0},{2,0}));
    for(int k=0;k<12;++k){
      Motion m=stationary({missing==4 || k%2?1.6:-1.6,0.});
      m.t=1.+.25*k;
      m.sensor={{m.base.p.x(),0.,.24},Q::Identity()};
      Cloud cloud;
      for(int i:patch){
        const auto xy=w.center(i);
        auto ray=[&](double z,double scale=1.){
          cloud.push_back(((V3(xy.x(),xy.y(),z)-m.sensor.p)*scale).cast<float>());
        };
        if(missing!=1) ray(.0);
        ray(.088,1.28);
        ray(.186,1.28);
        if(missing!=2) ray(.34,1.28);
        if(missing==3) ray(.295);
      }
      live.observe(cloud,m);
      live.observe(cloud,m);
      if(k==0) {EXPECT_FALSE(live.apply(m.t,m.base.xy()));}
    }
    EXPECT_EQ(live.apply(5.,{1.6,0.}),missing==0);
    EXPECT_EQ(live.cleared(),missing==0?49:0);
    p.refresh();
    EXPECT_EQ(p.segment({-2,0},{2,0}),missing==0);
    EXPECT_FALSE(live.apply(7.,{1.6,0.}));
  }
}

TEST(OnlineMap, OnlyPersistentTallStructuresCloseTheRoute){
  for(int kind:{0,1,2}){
    auto w=hall();
    OnlineMap live(w);
    Planner p(w,{});
    for(int k=0;k<12;++k){
      Motion m=stationary({k%2?1.6:-1.6,0.});
      m.t=1.+.25*k;
      m.sensor={{m.base.p.x(),0.,.24},Q::Identity()};
      Cloud cloud;
      for(int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy){
        auto ray=[&](double z){
          cloud.push_back((V3(dx*.05,dy*.05,z)-m.sensor.p).cast<float>());
        };
        ray(.14);
        if(kind!=1) ray(.73);
        if(kind==2) ray(.0);
      }
      live.observe(cloud,m);
      if(k<7) {EXPECT_FALSE(live.apply(m.t,m.base.xy()));}
    }
    EXPECT_FALSE(live.apply(4.,{.1,0.}));
    Motion next=stationary({1.6,0.});next.t=6.;
    live.observe({},next);
    EXPECT_EQ(live.apply(6.,next.base.xy()),kind==0);
    ASSERT_TRUE(p.segment({-2,0},{2,0}));
    p.refresh();
    EXPECT_EQ(p.segment({-2,0},{2,0}),kind!=0);
    EXPECT_EQ(live.added(),kind==0?9:0);
  }
}

TEST(Planner, TwoCellsOfPerimeterUncertaintyFollowTheDrawingAndSurviveRefresh){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i) if(w.center(i).x()>3.5) w.terrain[i].blocked=1;
  w.distances();
  const V2 p(3.14,0.);
  ASSERT_TRUE(Planner(w,{}).terminal(p,0.));
  w.reservePerimeter();
  w.distances();
  Planner planner(w,{});
  EXPECT_FALSE(w.terrain[w.cell({3.5,0.})].blocked);
  EXPECT_TRUE(w.excluded(w.cell({3.5,0.})));
  EXPECT_FALSE(planner.terminal(p,0.));
  EXPECT_TRUE(planner.terminal({3.04,0.},0.));
  EXPECT_FALSE(planner.segment({2.8,0.},p));
  planner.refresh();
  EXPECT_FALSE(planner.terminal(p,0.));
  EXPECT_FALSE(planner.terminal({-3.60,0.},0.));
  EXPECT_FALSE(planner.terminal({0.,2.12},0.));
  EXPECT_FALSE(planner.terminal({0.,-2.12},0.));
}
TEST(Planner, ObliqueParkingCanMoveInwardOnlyAtAnEmptyVirtualPerimeter){
  for(double sign:{-1.,1.}) for(int axis:{0,1}){
    auto w=hall();
    w.reservePerimeter();w.distances();
    const V2 normal=sign*V2::Unit(axis);
    const double boundary=(axis?2.5:4.)-.125;
    const double yaw=.39;
    const V2 request=(boundary-axialSupport(yaw)+.001)*normal;
    Planner planner(w,{});
    ASSERT_FALSE(planner.poseClear(request,yaw));
    const auto result=planner.terminal(request,yaw);
    ASSERT_TRUE(result);
    EXPECT_LT(normal.dot(*result-request),-.017);
    EXPECT_LE((*result-request).norm(),.0239);
    EXPECT_TRUE(planner.poseClear(*result,yaw));
    EXPECT_FALSE(planner.terminal(request+.016*normal,yaw));
    const V2 centre=V2::Zero();
    EXPECT_TRUE(planner.plan(centre,*result,{},1.,-1,0.,yaw).valid());
    EXPECT_TRUE(planner.plan(*result,centre,{},1.,-1,yaw,0.).valid());
    // A measured obstruction close to the same edge forbids projection.
    w.terrain[w.cell(request+.40*normal)].blocked=1;
    w.distances();planner.refresh();
    EXPECT_FALSE(planner.terminal(request,yaw));
  }
}

TEST(Planner, TerminalToleranceCannotOpenAForbiddenCell){
  auto w=hall(true);
  Planner planner(w,{});
  for(double side:{-1.,1.}){
    const V2 p(1.2,side*2.185);
    ASSERT_FALSE(planner.standable(p));
    auto q=planner.terminal(p,0.);
    ASSERT_TRUE(q);
    EXPECT_TRUE(planner.standable(*q));
    EXPECT_LT((*q-p).norm(),.024);
    EXPECT_FALSE(planner.terminal(p,kPi/4));
    EXPECT_FALSE(planner.terminal({1.2,side*2.26},0.));
    const V2 seam(1.225,side*2.185);
    auto slide=planner.terminal(seam,0.);
    ASSERT_TRUE(slide);
    EXPECT_DOUBLE_EQ(slide->x(),seam.x());
    EXPECT_LT((*slide-seam).norm(),.024);
    EXPECT_FALSE(planner.terminal({1.2,side*2.15},kPi/4));
    EXPECT_TRUE(planner.terminal({1.2,side*2.15},0.));
  }
  EXPECT_FALSE(planner.terminal({0.,0.},0.));
  EXPECT_FALSE(planner.terminal({0.,.8},0.));
  EXPECT_FALSE(planner.terminal({0.,9.},0.));
}

TEST(Planner, TerminalOutsideRailsMayRecoverPaddingButNotOverlap){
  auto w=hall(true);
  w.gates[0].minus_wall=1.2;
  w.gates[0].plus_wall=.80;
  Planner planner(w,{});
  for(double side:{-1.,1.}){
    const double end=w.gates[0].extent(side);
    const V2 target(side*(end+kRadius+.012),.034);
    auto result=planner.terminal(target,kPi/4);
    ASSERT_TRUE(result);
    EXPECT_FALSE(planner.poseClear(target,kPi/4));
    EXPECT_TRUE(planner.spinClear(*result));
    EXPECT_DOUBLE_EQ(target.y(),result->y());
    EXPECT_GT((*result-target).x()*side,0.);
    EXPECT_LT((*result-target).norm(),.024);
    EXPECT_FALSE(planner.terminal({side*(end+kRadius-.002),.034},kPi/4));
    EXPECT_FALSE(planner.terminal({side*end,.034},kPi/4));
  }
}
TEST(Spin, UprightTranslationDoesNotImplyRoomForRotation){
  auto w=hall();
  for(int x=20;x<=140;++x) {
    const int j=w.cell({w.origin.x()+x*w.res,.40});
    w.terrain[j].headroom=.30;
  }
  Planner planner(w,{});
  for(auto y:{.0,-2.15}){
    V2 from(-.1,y);
    ASSERT_TRUE(planner.standable(from));
    EXPECT_FALSE(planner.spinClear(from));
    EXPECT_TRUE(planner.spinClear({0.,-1.0}));
    PlannerConfig cfg;cfg.sweep=false;
    Navigator nav(w,cfg);
    ASSERT_TRUE(nav.accept({{1.7,y},0.},1.));
    Perception scene(w);scene.stamp=1.;
    auto m=stationary(from);m.t=1.;
    Gimbal g;g.connected=true;g.want_upright=true;g.joints.roll=kPi/2;
    const auto cmd=nav.update(m,scene,g,1.);
    EXPECT_EQ(nav.phase(),Phase::drive);
    EXPECT_TRUE(nav.spinRestricted());
    EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
    EXPECT_GT(cmd.world.x(),0.);
  }
}
TEST(Spin, FinishTheTurnBeforeTheWallOnAnObliqueGrade){
  auto w=hall();
  const V2 end(1.2,-2.12),from(-.85,-1.7);
  w.terrain[w.cell(end)].slope=.18;
  Planner planner(w,{});
  ASSERT_FALSE(planner.spinClear(end));
  ASSERT_TRUE(planner.spinClear(from));
  ASSERT_TRUE(planner.fixedHeading(from,end,-.16));
  PlannerConfig cfg;cfg.sweep=false;
  Navigator nav(w,cfg);
  ASSERT_TRUE(nav.accept({end,-.16},1.));
  Perception scene(w);scene.stamp=1.;
  auto m=stationary(from,.75);m.t=1.;
  m.velocity.x()=1.25;
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  const auto cmd=nav.update(m,scene,g,1.);
  EXPECT_EQ(nav.phase(),Phase::drive);
  EXPECT_LT(cmd.yaw_rate,-.5);
  EXPECT_GT(cmd.world.x(),0.);
}
TEST(Planner, HeadingIsChangedAwayFromCloseWalls){
  auto w=hall();
  Planner planner(w,{});
  V2 goal(0.,-2.15), from(.35,-2.15);
  ASSERT_TRUE(planner.standable(goal));
  ASSERT_LT(w.clear(goal),kRadius);
  auto turn=planner.turningPoint(from,goal,kPi,0.);
  ASSERT_TRUE(turn);
  EXPECT_GT(w.clear(*turn),kRadius+.05);
  EXPECT_TRUE(planner.segment(from,*turn));
  EXPECT_TRUE(planner.segment(*turn,goal));
  EXPECT_FALSE(planner.turningPoint(from,goal,kPi,kPi/4));
  EXPECT_FALSE(planner.turningPoint(from,goal,kPi/4,0.));
  PlannerConfig cfg;cfg.sweep=false;
  Navigator nav(w,cfg);
  ASSERT_TRUE(nav.accept({goal,0.},1.));
  Perception scene(w);scene.stamp=1.;
  auto m=stationary(from,kPi);m.t=1.;
  Gimbal g;g.connected=true;g.want_upright=true;g.joints.roll=kPi/2;
  const auto command=nav.update(m,scene,g,1.);
  ASSERT_EQ(nav.phase(),Phase::turn);
  EXPECT_GT(command.world.y(),0.);
  EXPECT_DOUBLE_EQ(command.yaw_rate,0.);
}

TEST(Planner, TurnBetweenTwoGridRowsRequiresAnAccurateStop){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const double y=w.center(i).y();
    if(y<-.39 || y>.44) w.terrain[i].blocked=1.;
  }
  w.distances();
  const V2 from(.25,-.045),to(0.,-.045);
  Planner planner(w,{});
  ASSERT_TRUE(planner.poseClear(to,kPi));
  EXPECT_FALSE(planner.spinClear({0.,0.}));
  EXPECT_FALSE(planner.spinClear({0.,.05}));
  const auto pivot=planner.turningPoint(from,to,0.,kPi);
  ASSERT_TRUE(pivot);
  EXPECT_NEAR(pivot->y(),.025,1e-8);
  EXPECT_TRUE(planner.fixedHeading(from,*pivot,0.));
  EXPECT_TRUE(planner.fixedHeading(*pivot,to,kPi));
  PlannerConfig cfg;cfg.sweep=false;
  Navigator nav(w,cfg);
  ASSERT_TRUE(nav.accept({to,kPi},1.));
  Perception scene(w);
  Gimbal g;g.connected=true;g.want_upright=true;g.joints.roll=kPi/2;
  auto step=[&](const V2& p,double speed,double t){
    auto m=stationary(p);m.t=scene.stamp=t;m.velocity.x()=speed;
    return nav.update(m,scene,g,t);
  };
  EXPECT_DOUBLE_EQ(step(from,0.,1.).yaw_rate,0.);
  ASSERT_EQ(nav.phase(),Phase::turn);
  EXPECT_DOUBLE_EQ(step(*pivot-V2(0.,.016),0.,1.02).yaw_rate,0.);
  EXPECT_DOUBLE_EQ(step(*pivot,.08,1.04).yaw_rate,0.);
  EXPECT_GT(std::abs(step(*pivot,0.,1.06).yaw_rate),.1);
  EXPECT_DOUBLE_EQ(step(*pivot+V2(0.,.016),0.,1.08).yaw_rate,0.);
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()>.39) w.terrain[i].blocked=1.;
  w.distances();
  Planner narrower(w,{});
  EXPECT_TRUE(narrower.fixedHeading(from,to,kPi));
  EXPECT_FALSE(narrower.turningPoint(from,to,0.,kPi));
}

TEST(Planner, ObliqueParkingChecksTheEntireApproachUnderTheRequestedHeading){
  auto w=hall();
  const double angle=kPi/12;
  const V2 stop(.65,-2.12),from(-.65,-2.12);
  Planner clear(w,{});
  ASSERT_TRUE(clear.terminal(stop,angle));
  ASSERT_FALSE(clear.spinClear(stop));
  EXPECT_FALSE(clear.terminal(stop,kPi/4));
  EXPECT_TRUE(clear.fixedHeading(from,stop,angle));
  EXPECT_FALSE(clear.fixedHeading(from,stop,NAN));
  // An intermediate wall tile allows axial passage only. Both endpoints
  // still fit; the straight oblique approach now crosses a corner.
  w.terrain[w.cell({0.,-2.45})].blocked=1.;
  w.distances();
  Planner tight(w,{});
  const V2 a(-.65,-2.09),b(.65,-2.09);
  ASSERT_TRUE(tight.poseClear(a,angle));
  ASSERT_TRUE(tight.poseClear(b,angle));
  ASSERT_TRUE(tight.fixedHeading(a,b,0.));
  EXPECT_FALSE(tight.fixedHeading(a,b,angle));
  const auto pivot=tight.turningPoint(a,b,0.,angle);
  ASSERT_TRUE(pivot);
  EXPECT_TRUE(tight.spinClear(*pivot));
  EXPECT_TRUE(tight.fixedHeading(a,*pivot,0.));
  EXPECT_TRUE(tight.fixedHeading(*pivot,b,angle));
}

TEST(Perception, ARecentBroadViewProtectsOnlyAFastConfirmedTrack){
  Track a{1,6,{0.,0.},{0.,.82},.45,2.,1.};
  a.observeBounds({{-.265,-.24},{.265,.24},1});
  ASSERT_EQ(a.span_count,1);
  const Track::Bounds corner{{-.275,.18},{-.18,.26},0};
  auto slow=a;
  slow.v.y()=.43;
  EXPECT_FALSE(slow.correctFragment(corner,.2,2.1));
  auto young=a;
  young.hits=2;
  EXPECT_FALSE(young.correctFragment(corner,.2,2.1));
  auto stale=a;
  stale.span_stamp=1.75;
  EXPECT_FALSE(stale.correctFragment(corner,.2,2.1));
  ASSERT_TRUE(a.correctFragment(corner,.2,2.1));
  EXPECT_NEAR(a.p.x(),0.,.015);
  EXPECT_NEAR(a.v.y(),.82,.06);
  EXPECT_GE(a.radius,.45);
  a.stamp=2.4;
  a.observeBounds({{-.205,.1},{.205,.56},1});
  EXPECT_EQ(a.span_count,2);
}

TEST(Perception, EmergingEdgeDampsOnlyTheAmbiguousAxisOfANewTrack){
  auto replay=[](double start,bool grows){
    Tracker tracker;
    for(int i=0;i<3;++i){
      const double t=2.+.1*i;
      const V2 p(.045*i,.065*i);
      const V2 half(.18+(grows && i==2?.045:0.),.24);
      std::vector<Track> detections{{0,1,p,V2::Zero(),.40,t,start}};
      detections[0].box={p-half,p+half,1};
      tracker.match(detections,t);
    }
    EXPECT_EQ(tracker.tracks().size(),1u);
    return tracker.tracks()[0].v;
  };
  const V2 grown=replay(2.,true),rigid=replay(2.,false),established=replay(.2,true);
  ASSERT_GT(rigid.x(),.19);
  ASSERT_GT(rigid.y(),.30);
  EXPECT_NEAR(grown.y(),rigid.y(),1.e-8);
  EXPECT_LT(grown.x(),.4*rigid.x());
  EXPECT_NEAR(established.x(),rigid.x(),1.e-8);
}

TEST(Perception, CroppedMovingCornersDoNotMoveTheCentreOntoTheVisibleEdge){
  Tracker tracking;
  for(int i=0;i<11;++i){
    const double t=1.+.1*i,y=.12*i;
    const bool crop=i>=7;
    const V2 lo(crop?-.29:-.30,y-.24);
    const V2 hi(crop?-.21:.30,y+(i%2 && crop?-.08:.24));
    std::vector<Track> detections={{0,1,crop?.5*(lo+hi):V2(0.,y),
                                    V2::Zero(),crop?.25:.46,t,t}};
    detections[0].box={lo,hi,int(!crop)};
    tracking.match(detections,t);
    ASSERT_EQ(tracking.tracks().size(),1u);
    if(crop){
      const auto& track=tracking.tracks().front();
      EXPECT_NEAR(track.p.x(),0.,.025);
      EXPECT_NEAR(track.p.y(),y,.045);
      EXPECT_GT(track.v.y(),1.);
      EXPECT_GE(track.radius,.44);
      EXPECT_FALSE(track.shapeKnown());
    }
  }
  auto track=tracking.tracks().front();
  EXPECT_FALSE(track.correctFragment({{-.25,1.1},{-.2,1.3},0},.22,2.1));
  track.span_stamp=2.;
  EXPECT_FALSE(track.correctFragment({{.52,1.1},{.62,1.3},0},.22,2.1));
  EXPECT_FALSE(track.correctFragment({{-.25,1.1},{-.2,1.3},1},.22,2.1));
}

TEST(Perception, TwoInteriorSliversBelongToOneCarButAnOutsideEdgeIsRetained){
  for(bool outside:{false,true}){
    Tracker tracker;
    for(int i=0;i<9;++i){
      const double t=1.+.1*i,y=.1*i;
      std::vector<Track> detections;
      auto patch=[&](double x,double dy,double w,double h,double r,bool broad){
        const V2 centre(x,y+dy),half(w*.5,h*.5);
        detections.push_back({0,1,centre,V2::Zero(),r,t,t});
        detections.back().box={centre-half,centre+half,int(broad)};
      };
      if(i<7) patch(0.,0.,.6,.48,.46,true);
      else {
        patch(-.24,0.,.08,.45,.36,false);
        patch(outside?.46:.17,.19,.18,.04,.21,false);
      }
      tracker.match(detections,t);
    }
    ASSERT_EQ(tracker.tracks().size(),outside?2u:1u);
    EXPECT_EQ(tracker.tracks().front().hits,9);
    EXPECT_NEAR(tracker.tracks().front().p.x(),0.,.025);
  }
}

TEST(Perception, GlimpsesCannotTurnAParkedVehicleIntoAFastTarget){
  Track obstacle{1,1,{0.,0.},{0.,0.},.41,1.,1.};
  for(int k=1;k<=10;++k) obstacle.correct({0.,0.},.41,1.+k*.10);
  EXPECT_GT(obstacle.lifetime(),1.35);
  obstacle.correct({.37,-.2},.21,2.1);
  EXPECT_LT(obstacle.v.norm(),.18);
  obstacle.correct({0.,0.},.41,2.2);
  EXPECT_LT(obstacle.v.norm(),.18);
  for(int k=1;k<=4;++k) obstacle.correct({0.,.135*k},.41,2.2+k*.1);
  EXPECT_GT(obstacle.v.y(),1.2);
  EXPECT_LT(obstacle.lifetime(),1.);
  for(int k=1;k<=4;++k) obstacle.correct({0.,.54},.41,2.6+k*.1);
  EXPECT_LT(obstacle.v.norm(),.10);
}

TEST(Perception, ARepeatedSingleFaceCannotLaunchAParkedTrack){
  for(const V2& direction:{V2(0.,-1.),V2(.8,.6)}){
    Track car{1,1,V2::Zero(),V2::Zero(),.45,1.,1.};
    for(int k=1;k<=9;++k) car.correct({0.,0.},.45,1.+k*.1);
    ASSERT_TRUE(car.parked());
    car.correct(.20*direction,.44,2.);
    car.correct(.21*direction,.44,2.1);
    EXPECT_TRUE(car.parked());
    EXPECT_TRUE(car.v.isZero());
    EXPECT_LT(car.position(3.).norm(),.025);
    EXPECT_GT(car.radius,.55);
    EXPECT_GT(car.lifetime(),1.);
    car.correct(.008*direction,.45,3.05);
    EXPECT_TRUE(car.parked());
    EXPECT_LT(car.radius,.47);
    car.correct(.049*direction,.45,3.15);
    car.correct(.097*direction,.45,3.25);
    EXPECT_FALSE(car.parked());
    EXPECT_GT(car.v.dot(direction),.20);
  }
}

TEST(Perception, ConsistentSlowMotionAndDeparturesDoNotFreeze){
  for(const double speed:{.24,.32,.75,1.25}){
    Track vehicle{1,1,{0.,0.},{0.,0.},.45,1.,1.};
    for(int step=1;step<=15;++step){
      vehicle.correct({.006*std::sin(step),speed*.10*step},.45,1.+.1*step);
      if(step>=4){
        EXPECT_FALSE(vehicle.parked());
        EXPECT_NEAR(vehicle.v.y(),speed,.075);
        EXPECT_LT(std::abs(vehicle.v.x()),.08);
      }
    }
    for(int i=1;i<=7;++i)
      vehicle.correct({.0,1.5*speed},.45,2.5+.10*i);
    EXPECT_TRUE(vehicle.parked());
    EXPECT_TRUE(vehicle.v.isZero());
    for(int i=1;i<=9;++i)
      vehicle.correct({-.10*i*speed,1.5*speed},.45,3.2+.10*i);
    EXPECT_FALSE(vehicle.parked());
    EXPECT_NEAR(vehicle.v.x(),-speed,.075);
  }
}

TEST(Perception, DepartingAfterABlindArcDoesNotLeaveAParkedGhost){
  for(bool two:{false,true}){
    Tracker tracker;
    auto detect=[&](double t,double x,bool at_origin=false){
      std::vector<Track> boxes={{0,1,{x,0.},{0.,0.},.40,t,t}};
      if(at_origin) boxes.push_back({0,1,{.01,0.},{0.,0.},.39,t,t});
      tracker.match(boxes,t);
    };
    for(int k=1;k<=8;++k) detect(.1*k,0.);
    ASSERT_TRUE(tracker.tracks().front().parked());
    detect(2.,-.43);
    ASSERT_TRUE(tracker.tracks().front().parked());
    ASSERT_GT(tracker.tracks().front().radius,.72);
    detect(2.1,-.51,two);
    detect(2.2,-.57,two);
    ASSERT_EQ(tracker.tracks().size(),two?2u:1u);
    const auto& first=tracker.tracks().front();
    EXPECT_EQ(first.parked(),two);
    EXPECT_LT(first.radius,.46);
    if(two) EXPECT_LT(first.p.norm(),.03);
    else {
      EXPECT_LT(first.p.x(),-.48);
      EXPECT_LT(first.v.x(),-.34);
    }
  }
}

TEST(Perception, AssociationUsesBothObservationsBeforeUpdatingEitherTrack){
  Tracker tracker;
  std::vector<Track> boxes={{0,1,{-.29,0.},{0.,0.},.40,1.,1.},
                            {0,1,{.29,0.},{0.,0.},.39,1.,1.}};
  tracker.match(boxes,1.);
  boxes={{0,1,{.06,0.},{0.,0.},.43,1.24,1.24},
         {0,1,{.45,0.},{0.,0.},.38,1.24,1.24}};
  tracker.match(boxes,1.24);
  ASSERT_EQ(tracker.tracks().size(),2u);
  for(const auto& o:tracker.tracks()){
    EXPECT_EQ(o.hits,2);
    EXPECT_NEAR(o.last_measurement.x(),o.id==1?.06:.45,1.e-12);
  }
  boxes={{0,1,{2.25,0.},{0.,0.},.40,1.34,1.34}};
  tracker.match(boxes,1.34);
  ASSERT_EQ(tracker.tracks().size(),3u);
  EXPECT_EQ(tracker.tracks().back().hits,1);
}

TEST(Perception, AdjacentMovingFacesRemainSeparateAndAgeOut){
  auto world=hall();Perception scene(world);
  auto m=stationary({-1.35,0});
  for(int k=0;k<6;++k){
    Cloud cloud;
    for(double side:{-.30,.30})
      for(double y=-.27;y<=.27;y+=.03)
        for(double z=.10;z<.25;z+=.03)
          cloud.push_back((m.sensor.inverse()*V3(.05*k,y+side,z)).cast<float>());
    m.t=1.+k*.1;scene.observe(cloud,m);
  }
  auto tracks=scene.active(m.t);
  ASSERT_EQ(tracks.size(),2u);
  EXPECT_LT(tracks[0].p.y()*tracks[1].p.y(),0.);
  for(const auto& o:tracks){EXPECT_GE(o.hits,5);EXPECT_GT(o.v.x(),.3);}
  EXPECT_TRUE(scene.active(m.t+1.).empty());
  const auto unseen=scene.obstacles(m.t+1.);
  ASSERT_EQ(unseen.size(),2u);
  for(const auto& o:unseen){EXPECT_TRUE(o.unseen);EXPECT_TRUE(o.v.isZero());}
  EXPECT_TRUE(scene.obstacles(m.t+5.).empty());
  scene.clear();
  EXPECT_TRUE(scene.obstacles(m.t+1.).empty());
}

TEST(Perception, OnlyRepeatedThroughRaysCanClearAnUnseenVehicleEarly){
  auto w=hall();
  auto m=stationary({-1.7,0.});
  m.sensor={{-1.6,0.,.15},Q::Identity()};
  for(int mode=0;mode<6;++mode){
    OccupancyHistory history;
    m.t=1.4;
    Track car{7,8,V2::Zero(),{-.22,.15},.43,m.t,1.};
    car.last_extent=.43;
    history.observe(w,{},m,{car});
    m.t=1.6;
    car.p.x()-=.18;car.last_extent=.22;car.stamp=m.t;
    history.observe(w,{},m,{car});
    std::vector<Track> result{car};
    history.append(m.t,result);
    EXPECT_EQ(result.size(),1u);
    for(int frame=0;frame<2;++frame){
      Cloud rays;
      m.t=2.5+frame*(mode==4?.5:.1);
      for(double y:{-.1,.0,.1}){
        double z=mode==2?.39:mode==3?.02:.15;
        const double range=mode==1?1.58:2.1;
        rays.emplace_back(range,mode==5?.01:y*range/1.6,z-.15);
      }
      history.observe(w,rays,m,{});
      result.clear();history.append(m.t,result);
      if(mode==0 && frame==1){EXPECT_TRUE(result.empty());continue;}
      ASSERT_EQ(result.size(),1u);
      EXPECT_TRUE(result[0].p.isZero());
      EXPECT_TRUE(result[0].v.isZero());
      EXPECT_DOUBLE_EQ(result[0].stamp,1.4);
    }
  }
}

TEST(Planner, HeadOnApproachKeepsAnExitToTheSideOrRear){
  auto w=hall();
  Planner planner(w,{});
  const V2 start(-1.60,0.),goal(2.85,0.);
  for(double gap:{2.75,2.35,1.88,1.61}){
    Track car{1,9,start+V2(gap,0.),{-.45,0.},.40,1.,.1};
    auto path=planner.plan(start,goal,{car},1.10);
    ASSERT_TRUE(path.valid()) << path.error;
    ASSERT_GT(path.points.size(),10u);
    for(const auto& q:path.points){
      if(std::abs(q.p.y())>.78) break;
      EXPECT_LT(q.p.x()-start.x(),.16);
    }
    car.v.x()=.45;
    auto leaving=planner.plan(start,goal,{car},1.10);
    ASSERT_TRUE(leaving.valid()) << leaving.error;
    EXPECT_GT(leaving.points.at(6).p.x(),start.x()+.07);
  }
}

TEST(Perception, BlindLaneReservationAccountsForLateralCoast){
  const auto w=hall();
  for(double sign:{-1.,1.}) for(double speed:{-1.25,0.,1.25}){
    auto m=stationary({-1.1*sign,-.65});
    m.t=2.;
    m.velocity.x()=speed*sign;
    Track car{1,12,V2::Zero(),{0.,-.62},.46,m.t,1.};
    car.last_extent=.46;
    OccupancyHistory history;
    history.observe(w,{},m,{car});
    std::vector<Track> active;
    history.append(2.98,active);
    ASSERT_FALSE(active.empty());
    if(speed>0.) EXPECT_LT(active.back().p.y(),-.80);
    else EXPECT_EQ(active.size(),1u);
    active.clear();
    history.append(3.50,active);
    EXPECT_EQ(active.size(),1u);
  }
}

TEST(Perception, AnIncomingVehicleReservesItsLaneOnlyAcrossAShortBlindArc){
  const auto w=hall();
  auto m=stationary({-1.65,.35});
  m.t=2.;
  for(const V2& velocity:std::array<V2,4>{{{-.65,.02},{.65,0.},{0.,.65},{-.15,0.}}}){
    OccupancyHistory history;
    Track car{3,9,V2::Zero(),velocity,.43,m.t,1.};
    car.last_extent=.42;
    history.observe(w,{},m,{car});
    std::vector<Track> tracks;
    history.append(2.94,tracks);
    ASSERT_FALSE(tracks.empty());
    EXPECT_TRUE(tracks.front().p.isZero());
    if(velocity.x()<-.6) EXPECT_LT(tracks.back().p.x(),-.85);
    else EXPECT_EQ(tracks.size(),1u);
    for(const auto& o:tracks){
      EXPECT_TRUE(o.unseen);
      EXPECT_TRUE(o.v.isZero());
      EXPECT_DOUBLE_EQ(o.stamp,2.);
    }
    tracks.clear();history.append(3.5,tracks);
    EXPECT_EQ(tracks.size(),1u);
    tracks={car};history.append(3.2,tracks);
    EXPECT_EQ(tracks.size(),1u);
    EXPECT_FALSE(tracks.front().unseen);
  }
}

TEST(Perception, MatchingHistoryOutlivesPredictionButRequiresAConsistentReturn){
  for(int scenario=0;scenario<5;++scenario){
    Tracker tracker;
    const auto observe=[&](double t,double x,double radius=.36){
      std::vector<Track> boxes={{0,1,{x,0.},V2::Zero(),radius,t,t}};
      tracker.match(boxes,t);
    };
    for(int i=0;i<7;++i) observe(1.+.10*i,.035*i);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const Track old=tracker.tracks().front();
    ASSERT_EQ(old.hits,7);
    ASSERT_LT(old.lifetime(),1.);
    const double gap=scenario==1?1.82:1.1;
    std::vector<Track> empty;
    tracker.match(empty,old.stamp+1.);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const double x=scenario==2?old.p.x()-.23:old.position(old.stamp+gap).x();
    if(scenario==4){
      std::vector<Track> clutter(48,{0,1,{x,0.},V2::Zero(),.36,old.stamp+gap,old.stamp+gap});
      tracker.match(clutter,old.stamp+gap);
      EXPECT_EQ(tracker.tracks().size(),48u);
    }else observe(old.stamp+gap,x,scenario==3?.70:.36);
    const auto& current=tracker.tracks().back();
    EXPECT_EQ(current.id==old.id,scenario==0);
    EXPECT_EQ(current.hits,scenario==0?8:1);
  }
}

TEST(Perception, ParkedVehicleNeedsSeveralBroadViewsToRecoverAdjacentSpace){
  Track parked{1,1,{0.,0.},{0.,0.},.47,1.,1.};
  const Track::Bounds observed{{-.31,-.24},{.31,.24},1};
  auto w=hall();
  Planner planner(w,{});
  const auto route=[&](double y){
    return planner.plan({-1.6,1.2},{0.,y},{parked},parked.stamp);
  };
  for(int i=1;i<=6;++i){
    parked.correct({0.,0.},.47,1.+.1*i);
    parked.observeBounds(observed);
    if(i<=5){
      EXPECT_FALSE(parked.shapeKnown());
      EXPECT_EQ(route(.85).error,"GOAL_OCCUPIED");
    }
  }
  ASSERT_TRUE(parked.shapeKnown());
  EXPECT_TRUE(route(.85).valid());
  EXPECT_EQ(route(.73).error,"GOAL_OCCUPIED");
  const double d=parked.separation({.02,.85},1.6);
  parked.observeBounds({{-.12,-.11},{.12,.13},0});
  EXPECT_DOUBLE_EQ(d,parked.separation({.02,.85},1.6));
  parked.observeBounds({{-.12,.32},{.11,.35},0});
  EXPECT_LT(parked.separation({.02,.85},1.6),d);
  parked.correct({.15,.01},.47,1.7);
  parked.observeBounds(observed);
  EXPECT_FALSE(parked.shapeKnown());
  EXPECT_EQ(route(.85).error,"GOAL_OCCUPIED");
}

TEST(Perception, RestoreOnlyARepeatedParkedFaceAndKeepTheOtherHalfOfTheDisk){
  auto w=hall();
  Planner planner(w,{});
  for(int axis:{0,1}) for(double sign:{-1.,1.}){
    Track vehicle{1,18,V2::Zero(),V2::Zero(),.49,1.,.2};
    const V2 n=sign*V2::Unit(axis),u=V2::Unit(1-axis);
    const V2 half=.30*u+.24*n.cwiseAbs();
    vehicle.box={-half,half,8};
    vehicle.quiet=4;
    vehicle.departing=1;
    vehicle.observeBounds({-.16*u,.16*u,1});
    ASSERT_FALSE(vehicle.shapeKnown());
    vehicle.departing=0;
    const V2 near=.83*n;
    const auto approach=[&]{
      return planner.plan(near+.95*n,near,{vehicle},vehicle.stamp);
    };
    EXPECT_EQ(approach().error,"GOAL_OCCUPIED");
    const auto observe=[&](double t,double width,double offset){
      const V2 mid=(.22+offset)*n;
      const V2 span=width*u+.02*n.cwiseAbs();
      vehicle.stamp=t;
      vehicle.observeBounds({mid-span,mid+span,0});
    };
    for(int i=1;i<=4;++i){
      observe(2.+i*.10,.295,0.);
      observe(2.+i*.10,.295,0.);
      EXPECT_FALSE(vehicle.confirmedFace(vehicle.stamp));
    }
    observe(2.5,.295,.006);
    ASSERT_TRUE(vehicle.confirmedFace(2.5));
    EXPECT_FALSE(vehicle.shapeKnown());
    EXPECT_TRUE(approach().valid());
    EXPECT_NEAR(vehicle.separation(near,2.6),.83-.246-.070,1.e-9);
    EXPECT_NEAR(vehicle.separation(-near,2.6),.83-.49,1.e-9);
    EXPECT_NEAR(vehicle.separation(.83*u,2.6),.83-.49,1.e-9);
    EXPECT_NEAR(vehicle.separation(near,4.1),.83-.49,1.e-9);
    EXPECT_TRUE(StopLoad::beside(vehicle,near+.25*n,near,2.6));
    vehicle.unseen=true;
    EXPECT_FALSE(vehicle.confirmedFace(2.6));
    vehicle.unseen=false;
    vehicle.v=.11*u;
    EXPECT_FALSE(vehicle.confirmedFace(2.6));
    vehicle.v.setZero();
    observe(2.6,.29,.04);
    EXPECT_FALSE(vehicle.confirmedFace(2.6));
    EXPECT_EQ(approach().error,"GOAL_OCCUPIED");
  }
}

TEST(Perception, RepeatedCornersOrAStaleReferenceCannotNarrowTheDisk){
  for(int k=0;k<7;++k){
    Track o{1,16,V2::Zero(),V2::Zero(),.49,1.,.2};
    o.quiet=4;
    o.box={{-.30,-.24},{.30,.24},k==0?4:7};
    o.departing=1;
    o.observeBounds({{-.18,-.22},{.19,.22},1});
    o.departing=0;
    for(int i=0;i<9;++i){
      const double y=k==1?.14:.24;
      const double half=k==2?.18:.30;
      const double offset=k==3?.088:0.;
      o.stamp=(k==4?4.:1.1)+(k==5?.28:.1)*i;
      if(k==6 && i==3) o.quiet=0;
      o.observeBounds({{-half+offset,y-.04},{half+offset,y},0});
      o.quiet=4;
      EXPECT_FALSE(o.confirmedFace(o.stamp))<<k;
    }
  }
}

TEST(Perception, AClippedDepartureCannotAuthorizeOrEraseTwoMeasuredFaces){
  const Track::Bounds full{{-.30,-.24},{.30,.24},1};
  Track vehicle{1,1,{0.,0.},{0.,0.},.455,1.,1.};
  for(int i=1;i<=5;++i){
    vehicle.correct({0.,0.},.455,1.+.1*i);
    vehicle.observeBounds(full);
  }
  ASSERT_TRUE(vehicle.parked());
  ASSERT_EQ(vehicle.box.observations,2);
  vehicle.correct({.30,.15},.20,1.6);
  vehicle.observeBounds({{.25,.19},{.30,.23},0});
  ASSERT_EQ(vehicle.departing,1);
  EXPECT_FALSE(vehicle.shapeKnown());
  EXPECT_EQ(vehicle.box.observations,2);
  vehicle.correct({0.,0.},.455,2.7);
  vehicle.observeBounds(full);
  ASSERT_TRUE(vehicle.shapeKnown());
  // A tentative departure restores the disk even with a previously
  // confirmed footprint. Include the new edge if the object stays.
  vehicle.correct({-.14,0.},.397,2.8);
  vehicle.observeBounds({{-.338,-.24},{.102,.24},1});
  EXPECT_FALSE(vehicle.shapeKnown());
  EXPECT_EQ(vehicle.box.observations,3);
  EXPECT_DOUBLE_EQ(vehicle.box.low.x(),-.338);
  vehicle.correct({0.,0.},.455,2.9);
  vehicle.observeBounds(full);
  EXPECT_TRUE(vehicle.shapeKnown());
  EXPECT_DOUBLE_EQ(vehicle.box.low.x(),-.338);
  // Neither an edge beyond the uncertainty band nor a full-sized
  // displacement can carry forward the old silhouette.
  for(int k=0;k<2;++k){
    auto moving=vehicle;
    moving.correct({.16,.01},k?.455:.398,3.);
    moving.observeBounds({{-.12,-.24},{k?.30:.39,.24},1});
    EXPECT_FALSE(moving.shapeKnown());
    EXPECT_EQ(moving.box.observations,0);
  }
}

TEST(Perception, PartialViewsAcrossARevolutionCannotReleaseAStableTrack){
  Track vehicle{1,1,{.012,.003},{0.,0.},.45,1.,1.};
  for(int i=1;i<=9;++i)
    vehicle.correct({i%2?.018:-.022,.01},.45,1.+i*.1);
  ASSERT_TRUE(vehicle.parked());
  vehicle.correct({-.14,.055},.38,2.);
  EXPECT_LT(vehicle.p.norm(),.05);
  EXPECT_TRUE(vehicle.v.isZero());
  ASSERT_GT(vehicle.lifetime(),1.65);
  vehicle.correct({-.12,-.07},.34,3.3);
  vehicle.correct({-.036,-.03},.444,3.4);
  vehicle.correct({-.013,.01},.455,3.5);
  ASSERT_TRUE(vehicle.parked());
  EXPECT_LT(vehicle.p.norm(),.05);
  EXPECT_TRUE(vehicle.v.isZero());
  for(int i=1;i<=5;++i) vehicle.correct({.0,.048*i},.45,3.5+.1*i);
  EXPECT_FALSE(vehicle.parked());
  EXPECT_GT(vehicle.v.y(),.30);
}

TEST(Perception, AClippedFaceInsideAMeasuredBoxConfirmsOnlyOccupancy){
  Tracker tracker;
  auto feed=[&](double t,double y,double radius,const Track::Bounds& bounds){
    std::vector<Track> detections={{0,1,{0.,y},V2::Zero(),radius,t,t}};
    detections.front().box=bounds;
    tracker.match(detections,t);
  };
  const Track::Bounds box{{-.30,-.24},{.30,.24},1};
  for(int k=1;k<=10;++k) feed(.1*k,0.,.46,box);
  ASSERT_TRUE(tracker.tracks().front().shapeKnown());
  // The scanner loses the rear face. The inferred centre of the
  // remaining strip moves even though both edges stay within the box.
  feed(1.1,.025,.45,{{-.30,-.215},{.30,.265},1});
  feed(1.2,.144,.45,{{-.29,.08},{.30,.25},0});
  feed(1.3,.160,.45,{{-.29,.10},{.30,.26},0});
  feed(1.4,.172,.45,{{-.29,.12},{.30,.272},0});
  ASSERT_EQ(tracker.tracks().size(),1u);
  const auto& stable=tracker.tracks().front();
  EXPECT_TRUE(stable.shapeKnown());
  EXPECT_TRUE(stable.v.isZero());
  EXPECT_LT(stable.p.norm(),.01);
  EXPECT_NEAR(stable.box.high.y(),.265,1.e-6);
  EXPECT_DOUBLE_EQ(stable.stamp,1.4);
  for(int k=1;k<=4;++k){
    const double y=.069*k;
    feed(1.4+.1*k,y,.45,{{-.29,y+.14},{.30,y+.24},0});
  }
  ASSERT_EQ(tracker.tracks().size(),1u);
  EXPECT_FALSE(tracker.tracks().front().parked());
  EXPECT_GT(tracker.tracks().front().v.y(),.45);
}

TEST(Perception, AChangingViewOfAWallCannotSweepOverTheStart){
  auto world=hall();
  Perception scene(world);
  auto m=stationary({-.60,.15});
  for(int k=0;k<8;++k){
    Cloud cloud;
    for(double y=-.7+.04*k;y<.69;y+=.025)
      for(double z=.10;z<.65;z+=.04)
        cloud.push_back((m.sensor.inverse()*V3(.0,y,z)).cast<float>());
    m.t=1.+k*.1;
    scene.observe(cloud,m);
    const auto tracks=scene.active(m.t);
    EXPECT_GT(tracks.size(),4u);
    for(const auto& o:tracks){
      EXPECT_TRUE(o.surface());
      EXPECT_TRUE(o.v.isZero());
      EXPECT_LT(o.radius,.14);
      EXPECT_NEAR(o.p.x(),0.,1.e-5);
    }
    Planner planner(world,{});
    const auto route=planner.plan(m.base.xy(),{1.35,.1},tracks,m.t);
    ASSERT_TRUE(route.valid())<<route.error;
    for(const auto& point:route.points)
      EXPECT_TRUE(std::abs(point.p.x())>.36 || std::abs(point.p.y())>.90);
  }
  EXPECT_GT(scene.active(m.t+1.9).size(),3u);
  EXPECT_TRUE(scene.active(m.t+3.5).empty());
  scene.clear();
  EXPECT_TRUE(scene.active(m.t).empty());
}

TEST(Perception, BeamIsNotATargetButAVehicleUnderItIs){
  auto world=hall(true);
  Perception scene(world);
  auto m=stationary({-1.25,0});
  Cloud beam;
  for(double y=-.24;y<.24;y+=.02)
    for(double z=.26;z<.37;z+=.025)
      beam.push_back((m.sensor.inverse()*V3(.21,y,z)).cast<float>());
  m.t=1.;
  scene.observe(beam,m);
  EXPECT_TRUE(scene.active(1.).empty());
  Cloud target=beam;
  for(double y=-.20;y<.20;y+=.025)
    for(double z=.08;z<.22;z+=.03)
      target.push_back((m.sensor.inverse()*V3(-.08,y,z)).cast<float>());
  m.t=1.1;
  scene.observe(target,m);
  ASSERT_EQ(scene.active(1.1).size(),1u);
  m.t=1.5;
  scene.observe(beam,m);
  EXPECT_TRUE(scene.active(1.5).empty());
}
TEST(Gimbal, SetpointAloneCannotOpenInterlock){
  Gimbal g;
  EXPECT_FALSE(g.locked());
  g.connected=true;g.spinning=true;
  EXPECT_FALSE(g.locked());
  g.spinning=false;g.joints.roll=.25;
  EXPECT_FALSE(g.locked());
  g.joints.roll=0;g.joints.yaw=2*kPi;
  EXPECT_TRUE(g.locked());
  g.joints.droll=.7;
  EXPECT_FALSE(g.locked());
}
TEST(Gimbal, LowerStopAndBetweenTickExcursions){
  Gimbal g;
  g.connected=true;
  g.observe({1.,0.,.002,0.,-1.2});
  EXPECT_TRUE(g.locked());
  g.observe({1.001,0.,.002,0.,.6});
  EXPECT_FALSE(g.locked());
  g.observe({1.002,.027,.002,0.,0.});
  g.observe({1.003,0.,0.,0.,0.});
  EXPECT_FALSE(g.locked());
  g.observe({1.04,0.,0.,0.,0.});
  EXPECT_TRUE(g.locked());
  g.observe({1.05,0.,-.006,0.,-.3});
  EXPECT_FALSE(g.locked());
  g.observe({1.06,0.,.020,0.,-.5});
  EXPECT_FALSE(g.locked());
  g.observe({1.07,0.,0.,0.,0.});
  EXPECT_FALSE(g.locked());
  g.observe({1.15,0.,0.,0.,0.});
  EXPECT_TRUE(g.locked());
}
TEST(Passage, PairedRailsOverrideRoofDepthOnBothApproaches){
  auto w=hall(true);
  auto& g=w.gates.front();
  for(int i=-50;i<=50;++i) {
    const double x=.05*i;
    if(x<-.95) w.terrain[w.cell({x,0})].z=.2;
    for(int side:{-1,1}){
      for(float h:{.08f,.17f}){
        // One rail continues beyond the lane. Include a small hole and
        // also an unrelated object after a longer interruption.
        bool wall=side>0 || (i>=-30 && i<=15 && i!=-12) || i>22;
        if(!wall) continue;
        w.volume.planes.push_back({{float(x),side*.40f,h+(x<-.95?.20f:0.f)},{0,1,0},1});
      }
    }
  }
  w.measurePassages();
  EXPECT_NEAR(g.extent(-1),1.50,1e-5);
  EXPECT_NEAR(g.extent(1),.75,1e-5);
  EXPECT_NEAR(g.face_spacing,.8,1e-5);
  Planner plan(w,{});
  ASSERT_EQ(plan.links().size(),2u);
  for(const auto& edge:plan.links()){
    double sign=edge.dir().dot(g.axis);
    EXPECT_GT(-sign*g.along(edge.entry),g.extent(-sign)+kRadius+.14);
    EXPECT_GT(sign*g.along(edge.exit),g.extent(sign)+kRadius+.14);
    EXPECT_TRUE(plan.standable(edge.entry));
    EXPECT_TRUE(plan.standable(edge.exit));
    EXPECT_FALSE(plan.segment(edge.entry,edge.exit));
    EXPECT_FALSE(plan.standable(g.center+edge.dir()*g.extent(sign)));
    auto route=plan.plan(edge.entry,edge.exit,{},1.);
    ASSERT_TRUE(route.crossing.has_value());
    EXPECT_GT(route.crossing->dir().dot(edge.dir()),.999);
  }
}

TEST(Passage, SparseRailNeedsContinuousTerrainAndOppositeFaceToBridge){
  for(int mode=0;mode<5;++mode){
    auto w=hall(true);
    for(int sign:{-1,1}) for(int i=1;i<=27;++i){
      const double x=sign*i*w.res;
      const bool gap=i>11 && i<(mode==4?21:17);
      for(int side:{-1,1}){
        const float y=side*.4f;
        if(!(mode==1 && gap && side==sign)) w.terrain[w.cell({x,y})].blocked=1;
        if(gap && (side==sign || mode==2)) continue;
        w.volume.planes.push_back({{float(x),y,.13f},{0,1,0},1});
      }
      if(mode==3 && gap) w.terrain[w.cell({x,0.})].blocked=1;
    }
    w.measurePassages();
    for(int sign:{-1,1}) EXPECT_NEAR(w.gates[0].extent(sign),mode==0?1.35:.55,1e-5)<<mode;
  }
}
TEST(Passage, SparseJambPriorNeedsTwoConsistentInnerReturns){
  auto w=hall(true);
  auto& g=w.gates.front();
  g.width=.70;
  for(float y:{-.408f,-.427f,-.452f,.413f,.413f,.413f,.476f,.491f,.495f})
    w.volume.planes.push_back({{0,y,.145f},{0,1,0},1});
  w.measurePassages();
  EXPECT_NEAR(g.face_spacing,.821,1e-5);
  EXPECT_TRUE(g.sparse_span);
  g.face_spacing=0;
  w.volume.planes.front().p[1]=-.366f;
  w.measurePassages();
  EXPECT_EQ(g.face_spacing,0.);
  w.volume.planes.erase(w.volume.planes.begin());
  w.measurePassages();
  EXPECT_EQ(g.face_spacing,0.);
}

TEST(Passage, KeepFoldedUntilPastTheFarRailInBothDirections){
  auto w=hall(true);
  auto& gate=w.gates.front();
  gate.minus_wall=1.48;
  gate.plus_wall=.86;
  gate.face_spacing=.8;
  for(double x=-1.49;x<.87;x+=.02){
    for(double y:{-.4,.4}) w.terrain[w.cell({x,y})].blocked=1;
  }
  w.distances();
  PlannerConfig cfg;
  cfg.sweep=true;
  Planner plan(w,cfg);
  ASSERT_EQ(plan.links().size(),2u);
  for(const auto& edge:plan.links()){
    Navigator control(w,cfg);
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true; g.joints.roll=kPi/2;
    const double sign=edge.dir().x();
    const auto heading=sign>0?0.:kPi;
    double t=10.;
    auto tick=[&](const V2& xy){
      auto m=stationary(xy,heading);
      m.t=t+=.02;
      Cloud points;
      for(float x=-1.46;x<.85;x+=.04)
        for(double y:{-.4,.4}) for(float z:{.08,.15,.20})
          points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
      scene.observe(points,m);
      return control.update(m,scene,g,t);
    };
    ASSERT_TRUE(control.accept({edge.exit+.5*edge.dir(),0.},t));
    bool down=false;
    for(int k=0;k<25;++k){
      auto c=tick(edge.entry);
      if(c.request_up && !*c.request_up) down=true;
      if(down) EXPECT_TRUE(c.world.isZero());
      else EXPECT_LT(c.world.norm(),1e-6);
    }
    ASSERT_TRUE(down)<<sign<<" "<<name(control.phase())<<" "<<control.detail()
                     <<" sides="<<scene.opening(0).sides;
    g.ack_t=t;g.ack_up=g.want_upright=false;g.joints.roll=0.;
    for(int k=0;k<12;++k) tick(edge.entry);
    ASSERT_EQ(control.phase(),Phase::cross);
    EXPECT_FALSE(control.advance({edge.entry,0.},t));
    ASSERT_EQ(control.phase(),Phase::cross);
    for(double s=-gate.extent(-sign)-.30;s<gate.extent(sign)+.30;s+=.025){
      auto c=tick(s*edge.dir());
      EXPECT_EQ(control.phase(),Phase::cross);
      EXPECT_FALSE(control.wantSweep());
      EXPECT_FALSE(c.request_up.has_value());
      EXPECT_NEAR(c.yaw_rate,0.,1e-6);
    }
    bool up=false;
    for(int k=0;k<14;++k){
      auto c=tick(edge.exit);
      if(c.request_up && *c.request_up) up=true;
      EXPECT_FALSE(control.wantSweep());
    }
    EXPECT_TRUE(up);
    EXPECT_EQ(control.phase(),Phase::raise);
  }
}

// Synthetic distant wall returns for the visibility tests. An empty
// packet is a missing observation and cannot stand in for a clear view.
Cloud clearHorizon(const Motion& m){
  Cloud returns;
  for(int i=0;i<360;++i){
    const double a=i*kPi/180.;
    const V3 v=m.sensor.q.conjugate()*V3(9.*std::cos(a),9.*std::sin(a),0.);
    if(v.z()>-.11*v.norm()) returns.push_back(v.cast<float>());
  }
  return returns;
}

TEST(Grade, TurnAtARisingEdgeRequiresAStalledOpenApproach){
  for(double rise:{.38,0.,-.38}){
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const double y=w.center(i).y();
      if(y<.30 || y>1.1) continue;
      w.terrain[i].z=rise*(y-.30);
      w.terrain[i].slope=std::abs(rise);
    }
    Navigator control(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(control.accept({{0.,.68},.60},t));
    auto step=[&](double y,double yaw,double speed=0.){
      auto m=stationary({0.,y},yaw);
      m.velocity.y()=speed;
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      return control.update(m,scene,g,t);
    };
    for(int i=0;i<12;++i){
      step(0.,.60);
      EXPECT_NE(control.detail(),"GRADE_TURN");
    }
    for(int i=0;i<14;++i){
      const auto cmd=step(0.,.60);
      if(rise>0. && i>=10){
        EXPECT_EQ(control.detail(),"GRADE_TURN");
        EXPECT_TRUE(cmd.world.isZero());
        EXPECT_LT(cmd.yaw_rate,-2.);
      } else if(rise<=0.) { EXPECT_NE(control.detail(),"GRADE_TURN"); }
    }
    if(rise<=0.) continue;
    const auto restart=step(0.,.12);
    EXPECT_EQ(control.detail(),"GRADE_TURN");
    EXPECT_GT(restart.world.y(),0.);
    EXPECT_LE(restart.world.norm(),.89);
    const auto uphill=step(.26,.12,.41);
    EXPECT_NE(control.detail(),"GRADE_TURN");
    EXPECT_GT(uphill.yaw_rate,0.);
  }
}

World diagonalGap(double half=.37){
  auto w=hall();
  for(int i=0;i<int(w.terrain.size());++i){
    const V2 p=w.center(i);
    const double s=(p.x()+p.y())/std::sqrt(2.);
    const double l=(p.x()-p.y())/std::sqrt(2.);
    if(std::abs(s)<.13 && std::abs(l)>half) w.terrain[i].blocked=1.;
  }
  w.distances();
  return w;
}
TEST(Planner, FixedYawRecessUsesTwoCertifiedTranslationsAroundACorner){
  auto w=hall();
  w.terrain[w.cell({0.,0.})].blocked=1;
  w.distances();
  Planner planner(w,{});
  const V2 start(-.37,.075),goal(.075,.37);
  for(double angle:{.03,kPi/2-.03}){
    ASSERT_TRUE(planner.poseClear(start,angle));
    ASSERT_TRUE(planner.poseClear(goal,angle));
    EXPECT_FALSE(planner.fixedHeading(start,goal,angle));
    const auto bend=planner.bayStep(start,goal,angle);
    ASSERT_TRUE(bend);
    EXPECT_TRUE(planner.fixedHeading(start,*bend,angle));
    EXPECT_TRUE(planner.fixedHeading(*bend,goal,angle));
    for(double dx:{-.012,.012}) for(double dy:{-.012,.012}){
      const V2 offset=*bend+V2(dx,dy);
      EXPECT_TRUE(planner.fixedHeading(start,offset,angle));
      EXPECT_TRUE(planner.fixedHeading(offset,goal,angle));
    }
    EXPECT_TRUE(planner.bayStep(goal,start,angle));
    EXPECT_EQ(planner.bayStep(*bend,goal,angle),goal);
    const auto pivot=planner.cornerPivot(start,goal,angle,kPi-angle);
    ASSERT_TRUE(pivot);
    EXPECT_TRUE(planner.tightPivot(*pivot));
    EXPECT_TRUE(planner.bayStep(start,*pivot,angle));
    EXPECT_TRUE(planner.bayStep(*pivot,goal,kPi-angle));
  }
  EXPECT_FALSE(planner.cornerPivot(start,goal,NAN,0.));
  EXPECT_FALSE(planner.cornerPivot(start,goal,0.,kPi/4));
  EXPECT_FALSE(planner.cornerPivot(start,{1.,1.},0.,0.));
  EXPECT_FALSE(planner.bayStep(start,goal,kPi/4));
  EXPECT_FALSE(planner.bayStep(start,goal,NAN));
  EXPECT_FALSE(planner.bayStep(start,{.024,.0},0.));
  EXPECT_FALSE(planner.bayStep(start,{1.,1.},0.));
  EXPECT_FALSE(planner.bayLanding(start));
}
TEST(Planner, ALongerDockingChordNeedsAContinuousRouteToTheGrade){
  auto w=hall();
  const V2 a(-.41,.0),b(.50,.02);
  EXPECT_FALSE(Planner(w,{}).bayStep(a,b,.38));
  w.terrain[w.cell(a)].slope=.16;
  Planner planner(w,{});
  EXPECT_EQ(planner.bayStep(a,b,.38),b);
  EXPECT_EQ(planner.bayStep(b,a,.38),a);
  EXPECT_FALSE(planner.bayStep(a,{.78,.0},.38));
  w.terrain[w.cell({0.,0.})].blocked=1;
  w.distances();
  EXPECT_FALSE(Planner(w,{}).bayStep(a,b,.38));
}

TEST(Planner, WheelContactsAreSweptAtTheParkedHeading){
  const V2 flat=V2::Zero(),step(.36,.02);
  for(double angle:{0.,.31,kPi/4,-1.1}){
    const Eigen::Rotation2Dd rot(angle);
    EXPECT_FALSE(wheelContact(flat,.05,flat,angle));
    for(double x:{-.218,.218}) for(double y:{-.218,.218}){
      const V2 c=rot*V2(x,y);
      EXPECT_TRUE(wheelContact(c,.05,flat,angle));
      EXPECT_TRUE(wheelContact(c+.045*c.normalized(),.002,flat,angle));
      EXPECT_FALSE(wheelContact(c+.052*c.normalized(),.002,flat,angle));
      EXPECT_FALSE(wheelContact(c+.026*normal(c.normalized()),.002,flat,angle));
      EXPECT_TRUE(wheelContact(c+.5*step,.01,step,angle));
      EXPECT_TRUE(wheelContact(c-.5*step,.01,-step,angle));
    }
  }
  EXPECT_FALSE(wheelContact({0.,.265},.05,flat,0.));
  EXPECT_TRUE(wheelContact({0.,.265},.05,flat,kPi/4));
}

TEST(Planner, AngledGapRequiresAnUprightLevelSweptHullAndTwoPivots){
  auto w=diagonalGap();
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  const auto edge=planner.links()[0];
  EXPECT_TRUE(edge.upright());
  EXPECT_GE(edge.margin,.030);
  EXPECT_TRUE(planner.spinClear(edge.entry));
  EXPECT_TRUE(planner.spinClear(edge.exit));
  EXPECT_FALSE(planner.dockClear(edge.entry,edge.exit,edge.heading()));
  EXPECT_LT((edge.entry-planner.links()[1].exit).norm(),1e-6);
  EXPECT_LT((edge.exit-planner.links()[1].entry).norm(),1e-6);
  for(double sign:{-1.,1.}){
    auto a=planner.plan(sign*V2(-1.,-1.),sign*V2(1.,1.),{},1.);
    ASSERT_TRUE(a.valid());
    ASSERT_TRUE(a.crossing);
    EXPECT_TRUE(a.crossing->upright());
    EXPECT_GT(a.crossing->dir().dot(sign*V2(1.,1.).normalized()),.9999);
    EXPECT_LT((Eigen::Rotation2Dd(a.crossing->heading())*V2::UnitY()-
              a.crossing->dir()).norm(),1.e-6);
  }
  for(int mode=0;mode<5;++mode){
    auto bad=diagonalGap(mode==0?.34:.37);
    if(mode==1) bad.terrain[bad.cell({0.,0.})].headroom=.26;
    if(mode==2) bad.terrain[bad.cell({0.,0.})].z=.16;
    if(mode==3) bad.terrain[bad.cell({0.,0.})].slope=.21;
    if(mode==4) bad.gates.push_back({V2::Zero(),V2::UnitX(),.42,.58,0.,.24});
    Planner rejected(bad,{});
    EXPECT_TRUE(rejected.links().empty())<<mode;
    EXPECT_FALSE(rejected.plan({-1.,-1.},{1.,1.},{},1.).valid())<<mode;
  }
}
TEST(Planner, OrientedSeamUsesItsOwnLandingInBothDirections){
  auto w=diagonalGap();
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  for(const auto& link:planner.links()){
    const V2 seam=.11*link.entry.cwiseSign();
    const double yaw=link.heading();
    EXPECT_FALSE(planner.standable(seam));
    EXPECT_FALSE(planner.spinClear(seam));
    ASSERT_TRUE(planner.dockingPose(seam,yaw));
    EXPECT_FALSE(planner.dockingPose(seam,yaw+kPi/4));
    ASSERT_TRUE(planner.needsDock(seam,yaw));
    EXPECT_TRUE(planner.dockClear(link.entry,seam,yaw));
    EXPECT_TRUE(planner.dockClear(seam,link.entry,yaw));
    EXPECT_FALSE(planner.dockingPose(.5*(link.entry+link.exit),yaw));
    EXPECT_FALSE(planner.dockClear(seam,link.exit,yaw));
    const auto arriving=planner.plan(link.exit,seam,{},1.,-1,yaw,yaw);
    ASSERT_TRUE(arriving.valid());
    ASSERT_TRUE(arriving.crossing);
    EXPECT_EQ(arriving.approach,link.entry);
    const auto leaving=planner.plan(seam,link.exit,{},2.,-1,yaw,yaw);
    ASSERT_TRUE(leaving.valid());
    ASSERT_TRUE(leaving.crossing);
    EXPECT_EQ(leaving.departure,link.entry);
    auto blocked=planner.plan(seam,link.exit,{{1,6,seam,V2::Zero(),.25,3.,1.}},3.,-1,yaw,yaw);
    EXPECT_FALSE(blocked.valid());
    EXPECT_FALSE(planner.dockClear(seam,link.entry,yaw));
    planner.plan(link.entry,link.exit,{},4.);
  }
}

World steppedSeam(){
  auto w=hall();
  for(int i=0;i<int(w.terrain.size());++i){
    const int x=i%w.w-w.w/2,y=i/w.w-w.h/2;
    // Two stepped corners with a small grade beside the upper wall.
    if((y<=-1 && x<=std::min(-5,-12-y-(y==-1))) ||
       (y>=7 && x>=(y>=10?2:3))) w.terrain[i].blocked=1;
    if(x==3 && y==6) w.terrain[i].slope=.19;
  }
  w.distances();
  return w;
}

TEST(Planner, ObliqueStopChecksTyreSupportAcrossTheSeamInBothDirections){
  auto w=steppedSeam();
  Planner planner(w,{});
  const V2 requested(-.02489,-.02065);
  const double yaw=2.056214;
  ASSERT_TRUE(planner.poseClear(requested,yaw));
  EXPECT_FALSE(planner.dockPivot(requested,yaw));
  const auto stop=planner.terminal(requested,yaw);
  ASSERT_TRUE(stop);
  EXPECT_GT((*stop-requested).norm(),0.);
  EXPECT_LE((*stop-requested).norm(),.02390001);
  EXPECT_TRUE(planner.dockingPose(*stop,yaw));
  const auto pivot=planner.dockPivot(*stop,yaw);
  ASSERT_TRUE(pivot);
  EXPECT_TRUE(planner.dockClear(*pivot,*stop,yaw));
  EXPECT_TRUE(planner.dockClear(*stop,*pivot,yaw));
  const V2 axis=(*stop-*pivot).normalized();
  const V2 displaced=*pivot+.11*axis-.012*normal(axis);
  const auto guide=planner.dockGuide(*pivot,displaced,*stop,yaw,yaw);
  ASSERT_TRUE(guide);
  EXPECT_NEAR((*guide-*pivot).dot(normal(axis)),0.,1e-8);
  EXPECT_LT((*guide-displaced).norm(),.08);
  EXPECT_TRUE(planner.dockClear(displaced,*guide,yaw));
  EXPECT_TRUE(planner.dockClear(*guide,*stop,yaw));
  EXPECT_FALSE(planner.dockGuide(*pivot,displaced,*stop,yaw,yaw+kPi/4));
  EXPECT_TRUE(planner.plan(*pivot,*stop,{},1.,-1,yaw,yaw).valid());
  EXPECT_TRUE(planner.plan(*stop,*pivot,{},2.,-1,yaw,yaw).valid());
  auto blocked=planner.plan(*pivot,*stop,{{1,6,*stop,V2::Zero(),.25,3.,1.}},3.,-1,yaw,yaw);
  EXPECT_FALSE(blocked.valid());
  EXPECT_FALSE(planner.dockGuide(*pivot,displaced,*stop,yaw,yaw));
}

TEST(Planner, DepartTheMeasuredPoseByMovingThePivotOnTheSameLanding){
  auto w=steppedSeam();
  Planner planner(w,{});
  const V2 start(-.017,-.039);
  const double yaw=2.0557;
  ASSERT_TRUE(planner.dockingPose(start,yaw));
  ASSERT_TRUE(planner.needsDock(start,yaw));
  const auto landing=std::find_if(planner.links().begin(),planner.links().end(),
      [&](const auto& link){return link.upright() && link.entry.x()>0.;});
  ASSERT_NE(landing,planner.links().end());
  const auto point=landing->entry;
  ASSERT_FALSE(planner.dockClear(start,point,yaw));
  const auto path=planner.plan(start,point,{},1.,-1,yaw,yaw);
  ASSERT_TRUE(path.valid());
  ASSERT_TRUE(path.departure);
  const V2 pivot=*path.departure;
  EXPECT_GT((point-pivot).norm(),.020);
  EXPECT_LT((point-pivot).norm(),.10);
  EXPECT_TRUE(planner.tightPivot(pivot));
  EXPECT_TRUE(planner.fixedHeading(pivot,point,yaw));
  EXPECT_TRUE(planner.fixedHeading(point,pivot,yaw));
  for(double dx:{-.012,.012}) for(double dy:{-.012,.012}){
    const V2 q=pivot+V2(dx,dy);
    EXPECT_TRUE(planner.dockClear(start,q,yaw));
    EXPECT_TRUE(planner.dockClear(q,start,yaw));
  }
  EXPECT_FALSE(planner.plan(start,point,{{1,6,pivot,V2::Zero(),.25,2.,1.}},
                            2.,-1,yaw,yaw).valid());
}

TEST(Planner, CancellationCannotReleaseAnUprightGapMidway){
  auto w=diagonalGap();
  Planner planner(w,{});
  ASSERT_FALSE(planner.links().empty());
  const auto edge=planner.links()[0];
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(nav.accept({edge.exit,edge.heading()},t));
  auto step=[&](V2 p,double yaw,bool rays=true){
    auto m=stationary(p,yaw);
    m.t=t+=.02;
    scene.observe(rays?clearHorizon(m):Cloud{},m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<15;++k) EXPECT_FALSE(step(edge.entry,edge.heading(),false).request_up);
  EXPECT_EQ(nav.phase(),Phase::orient);
  for(int k=0;k<12;++k) EXPECT_FALSE(step(edge.entry,edge.heading()).request_up);
  ASSERT_EQ(nav.phase(),Phase::narrow);
  const V2 middle=.5*(edge.entry+edge.exit);
  auto translate=step(middle,edge.heading());
  EXPECT_GT(translate.world.dot(edge.dir()),0.);
  EXPECT_FALSE(translate.request_up);
  for(int k=0;k<20;++k) step(middle,edge.heading(),false);
  EXPECT_TRUE(step(middle,edge.heading(),false).world.isZero());
  EXPECT_EQ(nav.interlock(),"VIEW");
  EXPECT_TRUE(step(middle,edge.heading()+.30).world.isZero());
  EXPECT_EQ(nav.interlock(),"ENVELOPE");
  nav.cancel();
  EXPECT_TRUE(nav.committed());
  EXPECT_FALSE(nav.busy());
  EXPECT_TRUE(step(middle,edge.heading()).world.isZero());
  ASSERT_TRUE(nav.accept({edge.entry,0.},t));
  EXPECT_GT(step(middle,edge.heading()).world.dot(edge.dir()),0.);
  for(int k=0;k<8 && nav.committed();++k) step(edge.exit,edge.heading());
  EXPECT_FALSE(nav.committed());
}

TEST(Spin, ArrivalUsesAngularMomentumWhenBothDirectionsAreFree){
  EXPECT_LT(ArrivalTurn::rate(2.85,-2.1,2.),-3.);
  EXPECT_GT(ArrivalTurn::rate(-2.85,2.1,-2.),3.);
  EXPECT_GT(ArrivalTurn::rate(2.85,0.,2.),3.);
  EXPECT_LT(ArrivalTurn::rate(.10,2.8,0.),0.);
  EXPECT_EQ(ArrivalTurn::rate(.015,0.,.12),.12);
  EXPECT_TRUE(ArrivalTurn::coastsToRest(.022,.18));
  EXPECT_FALSE(ArrivalTurn::coastsToRest(-.022,.18));
  for(double a=-3.14;a<=3.14;a+=.26) for(double w=-4.;w<=4.;w+=.5){
    double error=a,rate=w;
    for(int i=0;i<110;++i){
      const double hold=std::clamp(9.*error-.78*rate,-2.6,2.6);
      const double command=ArrivalTurn::rate(error,rate,hold);
      EXPECT_LE(std::abs(command),4.2);
      const double change=std::clamp(7.5*(command-rate),-15.,15.)*.02;
      error=wrap(error-.02*(rate+.5*change));
      rate+=change;
    }
    EXPECT_NEAR(error,0.,.006);
    EXPECT_NEAR(rate,0.,.025);
  }
}

TEST(Spin, MissingLowRaysCannotAuthoriseDeparture){
  auto w=hall();
  Perception scene(w);
  auto m=stationary({0.,0.},-kPi/2);
  auto exposed=clearHorizon(m);
  auto clipped=exposed;
  std::erase_if(clipped,[&](const auto& v){
    const V3 d=m.sensor.q*v.template cast<double>();
    return d.x()>.92*d.norm();
  });
  for(double a=-.3;a<=.3;a+=.002){
    // Plenty of high wall points in the missing sector.
    const V3 p=m.sensor.q.conjugate()*V3(9.,a*9.,3.);
    clipped.push_back(p.cast<float>());
  }
  m.t=1.;scene.observe({},m);
  EXPECT_GT(scene.blindTime(V2::UnitX(),m.t),.45);
  m.t=1.2;scene.observe(clipped,m);
  EXPECT_GT(scene.blindTime(V2::UnitX(),m.t),.45);
  EXPECT_GT(scene.departureAge(V2::UnitX(),m.t),.45);
  m.t=1.3;scene.observe(exposed,m);
  EXPECT_LT(scene.departureAge(V2::UnitX(),m.t),.01);
  m.t=1.8;scene.observe(clipped,m);
  EXPECT_GT(scene.departureAge(V2::UnitX(),m.t),.45);
}

TEST(ContinuousCircuit, SwitchesInDriveAndStillChecksSensors){
  auto w=hall();
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  ASSERT_TRUE(nav.accept({{1.6,0.},0.},1.));
  EXPECT_FALSE(nav.advance({{3.,0.},0.},1.));
  auto m=stationary({0.,0.},-kPi/2);
  m.t=1.02;
  scene.observe(clearHorizon(m),m);
  ASSERT_GT(nav.update(m,scene,g,m.t).world.x(),0.);
  EXPECT_FALSE(nav.advance({{9.,0.},0.},1.03));
  ASSERT_TRUE(nav.advance({{3.,0.},0.},1.03));
  m.t=1.04;
  EXPECT_GT(nav.update(m,scene,g,m.t).world.x(),0.);
  EXPECT_GT(nav.remaining(),2.6);
  EXPECT_TRUE(nav.update(m,scene,g,1.5).world.isZero());
}

TEST(Spin, AForwardGlimpseCannotAuthorizeDeparturePastUnseenSideTraffic){
  auto w=hall();
  Navigator control(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  ASSERT_TRUE(control.accept({{2.,0.},0.},2.));
  auto m=stationary({0.,0.},-.12);
  m.t=2.;
  scene.observe(clearHorizon(m),m);
  EXPECT_LT(scene.blindTime(V2::UnitX(),2.12),.15);
  EXPECT_GT(scene.departureAge(V2::UnitX(),2.12),.45);
  auto c=control.update(m,scene,g,2.12);
  EXPECT_EQ(control.detail(),"WAIT_VIEW");
  EXPECT_TRUE(c.world.isZero());
  EXPECT_LT(c.yaw_rate,-1.);
  m=stationary({0.,0.},-kPi/2);
  m.t=2.75;
  scene.observe(clearHorizon(m),m);
  c=control.update(m,scene,g,2.87);
  EXPECT_LT(scene.departureAge(V2::UnitX(),2.87),.15);
  ASSERT_TRUE(control.viewAge().has_value());
  EXPECT_NEAR(*control.viewAge(),.12,1e-6);
  EXPECT_GT(c.world.x(),0.);
  EXPECT_LT(c.yaw_rate,-1.);
}

TEST(Spin, SelectsBearingFromActualSensorWithoutReversingMovingChassis){
  auto w=hall();
  for(double rate:{0.,-1.8}){
    Navigator control(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=kPi/2;
    ASSERT_TRUE(control.accept({{2.,0.},0.},2.));
    auto m=stationary({0.,0.},-.12,kPi);
    m.t=2.;m.omega.z()=rate;
    scene.observe(clearHorizon(m),m);
    auto c=control.update(m,scene,g,2.12);
    EXPECT_EQ(control.detail(),"WAIT_VIEW");
    EXPECT_TRUE(c.world.isZero());
    if(rate<0.) EXPECT_LT(c.yaw_rate,-1.);
    else EXPECT_GT(c.yaw_rate,1.);
  }
}

TEST(Spin, KeepAnObservedLateralApproachInViewBetweenPassages){
  auto w=hall(true);
  const auto link=Planner(w,{}).links().front();
  ASSERT_GT(link.dir().x(),0.);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  for(bool fresh:{true,false}){
    Navigator nav(w,{});
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{1.8,0.},0.},1.));
    auto m=stationary(link.entry+V2(0.,-1.72),0.);
    m.t=1.01;
    scene.observe(fresh?clearHorizon(m):Cloud{},m);
    const auto cmd=nav.update(m,scene,g,1.05);
    ASSERT_EQ(nav.phase(),Phase::drive);
    ASSERT_EQ(nav.gate(),0);
    if(fresh){
      EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
      EXPECT_GT(cmd.world.y(),0.);
    } else {
      EXPECT_EQ(nav.detail(),"WAIT_VIEW");
      EXPECT_TRUE(cmd.world.isZero());
      EXPECT_GT(std::abs(cmd.yaw_rate),.65);
    }
  }
}

TEST(Spin, RearFacingStopKeepsTheBendInViewThenTurnsOnTheOpenBrakingRun){
  for(int k=0;k<6;++k){
    SCOPED_TRACE(k);
    auto w=hall();
    if(k==5) w.terrain[w.cell({1.1,0.})].slope=.17;
    Navigator nav(w,{});
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=kPi/2;
    g.spinning=k==4;
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{2.,0.},kPi/2},2.));
    auto m=stationary({k==1?.1:-2.,0.},-kPi/2);
    m.velocity.x()=2.38;
    if(k==3){
      m.base.q*=expQ(V3(.09,0.,0.));
      m.sensor=m.base*mount(0.);
    }
    m.t=g.joints.t=2.01;
    scene.observe(k==2?Cloud{}:clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,2.06);
    ASSERT_EQ(nav.phase(),Phase::drive);
    if(k==0) EXPECT_NEAR(cmd.yaw_rate,0.,.04);
    else if(k==1) EXPECT_GE(std::abs(cmd.yaw_rate),3.8);
    else EXPECT_GE(std::abs(cmd.yaw_rate),2.39);
    if(k==2) {EXPECT_LE(cmd.world.norm(),1.65);}
  }
}
TEST(Spin, FastRearArrivalReservesEnoughTravelForTheTurn){
  auto w=hall();
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  for(double sign:{-1.,1.}){
    for(double speed:{1.65,2.0,2.90}){
      Navigator nav(w,{});
      Perception scene(w);
      ASSERT_TRUE(nav.accept({{2.,0.},kPi/2-sign*.25},2.));
      auto m=stationary({-.49,0.},-kPi/2);
      m.velocity.x()=speed;
      m.t=g.joints.t=2.01;
      scene.observe(clearHorizon(m),m);
      const auto cmd=nav.update(m,scene,g,2.06);
      ASSERT_EQ(nav.phase(),Phase::drive);
      EXPECT_GT(cmd.world.x(),0.);
      if(speed>2.8) EXPECT_GT(sign*cmd.yaw_rate,3.8);
      else EXPECT_NEAR(cmd.yaw_rate,0.,.04);
    }
  }
}

TEST(Spin, StationaryReversalStillNeedsBothExposuresAndRoomToAccelerate){
  for(int k=0;k<6;++k){
    auto w=hall();
    Navigator nav(w,{});
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=kPi/2;
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{k==2?1.:2.,0.},0.},2.));
    SCOPED_TRACE(k);
    const double sign=k==1?-1.:1.;
    auto m=stationary({-2.,0.},kPi/2+sign*.14);
    m.t=g.joints.t=2.01;
    scene.observe({},m);
    const auto start=nav.update(m,scene,g,2.06);
    EXPECT_EQ(nav.detail(),"WAIT_VIEW");
    EXPECT_TRUE(start.world.isZero());
    EXPECT_LE(std::abs(start.yaw_rate),4.20);
    m=stationary({-2.,0.},kPi/2+sign*(k==3?kPi-.72:.32));
    m.omega.z()=sign*(k==4?.7:2.2);
    g.joints.yaw=k==5?.075:0.;
    m.t=g.joints.t=2.17;
    scene.observe({},m);
    const auto turn=nav.update(m,scene,g,2.21);
    EXPECT_EQ(nav.detail(),"WAIT_VIEW");
    EXPECT_TRUE(turn.world.isZero());
    if(k<=1) EXPECT_GT(sign*turn.yaw_rate,4.25);
    else EXPECT_LE(std::abs(turn.yaw_rate),4.2);
    EXPECT_LE(std::abs(turn.yaw_rate),5.55);
  }
}
TEST(Spin, ReturnsTheLowSectorWithoutReleasingBlindStarts){
  auto w=hall();
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  for(int k=0;k<3;++k){
    Navigator nav(w,{});
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
    const bool backward=k!=0;
    const bool waiting=k==2;
    auto m=stationary({-2.,0.},backward?kPi/2:-kPi/2);
    if(!waiting) m.velocity.x()=.85;
    m.t=2.01;
    scene.observe(clearHorizon(m),m);
    auto command=nav.update(m,scene,g,2.06);
    if(!backward){
      EXPECT_NEAR(command.yaw_rate,PlannerConfig{}.spin_rate,.001);
    } else {
      EXPECT_GT(std::abs(command.yaw_rate),3.2);
      EXPECT_LE(std::abs(command.yaw_rate),4.25);
    }
    if(waiting){
      EXPECT_EQ(nav.detail(),"WAIT_VIEW");
      EXPECT_TRUE(command.world.isZero());
    } else {
      EXPECT_GT(command.world.x(),0.);
    }
  }
}

TEST(Spin, FasterRearSweepNeedsAFlatClearRunAndCannotLiftTheBlindSpeedCap){
  auto w=hall();
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  for(int k=0;k<4;++k){
    Navigator nav(w,{});
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{k==3?0.:2.,0.},0.},2.));
    auto m=stationary({-2.,0.},k==1?-kPi/2:kPi/2);
    m.velocity.x()=2.;
    m.omega.z()=2.5;
    if(k==2){
      m.base.q*=expQ(V3(.085,0.,0.));
      m.sensor=m.base*mount(0.);
    }
    m.t=2.01;
    scene.observe(clearHorizon(m),m);
    auto command=nav.update(m,scene,g,2.06);
    if(k==0){
      EXPECT_GT(std::abs(command.yaw_rate),4.25);
      EXPECT_LE(std::abs(command.yaw_rate),5.55);
      EXPECT_LE(command.world.norm(),1.65);
    } else EXPECT_LE(std::abs(command.yaw_rate),4.25);
  }
}

TEST(Spin, OpenRunRecoversTheSectorAtItsShoulderAndDwellsOverTheCentre){
  auto w=hall();
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  for(double sign:{-1.,1.}){
    for(double bearing:{-1.22,-.44,.44,1.22}){
      SCOPED_TRACE(sign);
      SCOPED_TRACE(bearing);
      PlannerConfig cfg;
      cfg.spin_rate*=sign;
      Navigator nav(w,cfg);
      Perception scene(w);
      ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
      auto m=stationary({-2.,0.},bearing-.11*sign*2.6-kPi/2);
      m.velocity.x()=2.2;
      m.omega.z()=sign*2.6;
      m.t=g.joints.t=2.01;
      scene.observe(clearHorizon(m),m);
      const auto cmd=nav.update(m,scene,g,2.06);
      if(std::abs(bearing)>1.0) EXPECT_GT(sign*cmd.yaw_rate,4.35);
      else EXPECT_NEAR(cmd.yaw_rate,cfg.spin_rate,.001);
      EXPECT_LE(std::abs(cmd.yaw_rate),5.55);
    }
  }
}

TEST(Spin, EarlyTurnIntoAnAisleRequiresExposureAndAnEstablishedSweep){
  auto w=axialAisle();
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  const auto target=planner.links()[0].entry;
  const V2 start(3.44,-.44);
  const auto path=planner.plan(start,target,{},1.);
  ASSERT_TRUE(path.lane);
  ASSERT_TRUE(path.lane->incoming);
  ASSERT_GT(path.points.back().s,path.lane->length+1.4);
  for(int k=0;k<8;++k){
    SCOPED_TRACE(k);
    Navigator nav(w,{});
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    Perception scene(w);
    ASSERT_TRUE(nav.accept({target,kPi},2.));
    // Follow the actual approach. The lane is committed when the
    // route starts in open space, well before the turn becomes due.
    auto end=std::lower_bound(path.points.begin(),path.points.end(),
                              path.points.back().s-path.lane->length-1.73,
                              [](const Waypoint& x,double s){return x.s<s;});
    ASSERT_LT(end,path.points.end()-1);
    ASSERT_GT(end,path.points.begin());
    Command cmd;
    for(auto it=path.points.begin();it<=end;++it){
      // Repeat the interlocks with an established sweep in the other
      // direction. A late, fast reversal would overshoot the rear arc.
      const double omega=k==2?-.8:k==7?-5.2:k>=4?-2.4:2.35;
      auto m=stationary(it->p,kPi-(k>=4?1.64:2.05)-.02*omega*(end-it));
      m.velocity.head<2>()=(it[1].p-it->p)/.02;
      m.omega.z()=omega;
      if(k==3 || k==6) g.joints.yaw=.067;
      m.t=g.joints.t=2.01+.02*(it-path.points.begin());
      scene.observe(k==1 || k==5?Cloud{}:clearHorizon(m),m);
      cmd=nav.update(m,scene,g,m.t+.05);
    }
    ASSERT_EQ(nav.phase(),Phase::drive);
    ASSERT_EQ(nav.gate(),0);
    if(k==0 || k==4) EXPECT_GT(cmd.yaw_rate,4.05);
    else EXPECT_LT(cmd.yaw_rate,3.8);
    if(k==1 || k==5) {EXPECT_LE(cmd.world.norm(),1.65);}
  }
}

TEST(Spin, OpeningSweepRequiresRecentCoverageAndAStableLift){
  auto w=hall();
  for(int k=0;k<7;++k){
    Navigator nav(w,{});
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=k==2?1.30:1.46;
    if(k==3) g.joints.droll=-.19;
    if(k==4) g.joints.yaw=.066;
    if(k==5) g.spinning=true;
    if(k==6) g.want_upright=false;
    Perception scene(w);
    ASSERT_TRUE(nav.accept({{3.,0.},0.},2.));
    auto view=stationary({-3.,0.},-kPi/2);
    view.t=k==1?1.20:1.82;
    scene.observe(clearHorizon(view),view);
    auto m=stationary({-3.,0.},kPi/2);
    m.t=g.joints.t=2.01;
    m.velocity.x()=2.;
    m.omega.z()=2.5;
    scene.observe(clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,2.02);
    if(k==0) EXPECT_GT(std::abs(cmd.yaw_rate),4.25);
    else EXPECT_LE(std::abs(cmd.yaw_rate),4.25);
    EXPECT_LE(std::abs(cmd.yaw_rate),5.55);
    if(k==1) {EXPECT_LE(cmd.world.norm(),1.65);}
  }
}

TEST(Spin, DwellOnAVisibleConflictWithoutStoppingTheChassisSweep){
  auto w=hall();
  for(int k=0;k<6;++k){
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=k==1;
    ASSERT_TRUE(nav.accept({{2.2,0.},0.},2.));
    auto m=stationary({-2.,0.},k==2?kPi/2:-kPi/2);
    m.velocity.x()=1.45;
    for(int i=0;i<5;++i){
      Cloud cloud=clearHorizon(m);
      if(k!=3 || i==4){
        const double centre=k==4?1.64:.76;
        for(double y=centre-.21;y<centre+.21;y+=.024)
          for(double z=.08;z<.22;z+=.03)
            cloud.push_back((m.sensor.inverse()*V3(-.30,y,z)).cast<float>());
      }
      m.t=1.62+.1*i;
      scene.observe(cloud,m);
    }
    ASSERT_EQ(scene.active(m.t).size(),1u);
    const auto cmd=nav.update(m,scene,g,k==5?2.32:m.t);
    ASSERT_EQ(nav.phase(),Phase::drive);
    EXPECT_GE(std::abs(cmd.yaw_rate),.90);
    if(k==0) EXPECT_LE(std::abs(cmd.yaw_rate),1.25);
    else EXPECT_GE(std::abs(cmd.yaw_rate),2.40)<<k;
  }
}

TEST(Spin, FasterLaunchRequiresFreshSideViewsAndOpenLevelBrakingRoom){
  for(int k=0;k<7;++k){
    auto w=hall();
    if(k==1) for(int i=0;i<w.w*w.h;++i)
      if(w.center(i).x()>-.84) w.terrain[i].slope=.065;
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=k==2;
    ASSERT_TRUE(nav.accept({{k==3?-.2:2.,0.},0.},2.));
    auto m=stationary({-2.,0.},-kPi/2);
    m.t=2.02;
    m.velocity={.32,k==4?.24:0.,0.};
    if(k==5){
      m.base.q*=expQ({0.,.06,0.});m.sensor=m.base*mount(0.);
    }
    scene.observe(clearHorizon(m),m);
    // A 350 ms scan is still usable, but too old for a rapid launch.
    if(k==6) m.t+=.35;
    auto cmd=nav.update(m,scene,g,m.t);
    EXPECT_EQ(nav.phase(),Phase::drive)<<k;
    if(k==0) EXPECT_GT(cmd.world.x(),.64);
    else EXPECT_LE(cmd.world.norm(),8.*.055+1.e-8)<<k;
  }
}

TEST(Spin, OpeningLaunchChecksBothTheTangentAndTheNextBrakingZone){
  for(int k=0;k<8;++k){
    auto w=hall();
    if(k==1) w.terrain[w.cell({-.90,0.})].slope=.16;
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=k==2?1.01:1.25;
    if(k==3) g.joints.droll=-.10;
    if(k==4) g.joints.yaw=.09;
    if(k==5) g.spinning=true;
    if(k==6) g.want_upright=false;
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
    auto m=stationary({-2.,0.},-kPi/2);
    m.t=2.02;
    m.velocity={.32,0.,0.};
    scene.observe(clearHorizon(m),m);
    if(k==7) m.t+=.27;
    const auto cmd=nav.update(m,scene,g,m.t);
    if(k==0) EXPECT_GT(cmd.world.x(),.72);
    else EXPECT_LE(cmd.world.norm(),8.*.055+1.e-8)<<k;
  }
}

TEST(Settle, AReleasedBrakeIsNotAnActionFailureReason){
  auto w=hall();
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  const V2 target(.10,0.);
  ASSERT_TRUE(nav.accept({target,0.},2.));
  auto m=stationary(V2::Zero());
  m.t=2.02;
  scene.observe(clearHorizon(m),m);
  nav.update(m,scene,g,m.t);
  ASSERT_EQ(nav.phase(),Phase::settle);
  auto cloud=clearHorizon(m);
  for(double y=-.22;y<.22;y+=.02)
    for(double z=.08;z<.22;z+=.03)
      cloud.push_back((m.sensor.inverse()*V3(.52,y,z)).cast<float>());
  m.t=2.12;
  scene.observe(cloud,m);
  ASSERT_TRUE(nav.update(m,scene,g,m.t).world.isZero());
  ASSERT_EQ(nav.detail(),"PREDICTED_COLLISION");
  ASSERT_EQ(nav.brakes,1);
  scene.clear();
  m.t=2.22;
  scene.observe(clearHorizon(m),m);
  EXPECT_GT(nav.update(m,scene,g,m.t).world.x(),0.);
  EXPECT_TRUE(nav.detail().empty());
  nav.update(m,scene,g,2.64);
  ASSERT_EQ(nav.detail(),"STALE_INPUT");
  Command cmd;
  m=stationary(target);
  for(int k=0;k<35 && !cmd.success;++k){
    m.t=2.66+k*.02;
    scene.observe(clearHorizon(m),m);
    cmd=nav.update(m,scene,g,m.t);
  }
  EXPECT_TRUE(cmd.success);
  EXPECT_TRUE(nav.detail().empty());
  EXPECT_EQ(nav.brakes,1);
}

TEST(Settle, ContinuousBrakingNeedsLevelGroundAndStraightMeasuredMotion){
  auto command=[](double lean,double side,bool spinning,bool grade,double distance){
    auto w=hall();
    if(grade) for(int i=0;i<w.w*w.h;++i)
      if(w.center(i).x()>.92) w.terrain[i].slope=.052;
    PlannerConfig cfg;cfg.sweep=false;
    Navigator nav(w,cfg);
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=spinning;
    EXPECT_TRUE(nav.accept({{distance,0.},0.},1.));
    Command cmd;
    // Feed the same approach repeatedly to separate the profile from
    // the independent slew limit on the first few output commands.
    for(int i=0;i<24;++i){
      auto m=stationary(V2::Zero());
      m.base.q*=expQ({lean,0.,0.});m.sensor=m.base*mount(0.);
      m.velocity={2.84,side,0.};
      m.t=g.joints.t=1.02+.02*i;
      scene.observe(clearHorizon(m),m);
      cmd=nav.update(m,scene,g,m.t);
    }
    EXPECT_EQ(nav.phase(),Phase::drive);
    EXPECT_LE(cmd.world.norm(),cfg.speed+1.e-8);
    return cmd.world.x();
  };
  const double flat=command(0.,0.,false,false,1.10);
  EXPECT_GT(flat,2.86);
  for(double limited:{command(.07,0.,false,false,1.10),command(0.,.28,false,false,1.10),
                      command(0.,0.,true,false,1.10),command(0.,0.,false,true,1.10)})
    EXPECT_LT(limited,flat-.18);
  EXPECT_LT(command(0.,0.,false,false,.31),.75);
}

TEST(Spin, ObliqueGateApproachCanCaptureASurveyedBearingBeforeBraking){
  auto w=hall(true);
  Planner planner(w,{});
  const auto entry=planner.links().front().entry;
  for(int k=0;k<5;++k){
    Navigator nav(w,{});
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=k==1;
    V2 dir(.73,k==2?-.68:.68);
    auto m=stationary(entry-3.*dir,.32);
    m.velocity.head<2>()=2.*dir;m.omega.z()=2.4;
    if(k==3){
      m.base.q*=expQ(V3(.085,0.,0.));
      m.sensor=m.base*mount(0.);
    }
    m.t=g.joints.t=2.02;
    scene.observe(clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,k==4?2.34:m.t);
    ASSERT_EQ(nav.phase(),Phase::drive);
    EXPECT_FALSE(cmd.request_up.has_value());
    if(k==0) EXPECT_LT(cmd.yaw_rate,-2.9);
    else EXPECT_GT(cmd.yaw_rate,0.)<<k;
  }
}

TEST(Spin, BrakeTheFinalSweepBeforeAProtectedStopOnlyOnAnOpenLevelApproach){
  auto w=hall(true);
  Planner planner(w,{});
  const auto entry=planner.links().front().entry;
  for(int sign:{-1,1}) for(bool tilted:{false,true}) for(bool braking:{false,true}){
    Navigator nav(w,{});
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    auto m=stationary(entry-V2(.81,0.),-sign*(braking?.09:.91));
    m.velocity.x()=1.6;m.omega.z()=sign*1.95;
    if(tilted){
      m.base.q*=expQ(V3(.085,0.,0.));
      m.sensor=m.base*mount(0.);
    }
    m.t=g.joints.t=2.01;
    scene.observe(clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,2.06);
    ASSERT_EQ(nav.phase(),Phase::drive);
    EXPECT_FALSE(cmd.request_up.has_value());
    EXPECT_LE(std::abs(cmd.yaw_rate),3.1);
    if(braking){
      if(tilted) EXPECT_GT(sign*cmd.yaw_rate,-.5);
      else EXPECT_LT(sign*cmd.yaw_rate,-1.5);
    } else if(tilted) EXPECT_LE(std::abs(cmd.yaw_rate),2.6);
    else EXPECT_GT(sign*cmd.yaw_rate,2.6);
  }
}

TEST(Spin, InitialLiftCanTurnOnAnOpenPadButCannotAuthorizeTranslation){
  auto w=hall();
  for(int mode=0;mode<4;++mode){
    Navigator nav(w,{});
    ASSERT_TRUE(nav.accept({{2.5,0.},0.},2.));
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=mode==1?.5:1.15;
    g.joints.droll=mode==2?-.8:.8;
    g.joints.yaw=mode==3?.20:0.;
    auto m=stationary({-2.,0.});
    m.t=g.joints.t=2.01;
    scene.observe({},m);
    const auto cmd=nav.update(m,scene,g,2.06);
    EXPECT_EQ(nav.detail(),"WAIT_VIEW");
    EXPECT_FALSE(nav.viewAge().has_value());
    EXPECT_TRUE(cmd.world.isZero());
    EXPECT_LE(std::abs(cmd.yaw_rate),4.2);
    if(mode==0) EXPECT_LT(cmd.yaw_rate,-4.);
    else EXPECT_LE(std::abs(cmd.yaw_rate),3.65);
  }
}

TEST(Spin, SettleOnTheMeasuredUphillBearingOnlyOnAVisibleClimb){
  for(int mode=0;mode<7;++mode){
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      const double x=p.x()+.75+(mode==1?.35*p.y():0.);
      w.terrain[i].z=(mode==2?-1.:mode==3?0.:1.)*std::clamp(.40*x,0.,.20);
      if(x>0. && x<.50) w.terrain[i].slope=.40;
    }
    Navigator nav(w,{});
    ASSERT_TRUE(nav.accept({{2.5,0.},0.},2.));
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=mode==4;
    auto m=stationary({-2.,0.},mode==5?kPi/2:-kPi/2);
    m.velocity.x()=1.65;
    m.t=g.joints.t=2.01;
    scene.observe(mode==6?Cloud{}:clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,2.06);
    ASSERT_EQ(nav.phase(),Phase::drive);
    if(mode==0) EXPECT_NEAR(cmd.yaw_rate,0.,.04);
    else if(mode==1) EXPECT_GT(cmd.yaw_rate,2.6);
    else EXPECT_GE(std::abs(cmd.yaw_rate),2.39);
  }
}

TEST(Spin, LookThroughTheLastBendForAnUphillStopWithAnOpenApproach){
  for(int scenario=0;scenario<6;++scenario){
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      const double grade=p.x()-.80;
      w.terrain[i].z=(scenario==1?-1.:scenario==2?0.:1.)*std::clamp(.40*grade,0.,.20);
      if(grade>0. && grade<.50) w.terrain[i].slope=.40;
    }
    Navigator nav(w,{});
    const double yaw=scenario==4?0.:-kPi/2+.30;
    ASSERT_TRUE(nav.accept({{1.9,0.},yaw},2.));
    Perception scene(w);
    Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;g.spinning=scenario==5;
    auto m=stationary({-2.20,0.},-kPi/2);
    m.velocity.x()=2.3;
    m.t=g.joints.t=2.01;
    scene.observe(scenario==3?Cloud{}:clearHorizon(m),m);
    const auto cmd=nav.update(m,scene,g,2.06);
    ASSERT_EQ(nav.phase(),Phase::drive);
    if(scenario==0) EXPECT_NEAR(cmd.yaw_rate,0.,.04);
    else EXPECT_GE(std::abs(cmd.yaw_rate),2.39);
  }
}

TEST(Spin, DecideThePostClimbSweepBeforeEitherWheelHitsTheSlope){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const V2 p=w.center(i);
    const double x=p.x()+1.70-.40*p.y();
    w.terrain[i].z=std::clamp(.40*x,0.,.20);
    if(x>0. && x<.5) w.terrain[i].slope=.43;
  }
  for(double goal_yaw:{.20,-2.95}){
    PlannerConfig cfg;cfg.spin_rate=-2.4;
    Navigator nav(w,cfg);
    ASSERT_TRUE(nav.accept({{3.25,0.},goal_yaw},2.));
    Perception scene(w);
    Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    auto drive=[&](double x,double t){
      auto m=stationary({x,0.},-1.95);
      m.velocity.x()=2.4;
      m.t=g.joints.t=t;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,t+.05).yaw_rate;
    };
    EXPECT_LT(std::abs(drive(-3.10,2.01)),1.0);
    // The low sector is still to the right of travel. Reverse only
    // when turning through the path also shortens the final turn.
    const double rate=drive(-.72,3.01);
    EXPECT_EQ(nav.phase(),Phase::drive);
    if(goal_yaw>0.) EXPECT_GT(rate,1.);
    else EXPECT_LT(rate,-1.);
  }
}

TEST(Spin, ReverseTheFinalSweepEarlyOnlyOnASurveyedOpenStraight){
  auto w=hall();
  for(bool view:{true,false}) for(bool tilted:{true,false}) for(double speed:{1.,2.9}){
    Navigator nav(w,{});
    ASSERT_TRUE(nav.accept({{1.7,0.},.28},2.));
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    auto m=stationary({-1.8,0.},-1.70);
    m.velocity.x()=speed;m.omega.z()=-2.4;
    if(tilted){
      m.base.q*=expQ(V3(.09,0.,0.));
      m.sensor=m.base*mount(0.);
    }
    m.t=g.joints.t=2.01;
    scene.observe(view?clearHorizon(m):Cloud{},m);
    const auto cmd=nav.update(m,scene,g,2.06);
    ASSERT_EQ(nav.phase(),Phase::drive);
    EXPECT_FALSE(cmd.request_up.has_value());
    if(view && !tilted && speed>2.) EXPECT_GT(cmd.yaw_rate,4.);
    else EXPECT_LT(cmd.yaw_rate,3.);
  }
}

TEST(Spin, ShortExitCanRequestAnIndependentLookAfterPreviousCruise){
  auto w=hall();
  w.terrain[w.cell({-.4,0.})].blocked=1;
  w.distances();
  Navigator control(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(control.accept({{2.,1.},0.},t));
  for(int i=0;i<36;++i){
    auto m=stationary({0.,1.},.048*i);
    m.omega.z()=2.4;
    m.t=t+=.02;
    m.velocity.x()=.35;
    scene.observe(clearHorizon(m),m);
    control.update(m,scene,g,t);
  }
  ASSERT_EQ(control.spin().state(),SpinMonitor::State::rotating);
  control.cancel();
  scene.clear();
  ASSERT_TRUE(control.accept({{.60,0.},0.},t));
  auto m=stationary({0.,0.},kPi/2);
  m.t=t+=.02;
  scene.observe(clearHorizon(m),m);
  auto command=control.update(m,scene,g,t);
  EXPECT_EQ(control.detail(),"WAIT_VIEW")<<name(control.phase())<<" left="<<control.remaining()
    <<" blind="<<scene.blindTime(V2::UnitX(),t)<<" cmd="<<command.world.transpose();
  EXPECT_EQ(command.yaw_rate,0.);
  EXPECT_TRUE(command.world.isZero());
  EXPECT_FALSE(control.wantSweep());
  for(int k=0;k<11;++k){
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    command=control.update(m,scene,g,t);
    EXPECT_TRUE(command.world.isZero());
  }
  EXPECT_TRUE(control.wantSweep());
  // Small map corrections move the estimated chassis into a spin-clear
  // cell while the independent sweep is still looking at the blind side.
  ASSERT_TRUE(Planner(w,{}).spinClear({.04,0.}));
  g.spinning=true;
  for(int i=0;i<14;++i){
    m=stationary({.04,0.},kPi/2,.02*i);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    command=control.update(m,scene,g,t);
    EXPECT_EQ(command.yaw_rate,0.);
    EXPECT_TRUE(control.wantSweep());
  }
  m=stationary({0.,0.},kPi/2,-kPi);
  m.t=t+=.02;
  scene.observe(clearHorizon(m),m);
  command=control.update(m,scene,g,t);
  EXPECT_FALSE(control.wantSweep());
  // The previous hold correction may require another tick at the
  // acceleration limit before forward velocity becomes positive.
  m.t=t+=.02;
  scene.observe(clearHorizon(m),m);
  command=control.update(m,scene,g,t);
  EXPECT_GT(command.world.x(),0.);
  EXPECT_FALSE(control.wantSweep());
}

TEST(Planner, AnObservationShiftCanOnlySeparateFromAnExistingFace){
  auto w=hall();
  w.terrain[w.cell({0.,-.35})].blocked=1;
  w.distances();
  Planner planner(w,{});
  const V2 from{0.,-.015},to{0.,.12};
  ASSERT_TRUE(planner.standable(from));
  ASSERT_FALSE(planner.poseClear(from,0.));
  ASSERT_TRUE(planner.spinClear(to));
  EXPECT_FALSE(planner.segment(from,to));
  EXPECT_TRUE(planner.viewShift(from,to,0.));
  EXPECT_FALSE(planner.viewShift(from,{.42,-.015},0.));
  EXPECT_FALSE(planner.viewShift(from,{0.,.04},0.));
  EXPECT_FALSE(planner.viewShift(from,{0.,.68},0.));
  EXPECT_FALSE(planner.viewShift(from,to,.4));
  EXPECT_FALSE(planner.viewShift({0.,-.024},to,0.));
  // A clear start cannot use that exception to thread past another
  // obstacle or to enter a protected passage.
  EXPECT_FALSE(planner.viewShift({-.34,-.015},{.1,-.015},0.));
  auto tunnel=hall(true);
  Planner guarded(tunnel,{});
  EXPECT_FALSE(guarded.viewShift({-.49,0.},{-.86,0.},0.));
}

TEST(Spin, UseAVisibleLandingBeforeSweepingTheScannerAtANarrowExit){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()<-.36) w.terrain[i].blocked=1;
  w.distances();
  PlannerConfig cfg;
  cfg.shortest=true;
  Navigator control(w,cfg);
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  // Request a straight route next to the rail. A time-weighted plan
  // may already head toward the visible side to get away from the wall.
  ASSERT_TRUE(control.accept({{.64,0.},0.},1.));
  auto m=stationary({0.,0.});
  double t=1.;
  for(int i=0;i<3;++i){
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    const auto cmd=control.update(m,scene,g,t);
    EXPECT_EQ(control.phase(),Phase::look)<<control.detail()<<" left="<<control.remaining()
      <<" cmd="<<cmd.world.transpose()<<" blind="<<scene.departureAge(V2::UnitX(),t);
    EXPECT_FALSE(control.wantSweep());
    EXPECT_EQ(cmd.yaw_rate,0.);
    if(i>0){
      EXPECT_GT(cmd.world.y(),.15);
      EXPECT_LE(scene.departureAge(cmd.world,t),.36);
    }
  }
  control.hold();
  EXPECT_EQ(control.phase(),Phase::plan);
}

TEST(Spin, AVisibleWideLandingAccountsForCoastAndScanJitter){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()<-.36) w.terrain[i].blocked=1;
  w.distances();
  PlannerConfig cfg;cfg.shortest=true;
  Planner planner(w,cfg);
  ASSERT_TRUE(planner.pivotClear({0.,.019}));
  EXPECT_FALSE(planner.tightPivot({0.,.019},.015));
  EXPECT_TRUE(planner.tightPivot({0.,.080},.032));
  Navigator control(w,cfg);
  Perception scene(w);
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  ASSERT_TRUE(control.accept({{.64,0.},0.},1.));
  auto update=[&](V2 p,double t){
    auto m=stationary(p);m.t=t;
    scene.observe(clearHorizon(m),m);
    return control.update(m,scene,g,t);
  };
  update({0.,0.},1.02);
  ASSERT_EQ(control.phase(),Phase::look);
  const auto shift=update({.019,.019},1.10);
  EXPECT_EQ(control.phase(),Phase::look);
  EXPECT_GT(shift.world.y(),.1);
  EXPECT_EQ(shift.yaw_rate,0.);
  EXPECT_FALSE(control.wantSweep());
  // Drift away from the viewed ray. The landing itself still admits
  // rotation, but the remaining translation now leaves the visible fan.
  const auto lost=update({0.,.019},1.20);
  EXPECT_EQ(control.phase(),Phase::plan);
  EXPECT_TRUE(lost.world.isZero());
  EXPECT_EQ(lost.yaw_rate,0.);
}

TEST(Spin, AViewedSubcellShiftMustSettleBeforeTurningOnANarrowStrip){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const double y=w.center(i).y();
    if(y<-.39 || y>.44) w.terrain[i].blocked=1.;
  }
  w.distances();
  PlannerConfig cfg;cfg.shortest=true;
  Navigator control(w,cfg);
  Perception scene(w);
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  ASSERT_TRUE(control.accept({{.64,0.},0.},1.));
  double t=1.;
  auto step=[&](double y){
    auto m=stationary({0.,y});
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return control.update(m,scene,g,t);
  };
  EXPECT_TRUE(step(0.).world.isZero());
  ASSERT_EQ(control.phase(),Phase::look);
  const auto move=step(0.);
  EXPECT_GT(move.world.y(),.10);
  EXPECT_LT(scene.departureAge(move.world,t),.36);
  EXPECT_DOUBLE_EQ(move.yaw_rate,0.);
  EXPECT_FALSE(control.wantSweep());
  EXPECT_DOUBLE_EQ(step(.01).yaw_rate,0.);
  EXPECT_EQ(control.phase(),Phase::look);
  EXPECT_TRUE(step(.024).world.isZero());
  EXPECT_EQ(control.phase(),Phase::plan);
  // The restriction remains latched briefly while the brake settles.
  double rate=0.;
  for(int i=0;i<10;++i){
    const auto cmd=step(.025);
    EXPECT_LT(cmd.world.norm(),.01);
    rate=std::max(rate,std::abs(cmd.yaw_rate));
  }
  EXPECT_GT(rate,.5);
  EXPECT_FALSE(control.wantSweep());
}

TEST(Spin, RecheckTheMeasuredFootprintAfterCoastingAlongTheShoulder){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i){
    const double y=w.center(i).y();
    if(y<-.39 || y>.44) w.terrain[i].blocked=1.;
  }
  w.distances();
  PlannerConfig cfg;cfg.shortest=true;
  Planner planner(w,cfg);
  ASSERT_TRUE(planner.tightPivot({.021,.025}));
  ASSERT_FALSE(planner.spinClear({.021,.004}));
  for(const double y:{.025,.004}){
    Navigator nav(w,cfg);
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(nav.accept({{.64,0.},0.},t));
    auto step=[&](V2 p){
      auto m=stationary(p);
      m.t=g.joints.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,t);
    };
    step({0.,0.});
    ASSERT_EQ(nav.phase(),Phase::look);
    step({0.,.024});
    ASSERT_EQ(nav.phase(),Phase::plan);
    // Two centimetres of glide along the aisle are safe at its centre.
    // The same displacement towards a wall can lose the turning disk.
    double peak=0.;
    for(int k=0;k<12;++k){
      const auto cmd=step({.021,y});
      peak=std::max(peak,std::abs(cmd.yaw_rate));
    }
    if(y>.020){
      EXPECT_GT(peak,.5);
      EXPECT_FALSE(nav.wantSweep());
    } else EXPECT_DOUBLE_EQ(peak,0.);
  }
}

TEST(Spin, APartialSweepCanRevealASafeSideStepBeforeHoming){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()<-.36) w.terrain[i].blocked=1;
  w.distances();
  PlannerConfig cfg;
  cfg.shortest=true;
  Navigator control(w,cfg);
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  ASSERT_TRUE(control.accept({{-.84,0.},0.},1.));
  double t=1.;
  auto step=[&](double joint){
    g.joints.yaw=joint;
    auto m=stationary(V2::Zero(),kPi,joint);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return control.update(m,scene,g,t);
  };
  for(int i=0;i<15;++i) EXPECT_TRUE(step(0.).world.isZero());
  ASSERT_TRUE(control.wantSweep());
  g.spinning=true;
  g.joints.dyaw=1.5;
  for(int i=1;i<=100 && control.phase()!=Phase::look;++i) step(.03*i);
  ASSERT_EQ(control.phase(),Phase::look);
  EXPECT_FALSE(control.wantSweep());
  EXPECT_LT(g.joints.yaw,3.);
  const auto shift=step(g.joints.yaw+.03);
  EXPECT_EQ(shift.yaw_rate,0.);
  EXPECT_GT(shift.world.y(),.15);
  EXPECT_LT(scene.departureAge(shift.world,t),.36);
  g.joints.droll=.20;
  EXPECT_TRUE(step(g.joints.yaw+.03).world.isZero());
  EXPECT_EQ(control.phase(),Phase::plan);
}

TEST(Stopping, StraightCaptureKeepsTheSideCorrectionAndReleasesAtWalkingSpeed){
  for(double heading:{0.,-kPi/2,.428,kPi}){
    const V2 u(std::cos(heading),std::sin(heading)),n=normal(u);
    const V2 prior=.26*u-.12*n;
    auto update=[&](double distance,double v,double side,double drift){
      return StopLoad::capture(prior,distance*u+side*n,v*u+drift*n,u,.45);
    };
    for(double speed:{.01,.085,1.66,-.36})
      EXPECT_TRUE(update(.10,speed,0.,0.).isApprox(prior));
    for(double offset:{-.019,.019})
      EXPECT_TRUE(update(.10,1.,offset,0.).isApprox(prior));
    EXPECT_TRUE(update(.07,1.,0.,.09).isApprox(prior));
    EXPECT_TRUE(update(-.01,1.,0.,0.).isApprox(prior));
    EXPECT_TRUE(update(.216,1.,0.,0.).isApprox(prior));
    const V2 early=update(.16,1.23,.006,.04),late=update(.043,.68,.006,.04);
    EXPECT_GT(early.dot(u),prior.dot(u));
    EXPECT_LT(late.dot(u),prior.dot(u));
    for(auto cmd:{early,late}){
      EXPECT_LE(cmd.norm(),.45000001);
      EXPECT_NEAR(cmd.dot(n),prior.dot(n),1.e-10);
      EXPECT_LE((cmd-prior).norm(),.30000001);
    }
  }
}

TEST(Passage, ResidualBrakeLoadPrecedesTheWallCrossingAndIsBounded){
  for(double sign:{-1.,1.}){
    // Moving towards the centre with the rail still on the approach
    // side. A load opposing motion can pull the chassis back after rest.
    const auto delta=[&](double load){
      return sign*StopLoad::lateralStep(-.04*sign,-.008*sign,.13*sign,sign*load);
    };
    EXPECT_EQ(delta(.010),0.);
    EXPECT_EQ(delta(-.010),0.);
    EXPECT_GT(delta(-.045),.08);
    EXPECT_LT(delta(.045),-.08);
    EXPECT_DOUBLE_EQ(delta(.15),-.14);
    EXPECT_DOUBLE_EQ(delta(-.15),.14);
  }
}

TEST(Settle, BrakeBesideParkedCarRequiresAFreshMotionlessTrackAndTheWholeChord){
  Track car{1,16,V2::Zero(),V2::Zero(),.46,2.,.4};
  car.quiet=6;
  car.box={{-.30,-.25},{.30,.25},5};
  const V2 p(.14,.95),goal(.22,.78);
  const auto clear=[&]{return StopLoad::beside(car,p,goal,2.35);};
  EXPECT_TRUE(clear());
  EXPECT_FALSE(StopLoad::beside(car,p,goal,3.7));
  EXPECT_FALSE(StopLoad::beside(car,p,goal,1.98));
  EXPECT_FALSE(StopLoad::beside(car,{-1.4,.35},{1.4,.35},2.35));
  EXPECT_FALSE(StopLoad::beside(car,p,{.22,.75},2.35));
  car.departing=1;EXPECT_FALSE(clear());
  car.departing=0;car.unseen=true;EXPECT_FALSE(clear());
  car.unseen=false;car.v.y()=.08;EXPECT_FALSE(clear());
  car.v.setZero();car.box.observations=4;EXPECT_FALSE(clear());
  EXPECT_TRUE(StopLoad::beside(car,{1.6,.35},{1.5,.30},2.4));
  car.quiet=0;EXPECT_FALSE(StopLoad::beside(car,{1.6,.35},{1.5,.30},2.4));
}

TEST(Settle, WatchParkedNeighbourDuringApproachThenMakeTheFinalTurn){
  Track car{1,16,V2::Zero(),V2::Zero(),.46,2.,.4};
  car.quiet=6;
  car.box={{-.30,-.25},{.30,.25},5};
  Goal goal{{.22,.78},0.};
  Motion m=stationary({.22,3.3},1.55);
  m.velocity.y()=-1.5;
  const auto view=[&]{return ParkingView::rate(m,goal,{car},2.35,(m.base.xy()-goal.p).norm());};
  ASSERT_TRUE(view());EXPECT_GT(*view(),0.);
  m.base.p.y()=2.4;
  ASSERT_TRUE(view());EXPECT_LT(*view(),-2.);
  goal.yaw=kPi;
  EXPECT_FALSE(view());
  goal.yaw=0.;
  car.unseen=true;EXPECT_FALSE(view());
  car.unseen=false;car.departing=1;EXPECT_FALSE(view());
  car.departing=0;car.box.observations=2;EXPECT_FALSE(view());
  car.box.observations=5;car.stamp=.2;EXPECT_FALSE(view());
  car.stamp=2.;
  auto crossing=car;crossing.id=2;crossing.v.x()=.91;crossing.p={-1.9,1.9};
  EXPECT_FALSE(ParkingView::rate(m,goal,{car,crossing},2.35,1.62));
  m.velocity.y()=1.5;EXPECT_FALSE(view());
}

TEST(Settle, KeepASightedParkedEdgeDuringTheBrakingArc){
  for(double sign:{-1.,1.}){
    Track car{1,18,V2::Zero(),V2::Zero(),.46,2.,.3};
    car.quiet=5;
    car.box={{-.30,-.25},{.30,.25},10};
    Goal goal{{0.,.80},0.};
    auto m=stationary({0.,4.02},sign*(kPi-1.80));
    m.velocity.y()=-1.1;
    m.omega.z()=-sign*3.5;
    auto early=ParkingView::rate(m,goal,{car},2.22,3.30);
    ASSERT_TRUE(early);
    EXPECT_GT(*early*sign,0.);
    EXPECT_FALSE(ParkingView::rate(m,goal,{car},2.50,3.30));
    EXPECT_FALSE(ParkingView::rate(m,goal,{car},2.22,3.80));
    car.v={.11,0.};
    EXPECT_FALSE(ParkingView::rate(m,goal,{car},2.22,3.30));
  }
}

TEST(Settle, LoadIdentificationNeedsOneContinuousMovingApproach){
  for(double side:{-1.,1.}){
    StopLoad model;
    const V2 v(-.50,0.),load(.04,side*.07);
    const V2 u=v-load;
    EXPECT_TRUE(model.update(.02,v,V2::Zero(),true).isZero());
    EXPECT_LT(model.age,0.);
    for(int i=0;i<5;++i) EXPECT_TRUE(model.update(.02,v,u,true).isZero());
    V2 estimate=V2::Zero();
    for(int i=0;i<13;++i) estimate=model.update(.02,v,u,true);
    EXPECT_LT((estimate-load).norm(),.003);
    // Crossing zero as the chassis brakes must not discard its history.
    model.update(.02,v,V2::Zero(),true);
    EXPECT_GT(model.age,.25);
    EXPECT_TRUE(model.update(.06,v,u,true).isZero());
    EXPECT_LT(model.age,0.);
    EXPECT_TRUE(model.update(.02,v,u,true).isZero());
    EXPECT_TRUE(model.update(.02,v,u,false).isZero());
    EXPECT_LT(model.age,0.);
    EXPECT_TRUE(model.load.isZero());
    EXPECT_TRUE(model.update(.02,V2::Zero(),u,true).isZero());
    EXPECT_LT(model.age,0.);
  }
}

TEST(Settle, BesideStopRejectsAnImpactAndBoundsSustainedEffort){
  for(double sign:{-1.,1.}){
    StopLoad model;
    V2 v(.47*sign,0.);
    model.update(.02,v,v,true,true);
    for(int k=0;k<16;++k){
      const V2 next(std::max(.13,.47-.025*(k+1))*sign,0.);
      const V2 last=.5*(next+v)+(10.2/80.)*(next-v)/.02+V2(.197*sign,0.);
      model.update(.02,next,last,true,true);
      v=next;
    }
    V2 u=v+V2(.197*sign,0.);
    EXPECT_TRUE(model.update(.02,v,u,true).isZero());
    const V2 effort=model.update(.02,v,u,true,true);
    EXPECT_NEAR(effort.x(),-.164*sign,1.e-6);
    EXPECT_TRUE(model.update(.02,v,u+V2(0.,.25),true,true).isZero());
    EXPECT_TRUE(model.update(.02,v,u,false,true).isZero());
    EXPECT_LT(model.age,0.);
  }
}

TEST(Settle, LevelStopHoldsThroughSuccessAndCancelsWithoutSensing){
  auto w=hall();
  for(double side:{-1.,1.}){
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    const V2 target(0.,side*1.95);
    V2 p=target+V2(.115,side*.031),v(-.88,-side*.37),bias(-.037,side*.065);
    double t=1.,done=-1.;
    ASSERT_TRUE(nav.accept({target,0.},t));
    for(int k=0;k<110;++k){
      auto m=stationary(p);
      m.t=t+=.02;
      m.velocity.head<2>()=v;
      scene.stamp=t;
      const auto c=nav.update(m,scene,g,t);
      ASSERT_FALSE(c.abort || c.rest);
      if(c.success){
        ASSERT_LT(done,0.);
        ASSERT_TRUE(nav.parking());
        EXPECT_LT((p-target).norm(),.024);
        done=t;
      }
      if(done>=0.){
        EXPECT_TRUE(nav.parking());
        EXPECT_LT(c.world.norm(),.080);
        EXPECT_LT(v.norm(),.03);
      }
      // Synthetic flat, free rolling chassis. No simulator feedback.
      for(int j=0;j<20;++j){
        const V2 error=c.world-v;
        bias+=.001*(45./80.)*error;
        v+=.001*(80./10.2)*(bias+error);
        p+=.001*v;
      }
    }
    ASSERT_GT(done,1.);
    EXPECT_GT(t-done,.8);
    EXPECT_LT((p-target).norm(),.025);
    auto m=stationary(p);
    m.t=t+=.42;
    EXPECT_TRUE(nav.update(m,scene,g,t).world.isZero());
    EXPECT_FALSE(nav.parking() || nav.busy());
  }
}

TEST(Settle, LevelBrakeResistsAReboundAndRestartsTheStopTimer){
  auto w=hall();
  for(double sign:{-1.,1.}){
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    V2 p(.115,0.),v(-.88,0.),bias(.020,0.);
    double t=1.,capture=-1.,kick=-1.,done=-1.;
    ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
    for(int k=0;k<90;++k){
      auto m=stationary(p);
      m.t=t+=.02;
      const bool rebound=capture>0. && kick<0. && t-capture>.17;
      if(rebound){v.y()=sign*.029;kick=t;}
      m.velocity.head<2>()=v;
      scene.stamp=t;
      const auto c=nav.update(m,scene,g,t);
      ASSERT_FALSE(c.abort);
      if(capture<0. && nav.detail()=="LEVEL_BRAKE") capture=t;
      if(rebound){
        EXPECT_LT(sign*c.world.y(),-.032);
        EXPECT_FALSE(c.success);
      }
      if(kick>0.) {EXPECT_LE(c.world.norm(),.079001);}
      if(c.success){done=t;break;}
      for(int j=0;j<20;++j){
        const V2 error=c.world-v;
        bias+=.001*(45./80.)*error;
        v+=.001*(80./10.2)*(bias+error);
        p+=.001*v;
      }
    }
    ASSERT_GT(kick,1.);
    EXPECT_GE(done-kick,.26);
    EXPECT_LT(p.norm(),.022);
    EXPECT_LT(v.norm(),.022);
  }
}

TEST(Settle, YawAtTheReleaseThresholdCannotPulseTheDrive){
  auto w=hall();
  Navigator control(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(control.accept({{.01,.01},2.6},t));
  auto tick=[&](double error){
    auto m=stationary({.01,.01},2.6-error);
    m.base.q*=expQ(V3(.035,0.,0.));
    m.sensor=m.base*mount(0.);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return control.update(m,scene,g,t);
  };
  for(int i=0;i<25;++i){
    const auto cmd=tick(i%2?.069:.062);
    EXPECT_GT(cmd.yaw_rate,.30);
    EXPECT_FALSE(cmd.rest || cmd.success);
  }
  EXPECT_TRUE(tick(.024).rest);
  for(int i=0;i<29;++i){
    const auto cmd=tick(i%2?.049:.022);
    EXPECT_TRUE(cmd.rest);
    EXPECT_FALSE(cmd.success);
    EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
  }
  bool stopped=false;
  for(int i=0;i<8 && !stopped;++i) stopped=tick(.025).success;
  EXPECT_TRUE(stopped);
}

TEST(Settle, RockingAcrossLevelGroundDoesNotEngageTheLedgeController){
  auto w=hall();
  const V2 target(0.,0.);
  for(bool level:{true,false}){
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(nav.accept({target,0.},t));
    for(int k=0;k<61;++k){
      auto m=stationary({.035,0.});
      m.t=t+=.02;
      m.base.q=expQ(V3(0.,(level && (k/6)%2)?-.016:.016,0.));
      m.sensor=m.base*mount(0.);
      scene.observe(clearHorizon(m),m);
      const auto cmd=nav.update(m,scene,g,t);
      EXPECT_FALSE(cmd.success || cmd.abort);
      if(level) { EXPECT_NE(nav.detail(),"SLOPE_HOLD"); }
    }
    if(!level) { EXPECT_EQ(nav.detail(),"SLOPE_HOLD"); }
  }
}

TEST(Settle, BrakeOnAGradeBesideAWallWithoutAFreeTurn){
  auto w=hall();
  const V2 target(0.,-2.12);
  for(auto& c:w.terrain) c.slope=.18;
  Planner planner(w,{});
  ASSERT_FALSE(planner.spinClear(target));
  ASSERT_TRUE(planner.brakeClear(target,V2(.001,0.),0.,.01,.02));
  EXPECT_FALSE(planner.brakeClear(target,V2::Zero(),0.,.1,0.));
  EXPECT_FALSE(planner.brakeClear(target,V2::Zero(),kPi/4,0.,0.));
  EXPECT_FALSE(planner.brakeClear(target,V2::Zero(),0.,0.,.08));
  EXPECT_FALSE(planner.brakeClear(target,V2(.01,0.),0.,0.,0.));
  EXPECT_FALSE(planner.brakeClear(target,V2::Zero(),0.,0.,0.,V2(.08,0.)));
  ASSERT_TRUE(planner.brakeClear({0.,-2.152},V2::Zero(),0.,0.,0.));
  EXPECT_FALSE(planner.brakeClear({0.,-2.152},V2::Zero(),0.,0.,0.,V2(0.,-.07)));
  EXPECT_FALSE(planner.spinSegment({0.,-1.80},target));
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(nav.accept({target,0.},t));
  auto tick=[&](double x,double error){
    auto m=stationary(target+V2(x,0.),-error);
    m.base.q=expQ(V3(0.,.18,0.))*m.base.q;
    m.sensor=m.base*mount(0.);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<50;++k) ASSERT_FALSE(tick(.044,.004).success);
  int successes=0;
  for(int k=0;k<55;++k){
    const auto cmd=tick(.008,.004);
    EXPECT_LE(cmd.world.x(),0.);
    EXPECT_LT(cmd.world.norm(),.08);
    EXPECT_LE(std::abs(cmd.yaw_rate),.14);
    EXPECT_FALSE(cmd.rest || cmd.abort);
    if(cmd.success) ++successes;
  }
  EXPECT_EQ(successes,1);
  ASSERT_TRUE(nav.parking());
  EXPECT_TRUE(tick(.008,.095).world.isZero());
  EXPECT_FALSE(nav.parking());
}

TEST(Settle, SingleStepAssistRequiresMeasuredResistanceOnAMappedLip){
  enum Case {edge, smooth, moving, descending, unlocked, lost, no_space, coasting, following, turning, projected};
  for(double sign:{1.,-1.}) for(Case test:{edge,smooth,moving,descending,unlocked,lost,no_space,coasting,following,turning,projected}){
    SCOPED_TRACE(test);
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const double x=sign*w.center(i).x();
      auto& cell=w.terrain[i];
      cell.z=test==smooth?.15*x:(x>-.08?.050:0.);
      cell.slope=.15;
      if(test==no_space && x>.47) cell.blocked=1;
    }
    w.distances();
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
    int assist=0;
    for(int k=0;k<84;++k){
      auto m=stationary({-sign*.072,0.});
      m.base.q=expQ(V3(0.,sign*(test==descending?.15:-.15),0.));
      m.sensor=m.base*mount(0.);
      if(test==moving || (test==coasting && assist>0)) m.velocity.x()=sign*.46;
      if(test==unlocked) g.spinning=true;
      if(test==lost && assist==1) g.connected=false;
      if(test==following && assist>=1) g.joints.dyaw=.090;
      if(test==turning) g.joints.dyaw=.090;
      if(test==projected && assist>=1){g.joints.yaw=.020;g.joints.dyaw=.25;}
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      const auto cmd=nav.update(m,scene,g,t);
      EXPECT_FALSE(cmd.success);
      if(!g.connected) {EXPECT_TRUE(cmd.world.isZero());}
      if(nav.detail()=="STEP_ASSIST"){
        EXPECT_GT(sign*cmd.world.x(),.46);
        EXPECT_LE(cmd.world.norm(),.9201);
        EXPECT_NEAR(cmd.world.y(),0.,1.e-6);
        ++assist;
      }
    }
    if(test==edge || test==following) EXPECT_EQ(assist,10);
    else if(test==lost || test==coasting || test==projected) EXPECT_EQ(assist,1);
    else EXPECT_EQ(assist,0);
  }
}

TEST(Settle, ReleaseAStuckPivotOnlyOnceOnAnObservedOpenStep){
  enum Case {stalled, rotating, pause, tilt, smooth, short_error, offset, blocked};
  for(double sign:{-1.,1.})
    for(Case test:{stalled,rotating,pause,tilt,smooth,short_error,offset,blocked}){
    SCOPED_TRACE(test);
    auto w=hall();
    for(int i=0;i<w.w*w.h;++i){
      const double x=w.center(i).x()*sign;
      w.terrain[i].z=test==smooth?.16*x:(x>-.08?.05:0.);
      w.terrain[i].slope=.16;
    }
    if(test==offset) w.terrain[w.cell({.60*sign,-.20})].blocked=1;
    if(test==blocked) w.terrain[w.cell({.55*sign,0.})].blocked=1;
    w.distances();
    if(test==offset || test==blocked){
      Planner planner(w,{});
      EXPECT_FALSE(planner.spinSegment({.012*sign,0.},{.277*sign,0.}));
    }
    Navigator nav(w,{});
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    Perception scene(w);
    double t=1.;
    ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
    int ticks=0;
    for(int k=0;k<160;k++){
      auto m=stationary({.012*sign,0.},sign*(test==short_error?.085:.27));
      m.base.q=expQ(V3(0.,-sign*(test==tilt?.05:.16),0.))*m.base.q;
      m.sensor=m.base*mount(0.);
      m.omega.z()=test==rotating?.19:0.;
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      if(test==pause && ticks==2) nav.hold();
      const auto cmd=nav.update(m,scene,g,t);
      EXPECT_FALSE(cmd.success);
      if(nav.detail()=="STEP_UNLOAD"){
        ++ticks;
        EXPECT_GT(t,1.96);
        EXPECT_GT(sign*cmd.world.x(),.06);
        EXPECT_LT(sign*cmd.yaw_rate,0.);
        EXPECT_LE(cmd.world.norm(),1.220001);
        if(test==offset){ EXPECT_GT(cmd.world.y(),.02); }
      }
    }
    EXPECT_EQ(ticks,(test==stalled || test==offset)?12:test==pause?2:0);
  }
}

TEST(Settle, TransferModerateGradeSupportIntoTheVelocityIntegrator){
  auto w=hall();
  w.terrain[w.cell({0.,0.})].slope=.18;
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
  auto tick=[&](double x){
    auto m=stationary({x,0.});
    m.base.q=expQ(V3(0.,.18,0.));
    m.sensor=m.base*mount(0.);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<50;++k) tick(.032);
  ASSERT_EQ(nav.detail(),"SLOPE_HOLD");
  auto previous=tick(.021);
  EXPECT_LT(previous.world.x(),-.06);
  for(int k=0;k<55;++k){
    auto next=tick(.021);
    EXPECT_LT(next.world.norm(),.08);
    EXPECT_NEAR(next.world.x(),previous.world.x()*std::exp(-.02*45./80.),1e-6);
    previous=next;
  }
  EXPECT_TRUE(nav.parking());
  nav.cancel();
  EXPECT_TRUE(tick(.021).world.isZero());
}

TEST(Settle, SteepHoldIsUphillContinuousAndBelowStallAssist){
  const auto w=hall();
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(nav.accept({{0.,0.},kPi/2},t));
  auto tick=[&](double error,double grade,V2 offset=V2::Zero()){
    auto m=stationary(offset,kPi/2-error);
    m.base.q=expQ(V3(0.,std::atan(grade),0.))*m.base.q;
    m.sensor=m.base*mount(0.);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<50;++k) EXPECT_FALSE(tick(.075,.40).success);
  int arrivals=0;
  for(int k=0;k<65;++k){
    const auto cmd=tick(.005,.40);
    EXPECT_NEAR(cmd.world.x(),-(10.2*9.81*.4-35.)/80.,1e-6);
    EXPECT_NEAR(cmd.world.y(),0.,1e-6);
    if(cmd.success) ++arrivals;
  }
  ASSERT_EQ(arrivals,1);
  EXPECT_TRUE(nav.parking());
  EXPECT_LT(tick(.0,.52).world.norm(),.08);
  for(int k=0;k<30;++k){
    const auto cmd=tick(.0,.40,{.008,.009});
    EXPECT_LT(cmd.world.norm(),.08);
    EXPECT_LT(cmd.world.x(),-.060);
    EXPECT_LT(cmd.world.y(),0.);
    EXPECT_FALSE(cmd.success || cmd.abort);
  }
  EXPECT_TRUE(nav.parking());
  nav.hold();
  EXPECT_FALSE(nav.parking());
  EXPECT_TRUE(tick(.0,.40).world.isZero());
}
TEST(Settle, CrestDoesNotStepUpTheHoldingForceWhenAnAxleUnloads){
  const auto w=hall();
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
  auto tick=[&](double x){
    auto m=stationary({x,0.});
    m.base.q=expQ(V3(0.,std::atan(.40),0.));
    m.sensor=m.base*mount(0.);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<60;++k) tick(-.024);
  ASSERT_EQ(nav.detail(),"SLOPE_HOLD");
  EXPECT_GT(tick(-.0235).world.x(),0.);
  for(int k=0;k<45;++k){
    const auto cmd=tick(-.022);
    EXPECT_NEAR(cmd.world.x(),0.,.001);
  }
  ASSERT_TRUE(nav.parking());
  for(int k=0;k<30;++k) tick(-.012);
  EXPECT_LT(tick(-.012).world.x(),-.04);
  nav.cancel();
  EXPECT_TRUE(tick(-.012).world.isZero());
}
TEST(Settle, UnloadTheLowerAxleOnlyAtAMappedCrestWithAStalledTurn){
  for(double sign:{-1.,1.}) for(int mode=0;mode<5;++mode){
    auto w=hall();
    if(mode!=1) for(int i=0;i<w.w*w.h;++i){
      const double x=w.center(i).x()*sign;
      if(x>.10) w.terrain[i].z=-.30*(x-.10);
    }
    if(mode==2) w.terrain[w.cell({-.20*sign,0.})].z=-.08;
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    Navigator nav(w,{});
    Perception scene(w);
    double t=1.;
    ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
    auto tick=[&](double x,double yaw,double rate){
      auto m=stationary({sign*x,0.},sign*yaw);
      m.base.q=expQ(V3(0.,sign*.061,0.))*m.base.q;
      m.sensor=m.base*mount(0.);
      m.omega.z()=sign*rate;
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,t);
    };
    for(int k=0;k<88;++k) EXPECT_FALSE(tick(.020,.100,0.).success);
    ASSERT_EQ(nav.detail(),"SLOPE_HOLD");
    if(mode==3) g.joints.dyaw=.12;
    const auto action=tick(.020,.100,mode==4?-.17:0.);
    EXPECT_LE(action.world.norm(),.190001);
    if(mode==0){ EXPECT_LT(sign*action.world.x(),-.14); }
    else { EXPECT_GT(sign*action.world.x(),-.10); }
    EXPECT_LT(tick(.002,.1,0.).world.norm(),.02);
    EXPECT_GT(sign*tick(-.018,.10,0.).world.x(),0.);
  }
}

TEST(Settle, LingerOnACrestWithoutReleasingTheLastBrakeEffort){
  for(double side:{-1.,1.}){
    const auto w=hall();
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(nav.accept({{0.,0.},0.},t));
    auto tick=[&](double x,double v=0.){
      auto m=stationary({side*x,0.});
      m.base.q=expQ(V3(0.,.020,0.));
      m.sensor=m.base*mount(0.);
      m.velocity.x()=side*v;
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,t);
    };
    for(int k=0;k<60;++k) EXPECT_FALSE(tick(-.030).success);
    ASSERT_EQ(nav.detail(),"SLOPE_HOLD");
    ASSERT_GT(side*tick(-.024,.038).world.x(),.05);
    const auto handoff=tick(-.022,.015);
    EXPECT_GT(side*handoff.world.x(),.012);
    EXPECT_LT(handoff.world.norm(),.08);
    EXPECT_FALSE(handoff.success);
    double previous=side*tick(-.022).world.x();
    EXPECT_GT(previous,.02);
    int arrivals=0;
    for(int k=0;k<46;++k){
      const auto cmd=tick(-.022);
      EXPECT_GT(side*cmd.world.x(),0.);
      EXPECT_LT(side*cmd.world.x(),previous);
      previous=side*cmd.world.x();
      if(cmd.success) ++arrivals;
    }
    EXPECT_EQ(arrivals,1);
    ASSERT_TRUE(nav.parking());
    nav.hold();
    EXPECT_TRUE(tick(-.022).world.isZero());
  }
}
TEST(Settle, SlopeBrakeMaintainsZeroTranslationAndReleasesOnLossOrNewGoal){
  auto w=hall();
  for(int mode=0;mode<5;++mode){
    Navigator nav(w,{});
    Perception scene(w);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    double t=1.;
    ASSERT_TRUE(nav.accept({{0.,0.},.3},t));
    auto tick=[&](double error,double x=.0){
      auto m=stationary({x,0.},.3-error);
      m.base.q*=expQ(V3(.035,0.,0.));
      m.sensor=m.base*mount(0.);
      m.t=t+=.02;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,t);
    };
    for(int k=0;k<52;++k) EXPECT_FALSE(tick(.075).success);
    EXPECT_EQ(nav.detail(),"SLOPE_HOLD");
    // The chassis correcting yaw briefly moves the upright joint relative
    // to its own encoder. It must not cancel the brake or certify a stop.
    g.joints.dyaw=.102;
    for(int k=0;k<22;++k){
      auto cmd=tick(.008,.012);
      ASSERT_EQ(nav.detail(),"SLOPE_HOLD");
      EXPECT_FALSE(cmd.success);
      EXPECT_TRUE(cmd.world.isZero());
    }
    g.joints.dyaw=.0;
    bool reached=false;
    for(int k=0;k<25 && !reached;++k) reached=tick(.008).success;
    ASSERT_TRUE(reached);
    EXPECT_TRUE(nav.parking());
    EXPECT_FALSE(nav.busy());
    for(int k=0;k<40;++k){
      const auto cmd=tick(.003,.008);
      EXPECT_TRUE(cmd.world.isZero());
      EXPECT_FALSE(cmd.success || cmd.abort || cmd.request_up);
    }
    if(mode==0) nav.hold();
    if(mode==1) nav.cancel();
    if(mode==2) {EXPECT_TRUE(nav.accept({{0.,1.},0.},t));}
    if(mode==3) {EXPECT_TRUE(tick(.01,.14).world.isZero());}
    if(mode==4) {g.spinning=true;EXPECT_TRUE(tick(.01,.0).world.isZero());}
    EXPECT_FALSE(nav.parking());
    EXPECT_EQ(nav.busy(),mode==2);
  }
}

TEST(Passage, LandingCorrectionWaitsForFullRearClearanceAndKeepsTheHeadLocked){
  auto w=hall(true);
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(p.x()>.27 && (p.y()<-.39 || p.y()>.44)) w.terrain[i].blocked=1.;
  }
  w.distances();
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  const auto edge=planner.links().front();
  ASSERT_FALSE(planner.pivotClear(edge.exit));
  ASSERT_TRUE(planner.tightPivot(edge.exit+V2(0.,.025)));
  Navigator nav(w,{});
  Perception scene(w);
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=1.;
  auto step=[&](V2 p){
    auto m=stationary(p);
    m.t=g.joints.t=t+=.02;
    Cloud points;
    for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
      for(double z:{.09,.15,.19})
        points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    scene.observe(points,m);
    return nav.update(m,scene,g,t);
  };
  ASSERT_TRUE(nav.accept({{2.,0.},0.},t));
  for(int k=0;k<24;++k) step(edge.entry);
  ASSERT_EQ(nav.phase(),Phase::fold);
  g.want_upright=false;g.joints.roll=0.;g.ack_up=false;g.ack_t=t;
  for(int k=0;k<12;++k) step(edge.entry);
  ASSERT_EQ(nav.phase(),Phase::cross);
  for(double x:{0.,.25,.48}){
    const auto cmd=step({x,0.});
    EXPECT_NEAR(cmd.world.y(),0.,.005);
    EXPECT_FALSE(cmd.request_up);
  }
  const auto shift=step(edge.exit);
  EXPECT_EQ(nav.detail(),"EXIT_CENTRE");
  EXPECT_GT(shift.world.y(),.07);
  EXPECT_LE(shift.world.norm(),.220001);
  EXPECT_FALSE(shift.request_up);
  EXPECT_TRUE(g.locked());
  EXPECT_NEAR(shift.yaw_rate,0.,1e-8);
  bool lift=false;
  for(int k=0;k<12;++k){
    const auto cmd=step(edge.exit+V2(0.,.025));
    lift|=cmd.request_up.value_or(false);
    EXPECT_NEAR(cmd.yaw_rate,0.,1e-8);
  }
  EXPECT_TRUE(lift);
  EXPECT_EQ(nav.phase(),Phase::raise);
}

TEST(Passage, ExteriorShoulderCanBeWiderThanTheRailButNotCutThroughItsEnd){
  auto w=hall(true);
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    if(p.x()>.29 && (p.y()<-.34 || p.y()>.52)) w.terrain[i].blocked=1.;
  }
  w.distances();
  Planner planner(w,{});
  ASSERT_EQ(planner.links().size(),2u);
  const auto edge=planner.links().front();
  const auto q=planner.exitPivot(edge.exit,edge.exit,V2::UnitY(),0.,0.);
  ASSERT_TRUE(q);
  EXPECT_GT(q->y(),.045);
  EXPECT_LE(q->y(),.075);
  EXPECT_FALSE(planner.exitPivot({.28,0.},edge.exit,V2::UnitY(),0.,0.));
  EXPECT_FALSE(planner.exitPivot(edge.exit,edge.exit,V2::UnitY(),0.,kPi/4));
}

TEST(Passage, PreferARobustPivotWhenTheRailHasAnOpenShoulder){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      if(p.x()>.27 && sign*p.y()<-.39) w.terrain[i].blocked=1.;
    }
    w.distances();
    Planner planner(w,{});
    ASSERT_EQ(planner.links().size(),2u);
    const auto& edge=planner.links().front();
    const V2 normal(0.,sign);
    ASSERT_FALSE(planner.pivotClear(edge.exit));
    const auto q=planner.exitPivot(edge.exit,edge.exit,normal,0.,0.);
    ASSERT_TRUE(q);
    EXPECT_TRUE(planner.tightPivot(*q,.018));
    EXPECT_TRUE(planner.spinClear(*q-.012*normal));
    EXPECT_LE((*q-edge.exit).norm(),.075);
    EXPECT_TRUE(planner.fixedHeading(edge.exit,*q,0.));
  }
}

TEST(Passage, NoChassisSpinWhileLiftingEvenAfterAcknowledgement){
  const auto arena=hall(true);
  Navigator controller(arena,{});
  Perception scene(arena);
  const auto link=Planner(arena,{}).links().front();
  auto m=stationary(link.entry);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=10.;
  auto step=[&](bool fresh=true){
    m.t=t+=.02;
    if(fresh) g.joints.t=t;
    Cloud points;
    for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
      for(double z:{.09,.15,.19})
        points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    scene.observe(points,m);
    return controller.update(m,scene,g,t);
  };
  ASSERT_TRUE(controller.accept({{2.,0.},0.},t));
  for(int k=0;k<24;++k) step();
  ASSERT_EQ(controller.phase(),Phase::fold);
  g.want_upright=false;g.joints.roll=0.;g.ack_up=false;g.ack_t=t;
  for(int k=0;k<12;++k) step();
  ASSERT_EQ(controller.phase(),Phase::cross);
  m=stationary(link.exit);
  for(int k=0;k<14;++k) step();
  ASSERT_EQ(controller.phase(),Phase::raise);
  g.ack_up=true;g.want_upright=true;g.joints.roll=.45;
  EXPECT_EQ(step().yaw_rate,0.); // stale command response
  g.ack_t=t;g.joints.roll=.06;
  EXPECT_EQ(step().yaw_rate,0.);
  g.joints.roll=.50;g.joints.t=t-.2;
  EXPECT_EQ(step(false).yaw_rate,0.);
  for(int i=0;i<56;++i){
    g.joints.roll=.50+1.05*(i/55.);
    g.joints.droll=.35;
    const auto cmd=step();
    EXPECT_EQ(controller.phase(),Phase::raise);
    EXPECT_EQ(cmd.yaw_rate,0.);
    EXPECT_TRUE(cmd.world.isZero());
  }
  g.joints.roll=kPi/2;g.joints.droll=0.;g.joints.dyaw=.1;
  for(int i=0;i<8;++i) EXPECT_EQ(step().yaw_rate,0.);
  EXPECT_EQ(controller.phase(),Phase::raise);
  g.joints.dyaw=0.;
  for(int i=0;i<9 && controller.phase()==Phase::raise;++i) EXPECT_EQ(step().yaw_rate,0.);
  EXPECT_EQ(controller.phase(),Phase::plan);
}

TEST(Passage, BrakeToTheObservedCentreEvenWhileSettlingAlongTheRamp){
  const auto w=hall(true);
  PlannerConfig cfg;cfg.sweep=false;
  const auto link=Planner(w,cfg).links().front();
  for(double error:{-.012,.012}){
    Perception scene(w);
    Navigator nav(w,cfg);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    ASSERT_TRUE(nav.accept({{2.,0.},0.},1.));
    auto m=stationary(link.entry+V2(0.,error));
    m.velocity.x()=.031;
    Cloud points;
    for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
      for(double z:{.09,.15,.19}) points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    for(int k=1;k<=14;++k){
      m.t=1.+.02*k;
      scene.observe(points,m);
      const auto command=nav.update(m,scene,g,m.t);
      ASSERT_EQ(nav.phase(),Phase::align);
      EXPECT_FALSE(command.request_up);
      EXPECT_LT(command.world.y()*std::copysign(1.,error),-.08);
      EXPECT_LE(command.world.norm(),.45);
    }
  }
}

TEST(Passage, AControlTickAtTheExactRosDwellBoundaryCountsOnce){
  for(double start:{.04,1.04,13.82,35.04,181.78,340.08}){
    for(double interval:{.08,.10,.12,.16,.26,.36,.60}){
      const double end=start+interval;
      EXPECT_FALSE(dwellElapsed(start,end-1.e-9,interval));
      EXPECT_TRUE(dwellElapsed(start,end,interval));
      EXPECT_TRUE(dwellElapsed(start,end+.02,interval));
      EXPECT_FALSE(dwellElapsed(end,start,interval));
    }
  }
  EXPECT_FALSE(dwellElapsed(-1.,1.,.16));
}
TEST(Passage, BrakeBeforeCoastingAcrossTheObservedWallCentre){
  for(double sign:{-1.,1.}){
    SideBrake brake;
    EXPECT_EQ(brake.trim(-sign*.020,sign*.38),0.);
    brake.update(.02,-sign*.16,sign*1.12,sign*.35,true);
    EXPECT_NEAR(brake.trim(-sign*.020,sign*.38),-sign*.05,1.e-9);
    EXPECT_NEAR(brake.trim(-sign*.040,sign*.40),-sign*.032,1.e-9);
    EXPECT_EQ(brake.trim(-sign*.047,sign*.40),0.);
    EXPECT_EQ(brake.trim(-sign*.020,-sign*.38),0.);
    EXPECT_EQ(brake.trim(-sign*.004,sign*.38),0.);
    EXPECT_EQ(brake.trim(-sign*.007,sign*.19),0.);
    EXPECT_EQ(brake.trim(-sign*.121,sign*1.2),0.);
    brake.bias=-sign*.050;
    EXPECT_EQ(brake.trim(-sign*.020,sign*.38),0.);
    brake.update(.02,-sign*.08,sign*.57,sign*.11,false);
    EXPECT_EQ(brake.trim(-sign*.020,sign*.38),0.);
  }
}

TEST(Passage, CompensateOnlyPersistentCrossSlopeDuringAnAxialStop){
  for(double sign:{-1.,1.}){
    StopLoad model;
    auto load=[&](double tilt,double drift,double residual,bool clear=true){
      return sign*model.railLoad(.02,sign*tilt,sign*drift,0.,sign*residual,clear);
    };
    for(int i=0;i<4;++i) EXPECT_DOUBLE_EQ(load(.014,.002,.026),.026);
    EXPECT_LT(load(.014,.002,.026),-.010);
    const double inside=load(.014,.006,.026);
    EXPECT_LT(inside,load(.014,.008,.026));
    EXPECT_DOUBLE_EQ(load(.014,.009,.026),.026);
    EXPECT_DOUBLE_EQ(load(.014,.002,-.024),-.024);
    EXPECT_DOUBLE_EQ(load(.014,.002,.075),.075);
    EXPECT_DOUBLE_EQ(load(-.014,.002,-.026),-.026);
    EXPECT_DOUBLE_EQ(load(.014,.002,.026),.026);
    for(int i=0;i<6;++i) load(.014,.002,.026);
    EXPECT_DOUBLE_EQ(load(.014,.002,.026,false),.026);
    EXPECT_DOUBLE_EQ(load(.014,.002,.026),.026);
    EXPECT_DOUBLE_EQ(load(.04,.002,.026),.026);
    EXPECT_DOUBLE_EQ(load(.003,.002,.026),.026);
  }
}
TEST(Passage, SmallReboundKeepsPowerOffButRestartsTheEntireFoldDwell){
  const auto w=hall(true);
  PlannerConfig cfg;cfg.sweep=false;
  const auto link=Planner(w,cfg).links().front();
  Perception scene(w);
  Navigator nav(w,cfg);
  Gimbal g;
  g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=2.;
  ASSERT_TRUE(nav.accept({{2.,0.},0.},t));
  auto tick=[&](double speed){
    auto m=stationary(link.entry-V2(.022,0.));
    m.velocity.x()=speed;
    m.t=t+=.02;
    Cloud points;
    for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
      for(double z:{.09,.15,.19}) points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    scene.observe(points,m);
    return nav.update(m,scene,g,t);
  };
  for(int k=0;k<6;++k) tick(.024);
  ASSERT_EQ(nav.phase(),Phase::align);
  for(int k=0;k<10;++k){
    const auto command=tick(-.047);
    EXPECT_TRUE(command.world.isZero() && command.rest);
    ASSERT_FALSE(command.request_up);
    EXPECT_EQ(nav.phase(),Phase::align);
  }
  const auto moving=tick(-.085);
  EXPECT_FALSE(moving.rest);
  EXPECT_GT(moving.world.x(),0.);
  for(int k=0;k<8;++k){
    EXPECT_FALSE(tick(.01).request_up);
    EXPECT_EQ(nav.phase(),Phase::align);
  }
  for(int k=0;k<4 && nav.phase()==Phase::align;++k) tick(.01);
  EXPECT_EQ(nav.phase(),Phase::fold);
}

TEST(Passage, BrakingResponseNeedsAnApproachAndFreshObservations){
  for(double sign:{-1.,1.}){
    SideBrake brake;
    EXPECT_GT(sign*SideBrake::coast(sign*.032,-sign*.4,sign*.11),.020);
    EXPECT_LT(std::abs(SideBrake::coast(sign*.004,-sign*.4,sign*.11)),.005);
    EXPECT_GT(sign*SideBrake::coast(sign*.008,-sign*.04,sign*.11),.035);
    for(int k=0;k<15;++k)
      EXPECT_EQ(brake.update(.02,sign*.011,0.,-sign*.12,true),0.);
    EXPECT_EQ(brake.update(.02,sign*.110,-sign*.60,-sign*.40,true),0.);
    for(int k=1;k<=6;++k)
      brake.update(.02,sign*.07,-sign*(.60-.08*k),-sign*.35,true);
    const double bias=sign*brake.update(.02,sign*.027,-sign*.06,-sign*.14,true);
    EXPECT_GT(bias,.05);
    EXPECT_LE(bias,.115);
    EXPECT_EQ(brake.update(.02,-sign*.006,-sign*.04,-sign*.14,true),0.);
    EXPECT_EQ(brake.update(.02,sign*.015,-sign*.01,-sign*.14,false),0.);
    EXPECT_EQ(brake.update(.02,sign*.015,-sign*.01,-sign*.14,true),0.);
  }
}

TEST(Passage, UnresponsiveSideDriveGetsBoundedBiasOnlyWhileClosingToTheSameWall){
  const auto w=hall(true);
  PlannerConfig cfg;cfg.sweep=false;
  const auto link=Planner(w,cfg).links().front();
  for(double sign:{-1.,1.}){
    Perception scene(w);
    Navigator nav(w,cfg);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    ASSERT_TRUE(nav.accept({{2.,0.},0.},1.));
    double t=1.;
    auto step=[&](double y,double speed=0.){
      auto m=stationary(link.entry+V2(0.,sign*y));
      m.t=t+=.02;
      m.velocity.y()=sign*speed;
      Cloud points;
      for(double wall:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
        for(double z:{.09,.15,.19}) points.push_back((m.sensor.inverse()*V3(x,wall,z)).cast<float>());
      scene.observe(points,m);
      const auto cmd=nav.update(m,scene,g,m.t);
      EXPECT_FALSE(cmd.request_up);
      EXPECT_EQ(nav.phase(),Phase::align);
      return sign*cmd.world.y();
    };
    EXPECT_NEAR(step(.013),-.108,.001);
    for(int i=0;i<14;++i) EXPECT_GE(step(.013),-.184);
    EXPECT_LT(step(.013),-.16);
    EXPECT_GT(step(.013,-.038),-.115);
    for(int i=0;i<14;++i) step(.013);
    EXPECT_LT(step(.013),-.16);
    EXPECT_GT(step(-.016),0.);
    EXPECT_LT(step(-.016),.14);
  }
}

TEST(Passage, FinishALateralCorrectionAcrossSmallWallNoiseBeforeTheStopDwell){
  const auto w=hall(true);
  PlannerConfig cfg;cfg.sweep=false;
  const auto link=Planner(w,cfg).links().front();
  for(double sign:{-1.,1.}){
    Perception scene(w);
    Navigator nav(w,cfg);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    ASSERT_TRUE(nav.accept({{2.,0.},0.},1.));
    double t=1.;
    auto step=[&](double y){
      auto m=stationary(link.entry+V2(0.,sign*y));
      m.t=t+=.02;
      Cloud points;
      for(double wall:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
        for(double z:{.09,.15,.19}) points.push_back((m.sensor.inverse()*V3(x,wall,z)).cast<float>());
      scene.observe(points,m);
      return nav.update(m,scene,g,m.t);
    };
    for(int k=0;k<5;++k) step(.012);
    const auto command=step(.009);
    EXPECT_LT(sign*command.world.y(),-.08);
    EXPECT_FALSE(command.request_up);
    for(int k=0;k<7;++k){
      const auto stopped=step(.004);
      EXPECT_TRUE(stopped.world.isZero());
      EXPECT_FALSE(stopped.request_up);
    }
    for(int k=0;k<6;++k) step(.004);
    EXPECT_EQ(nav.phase(),Phase::fold);
  }
}

TEST(Passage, AcknowledgementMotionAndCorrectionAreIndependent){
  auto arena=hall(true);
  PlannerConfig cfg;
  cfg.sweep=false;
  Navigator controller(arena,cfg);
  Perception scene(arena);
  const auto link=Planner(arena,cfg).links().front();
  auto m=stationary(link.entry);
  Gimbal g;
  g.connected=true;g.want_upright=true; g.joints.roll=kPi/2;
  double t=10.;
  bool show_walls=false;
  auto step=[&]{
    m.t=t+=.02;
    Cloud points;
    if(show_walls)
      for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
        for(double z : {.09,.15,.19})
          points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    scene.observe(points,m);
    return controller.update(m,scene,g,t);
  };
  ASSERT_TRUE(controller.accept({{2,0},0.},t));
  // A perfect map pose alone cannot arm the fold request.
  for(int k=0;k<20;++k){
    auto idle=step();
    EXPECT_FALSE(idle.request_up.has_value());
    EXPECT_TRUE(idle.world.isZero());
  }
  ASSERT_EQ(controller.phase(),Phase::align);
  show_walls=true;
  bool folded=false;
  for(int k=0;k<20;++k){
    auto command=step();
    EXPECT_TRUE(command.world.isZero());
    if(command.request_up && !*command.request_up) folded=true;
  }
  ASSERT_TRUE(folded);
  ASSERT_EQ(controller.phase(),Phase::fold);
  g.want_upright=false;g.joints.roll=0.;g.ack_t=9.;g.ack_up=false;
  // The actuator may settle after the wheels have slid sideways. Neither
  // a stale acknowledgement nor a recent encoder excursion admits trim.
  m=stationary(link.entry+V2(0,.018));
  for(int k=0;k<15;++k) EXPECT_TRUE(step().world.isZero());
  EXPECT_EQ(controller.phase(),Phase::fold);
  g.ack_t=t;g.joints.roll=.2;
  for(int k=0;k<15;++k) EXPECT_TRUE(step().world.isZero());
  EXPECT_EQ(controller.phase(),Phase::fold);
  g.joints.roll=0.;
  g.last_excursion=g.joints.t;
  for(int k=0;k<5;++k) EXPECT_TRUE(step().world.isZero());
  g.last_excursion=-1.;
  const auto trim=step();
  EXPECT_LT(trim.world.y(),-.05);
  EXPECT_NEAR(trim.world.x(),0.,1.e-5);
  EXPECT_FALSE(trim.request_up.has_value());
  EXPECT_EQ(controller.phase(),Phase::fold);
  g.ack_up=true;
  EXPECT_TRUE(step().world.isZero());
  g.ack_up=false;
  m=stationary(link.entry);
  g.joints.yaw=2*kPi+.016;
  for(int k=0;k<15;++k) EXPECT_TRUE(step().world.isZero());
  EXPECT_EQ(controller.phase(),Phase::fold);
  // A confirmed homing turret may still be above the tighter entry
  // tolerance at nine seconds. It is neither a release nor an abort.
  g.joints.yaw=2*kPi+.008;
  for(int k=0;k<430;++k){
    const auto cmd=step();
    EXPECT_FALSE(cmd.abort);
    EXPECT_TRUE(cmd.world.isZero());
  }
  ASSERT_EQ(controller.phase(),Phase::fold);
  g.joints.yaw=2*kPi;
  for(int k=0;k<12;++k) step();
  ASSERT_EQ(controller.phase(),Phase::cross);
  EXPECT_GT(step().world.x(),0);
  m=stationary({0.,0.},.092);
  const auto correct=step();
  EXPECT_TRUE(correct.world.isZero());
  EXPECT_LT(correct.yaw_rate,0.);
  g.joints.roll=.15;
  const auto locked=step();
  EXPECT_TRUE(locked.world.isZero());
  EXPECT_EQ(locked.yaw_rate,0.);
  controller.cancel();
  EXPECT_FALSE(controller.busy());
  EXPECT_EQ(controller.phase(),Phase::cross);
  EXPECT_FALSE(controller.wantSweep());
  EXPECT_TRUE(step().world.isZero());
  ASSERT_TRUE(controller.accept({{-2.,0.},0.},t));
  EXPECT_TRUE(step().world.isZero());
  m=stationary({0.,0.});
  g.joints.roll=0.;
  for(int k=0;k<12;++k) step();
  EXPECT_GT(step().world.x(),0.);
  m=stationary(link.exit);
  bool raised=false;
  for(int k=0;k<14;++k){
    auto command=step();
    if(command.request_up && *command.request_up) raised=true;
  }
  EXPECT_TRUE(raised);EXPECT_EQ(controller.phase(),Phase::raise);
  g.ack_up=true;g.ack_t=t;g.want_upright=true;
  for(int k=0;k<10;++k) step();
  EXPECT_EQ(controller.phase(),Phase::raise);
  g.joints.roll=kPi/2;
  for(int k=0;k<8;++k) step();
  EXPECT_NE(controller.phase(),Phase::raise);
}

TEST(Passage, RelativeMeasurementCancelsGlobalShift){
  auto world=hall(true);Perception scene(world);
  auto observe=[&](double t,double bias,bool both) {
    Motion m=stationary({-1.,bias+.027});
    m.t=t;
    Cloud returns;
    for(double y : {-.377,.377}){
      if(!both && y<0.) continue;
      for(double s=-.15;s<=.15;s+=.02)
        for(double h=.06;h<.218;h+=.03)
          returns.push_back((m.sensor.inverse()*V3(s,y+bias,h)).cast<float>());
    }
    scene.observe(returns,m);
  };
  observe(1.,0.,true);
  auto dual=scene.opening(0);
  ASSERT_EQ(dual.sides,2);
  EXPECT_NEAR(dual.relative,.027,.0001);
  observe(1.2,-.045,false);
  auto single=scene.opening(0);
  ASSERT_EQ(single.sides,1);
  EXPECT_NEAR(single.relative,.027,.0001);
  EXPECT_NEAR(single.offset,-.045,.0001);
  observe(1.3,-.125,false);
  observe(1.4,-.172,false);
  const auto tracked=scene.opening(0);
  ASSERT_EQ(tracked.sides,1);
  EXPECT_NEAR(tracked.relative,.027,.0001);
  EXPECT_NEAR(tracked.relative_t,1.4,.0001);
  EXPECT_NEAR(tracked.offset,-.172,.0001);
  observe(2.2,-.172,false);
  EXPECT_FALSE(scene.opening(0).recent(2.2));
}

TEST(Passage, RelativeSpeedUsesTheInertialChordBeforeTheMapMatch){
  auto world=hall(true);
  for(const auto& axis:{V2(1.,0.),V2(0.,1.),V2(-.6,.8)}){
    auto gate=world.gates[0];gate.axis=axis;
    const V2 n=normal(axis);
    auto point=[&](double y)->V2{return gate.center+y*n;};
    Aperture a;
    a.t=a.relative_t=1.;a.sides=2;a.projected=.04;a.relative=.015;
    auto advance=[&](Aperture previous,double projection,double predicted,
                     double measured,double step,double lateral_speed){
      Motion m=stationary(point(projection));
      m.registration={previous.t,point(predicted),step*n};
      Aperture sample;
      sample.t=sample.relative_t=m.t=previous.t+.10;
      sample.sides=2;sample.relative=measured;sample.rate=lateral_speed;
      sample.compare(previous,m,gate);
      return sample;
    };
    // First interval has accurate velocity and a 30 mm registration
    // jump. The velocity change is applied only to the next interval.
    auto b=advance(a,.072,.042,.017,.055,.075);
    EXPECT_EQ(b.intervals,1);
    EXPECT_EQ(b.drift(1.20),0.);
    auto c=advance(b,.033,.0795,.019,-.010,.065);
    EXPECT_EQ(c.intervals,2);
    EXPECT_NEAR(c.drift(1.33),-.045,1.e-8);
    EXPECT_NEAR(c.rate+c.drift(1.33),.020,1.e-8);
    EXPECT_EQ(c.drift(1.45),0.);
    EXPECT_EQ(c.drift(1.19),0.);
    EXPECT_EQ(advance(c,.04,.0395,.060,0.,0.).intervals,0);
    EXPECT_EQ(advance(c,.04,.0395,.021,.11,0.).intervals,0);
    c.relative_t-=.1;
    EXPECT_EQ(c.drift(1.32),0.);
    EXPECT_EQ(advance(c,.04,.0395,.021,0.,0.).intervals,0);
    c.relative_t=c.t;c.face=1;c.sides=1;
    EXPECT_EQ(advance(c,.04,.0395,.021,0.,0.).intervals,0);
  }
}

TEST(Passage, SpanTrimRequiresIndependentPairsAndNeverWidensTheOpening){
  for(int mode=0;mode<7;++mode){
    auto w=hall(true);
    w.mode=mode==4?"adapted":"coarse";
    for(double x:{-2.5,2.5}){
      auto g=w.gates.front();g.center.x()=x;
      w.gates.push_back(g);
    }
    auto& gate=w.gates.front();
    gate.face_spacing=mode==5?.86:.822;
    gate.sparse_span=mode!=3;
    if(mode==6) w.gates.back().width=.67;
    Perception scene(w);
    double t=1.;
    const auto measure=[&](int i,int side,double width){
      const V2 p=w.gates[i].center;
      Motion m=stationary(p+V2(-.65,0.));m.t=t+=.10;
      Cloud cloud;
      for(int k:{-1,1}) if(!side || k==side)
        for(double dx=-.14;dx<.15;dx+=.02)
          for(double z=.075;z<.222;z+=.027)
            cloud.push_back((m.sensor.inverse()*V3(p.x()+dx,.5*k*width,z)).cast<float>());
      scene.observe(cloud,m);
      return scene.opening(i);
    };
    for(int k=0;k<12;++k) ASSERT_EQ(measure(1,0,.800).sides,2);
    EXPECT_EQ(measure(0,-1,.8).trim,0.);
    for(int k=0;k<(mode==1?7:12);++k) ASSERT_EQ(measure(2,0,mode==2?.820:.798).sides,2);
    for(int k:{-1,1}){
      auto a=measure(0,k,.8);
      ASSERT_EQ(a.sides,1);
      EXPECT_LT(a.paired_t,0.);
      EXPECT_EQ(a.spacing,gate.face_spacing);
      EXPECT_NEAR(a.relative,k*.5*(gate.face_spacing-.8),1.e-6);
      EXPECT_NEAR(a.trim,mode==0?-k*.008:0.,1.e-6);
    }
    ASSERT_EQ(measure(0,0,.804).sides,2);
    EXPECT_EQ(measure(0,1,.804).trim,0.);
    scene.clear();
    EXPECT_EQ(measure(0,1,.8).trim,0.);
  }
}

TEST(Passage, AFlatLandingOrAnEndCapCannotActAsTheSideWall){
  auto world=hall(true);
  auto& gate=world.gates[0];
  gate.face_spacing=.8;
  gate.width=.7;
  Perception scene(world);
  Motion m=stationary({-1.,.11});
  m.t=1.;
  Cloud points;
  auto add=[&](double x,double y,double z){
    points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
  };
  for(int i=0;i<500;++i){
    add(-.20+.0008*i,.33,.042);
    add(-.20+.0008*i,.34,.082);
    add(-.15,.294+.00015*i,.09+.001*(i%100));
  }
  scene.observe(points,m);
  EXPECT_FALSE(scene.opening(0).recent(1.));
  for(double x=-.12;x<=.12;x+=.01)
    for(double z : {.074,.105,.156,.19}) add(x,.47,z);
  m.t=1.1;
  scene.observe(points,m);
  const auto a=scene.opening(0);
  ASSERT_EQ(a.sides,1);
  EXPECT_NEAR(a.offset,.07,.001);
  EXPECT_NEAR(a.relative,.04,.001);
}

TEST(Planner, CornerClippingFailsAtAnySampleSpacing){
  auto w=hall();
  w.terrain[w.cell({0.,0.})].blocked=1;w.distances();
  Planner p(w,{});
  for(double k=0.;k<.04;k+=.003){
    EXPECT_EQ(p.segment({-.75,.10+k},{.10+k,.75}),
              p.segment({.10+k,.75},{-.75,.10+k}));
  }
  EXPECT_FALSE(p.segment({-.75,0.},{.7,.12}));
}

TEST(Planner, SubcellShortcutClipsTheHullEvenThoughEveryCellCentreFits){
  auto w=hall();
  const int wall=w.cell({0.,0.});
  Planner planner(w,{});
  const V2 a{-.336,-.29},b{-.336,.29};
  ASSERT_TRUE(planner.segment(a,b));
  for(bool roof:{false,true}){
    w.terrain[wall]={0.,roof?.30f:5.f,0.,roof?0.f:1.f};
    w.distances();
    planner.refresh();
    ASSERT_TRUE(planner.poseClear(a,0.) && planner.poseClear(b,0.));
    for(int k=0;k<=30;++k) ASSERT_TRUE(planner.standable(a+(b-a)*(k/30.)));
    EXPECT_FALSE(planner.poseClear(.5*(a+b),0.));
    EXPECT_FALSE(planner.segment(a,b));
    EXPECT_FALSE(planner.segment(b,a));
    EXPECT_TRUE(planner.segment({-.349,-.29},{-.349,.29}));
    const auto path=planner.plan(a,b,{},0.);
    ASSERT_TRUE(path.valid());
    for(size_t k=1;k<path.points.size();++k)
      ASSERT_TRUE(planner.segment(path.points[k-1].p,path.points[k].p));
  }
  w.terrain[wall]={0.,5.,0.,0.};
  w.distances();
  planner.refresh();
  EXPECT_TRUE(planner.segment(a,b));
}
} // namespace
} // namespace sentry
