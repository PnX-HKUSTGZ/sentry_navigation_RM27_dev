#include "sentry/crossing_queue.hpp"
#include "sentry/perception.hpp"
#include "sentry/parking_strip.hpp"
#include <gtest/gtest.h>

namespace sentry {
namespace {
FaceProfile surface(const V2& axis,double shift,int moving=10,int crop=0){
  std::vector<V2> hits;
  const V2 tangent=normal(axis);
  for(int i=crop;i<10;++i){
    const V2 x=(.02+.04*i)*tangent;
    for(int j=-20;j<=20;++j){
      hits.push_back(x+(.25+(i<moving?shift:0.)+.0008*j)*axis);
    }
    hits.push_back(x-.25*axis);
    hits.push_back(x+.28*axis);
  }
  return FaceProfile::measure(hits,.85*axis);
}

TEST(FaceMotion, MatchTheSamePortionsOfAFaceWhileOneCornerIsDisappearing){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k);
    FaceMotion still;
    for(int i=0;i<5;++i){
      const auto f=surface(axis,.001*(i%2),10,i%2);
      EXPECT_DOUBLE_EQ(still.advance(f,axis,1.+.1*i),0.);
      EXPECT_DOUBLE_EQ(still.advance(f,axis,1.+.1*i),0.);
    }
    const auto moved=surface(axis,.012,10,3);
    for(int failure=0;failure<8;++failure){
      auto trial=still;
      FaceProfile current=moved;
      if(failure==0) current=surface(axis,.026,2);
      if(failure==1) current=surface(axis,-.012);
      if(failure==2) current=surface(axis,.003);
      if(failure==3) current=surface(axis,.014,4);
      if(failure==4) current.first+=20;
      if(failure==5) current.sign=-sign;
      if(failure==6) current={};
      EXPECT_DOUBLE_EQ(trial.advance(current,axis,failure==7?1.65:1.5),0.);
    }
    EXPECT_NEAR(still.advance(moved,axis,1.5),.0115,.001);
    EXPECT_DOUBLE_EQ(still.advance(moved,axis,1.5),0.);
    EXPECT_DOUBLE_EQ(still.advance(moved,axis,1.6),0.);
    FaceMotion missing;
    for(int i=0;i<6;++i) EXPECT_EQ(missing.advance(surface(axis,0.),axis,1.),0.);
    EXPECT_EQ(missing.advance(moved,axis,1.1),0.);
  }
}

TEST(FaceMotion, KeepAnIsolatedExtensionWithoutTurningAMovingSideTowardsTheRobot){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<6;++mode){
    const V2 side=sign*V2::Unit(k),along=V2::Unit(1-k);
    const auto patch=[&](double shift,int extra){
      std::vector<V2> returns;
      for(int i=-7;i<7;++i) for(int j=-24;j<=24;++j)
        returns.push_back((.02+.04*i)*along+(.22+shift+.00045*j)*side);
      for(int i=0;i<extra;++i) returns.push_back(.35*side);
      return FaceProfile::measure(returns,1.15*side);
    };
    Tracker tracker;
    std::vector<Track> initial{{0,45,V2::Zero(),.64*along,.47,1.,.1}};
    auto& prior=initial.front();
    const V2 half=.30*along+.25*V2::Unit(k);
    prior.observed_span=2.*half;prior.span_count=6;prior.span_stamp=1.;
    prior.strip={-half,half,820};prior.profile=patch(0.,0);
    ASSERT_TRUE(std::isfinite(prior.profile.plane));
    if(mode==1) prior.profile={};
    if(mode==2) prior.strip.observations=60;
    tracker.match(initial,1.,true);
    std::vector<Track> next{{0,1,.064*along+.12*side,V2::Zero(),.47,1.1,1.1}};
    auto& d=next.front();
    const V2 a=.064*along+.18*side-.30*along,b=.064*along+.35*side+.30*along;
    d.strip={a.cwiseMin(b),a.cwiseMax(b),820};
    if(mode==3) d.strip.low-=.06*along;
    d.box={d.strip.low,d.strip.high,0};
    d.profile=patch(mode==4?.035:0.,mode==5?5:1);
    EXPECT_EQ(std::isfinite(d.profile.plane),mode!=5);
    tracker.match(next,1.1,true);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    EXPECT_GT(car.v.dot(along),.45);
    if(mode==0){
      EXPECT_LT(std::abs(car.v[k]),.015);
      EXPECT_LT(std::abs(car.p[k]),.007);
      EXPECT_GE(car.radius,(car.p-b).norm()+.069);
      EXPECT_EQ(car.strip.high,d.strip.high);
      EXPECT_EQ(car.strip.low,d.strip.low);
    } else EXPECT_GT(car.v.dot(side),.25);
  }
}

TEST(FaceMotion, RecheckBothEndsOfAStoppedShuttleBeforeInferringAnInwardTurn){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int fault=0;fault<=8;++fault){
    const V2 normal=sign*V2::Unit(k),along=V2::Unit(1-k);
    const auto view=[&](double shift,int tips){
      std::vector<V2> points;
      for(int i=-7;i<7;++i) for(int j=-25;j<=25;++j)
        points.push_back((.02+.04*i)*along+(.21+shift+.0004*j)*normal);
      for(int i=0;i<tips;++i) points.push_back(.36*normal);
      return FaceProfile::measure(points,1.2*normal);
    };
    const auto strip=[&](double back,double front,double slide){
      const V2 a=back*normal+(-.30+slide)*along,b=front*normal+(.30+slide)*along;
      return Track::Bounds{a.cwiseMin(b),a.cwiseMax(b),714};
    };
    Tracker tracker;
    std::vector<Track> before{{0,42,V2::Zero(),V2::Zero(),.46,3.,.4}};
    auto& o=before.front();
    o.quiet=3;o.step_dt=.1;o.inbound=.70*along;o.moving_stamp=2.40;
    o.strip=strip(.15,.235,0.);o.profile=view(0.,0);
    if(fault==1) o.inbound=.55*normal;
    if(fault==2) o.quiet=1;
    if(fault==3) o.brake_hint=.36*normal;
    if(fault==4) o.moving_stamp=1.;
    auto raw=o;
    tracker.match(before,3.,true);
    std::vector<Track> next{{0,1,.12*normal,V2::Zero(),.46,3.1,3.1}};
    auto& d=next.front();
    d.strip=strip(fault==5?.18:.151,.36,fault==6?.045:.004);
    d.box={d.strip.low,d.strip.high,0};
    d.profile=view(fault==7?.04:.002,fault==8?4:1);
    raw.correct(d.p,d.radius,3.1);
    tracker.match(next,3.1,true);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    if(fault){
      ASSERT_GT(raw.v.dot(normal),.20);
      EXPECT_EQ(car.v,raw.v) << fault;
      EXPECT_EQ(car.p,raw.p) << fault;
      continue;
    }
    EXPECT_LT(car.v.norm(),.02);
    EXPECT_LT(car.last_step.norm(),.004);
    EXPECT_DOUBLE_EQ(car.moving_stamp,2.40);
    EXPECT_FALSE(car.parked());
    EXPECT_GE(car.radius,(car.p-(.36*normal+.304*along)).norm()+.069);
    EXPECT_EQ(car.strip.low,d.strip.low);
    EXPECT_EQ(car.strip.high,d.strip.high);
    std::vector<Track> clear{{0,1,V2::Zero(),V2::Zero(),.46,3.2,3.2}};
    clear.front().strip=strip(.15,.235,0.);clear.front().profile=view(0.,0);
    tracker.match(clear,3.2,true);
    EXPECT_LT(tracker.tracks().front().v.norm(),.03);
  }
}

TEST(FaceMotion, OnlyEarlyWarningFromACompleteStationaryTrack){
  const V2 axis=V2::UnitY();
  const auto check=[&](int fault){
    Track car{8,22,V2::Zero(),V2::Zero(),.45,2.,1.};
    car.quiet=6;car.measured=car.box={{-.28,-.25},{.28,.25},12};
    car.strip={{-.28,-.25},{.28,.28},630};
    ParkingStrip monitor;
    ParkingStrip::Closing result;
    for(int i=0;i<=4;++i){
      car.stamp=2.+.10*i;
      car.profile=surface(axis,i==4?.012:0.);
      if(i==4){
        if(fault==1) car.measured.observations=2;
        if(fault==2) car.split_axis=0;
        if(fault==3) car.unseen=true;
        if(fault==4) car.departing=1;
        if(fault==5) car.brake_hint=-.08*axis;
        if(fault==6) car.profile={};
      }
      result=monitor.observe(car,axis,.28,car.p);
      if(i<4){EXPECT_EQ(result.speed,0.);}
    }
    EXPECT_DOUBLE_EQ(monitor.faceAdvance(2.48),result.advance);
    EXPECT_DOUBLE_EQ(monitor.faceAdvance(2.61),0.);
    return result;
  };
  const auto moving=check(0);
  EXPECT_NEAR(moving.advance,.012,.0001);
  EXPECT_NEAR(moving.speed,.24,.001);
  for(int i=1;i<=6;++i) EXPECT_EQ(check(i).speed,0.);
}

TEST(ParkingStrip, SingleClippedCornerCannotHideDepartureOrProveClearance){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),side=V2::Unit(1-k);
    const std::array<double,6> front{2.646,2.652,2.653,2.662,2.667,2.688};
    const std::array<double,6> back{2.151,2.142,2.167,2.158,2.215,2.197};
    const std::array<double,6> center{2.399,2.397,2.410,2.410,2.428,2.443};
    auto run=[&](int fault){
      ParkingStrip monitor;
      Track car{4,33,2.410*axis,V2::Zero(),.39,1.,.2};
      car.anchor=2.415*axis;car.quiet=13;car.measured.observations=11;
      ParkingStrip::Closing hint;
      for(size_t i=0;i<front.size();++i){
        car.stamp=1.+.1*i+(fault==1 && i>=2?.12:0.);
        car.strip.observations=fault==2 && i==2?91:1600;
        const double lateral=.001*(i%3)+(fault==3 && i==5?.023:0.);
        const V2 near=axis*front[i]+side*(lateral+.28);
        const V2 far=axis*(fault==4 && i==5?2.151:back[i])+side*(lateral-.28);
        car.strip.high=near.cwiseMax(far);car.strip.low=near.cwiseMin(far);
        car.last_measurement=axis*(fault==5 && i==5?2.418:center[i]);
        car.last_step=i?V2(car.last_measurement-axis*center[i-1]):V2::Zero();
        car.split_axis=fault==6 && i==2?1-k:-1;
        hint=monitor.observe(car,axis,2.67,car.p);
        if(i<5){EXPECT_DOUBLE_EQ(hint.speed,0.);}
      }
      return hint;
    };
    const auto launch=run(0);
    EXPECT_NEAR(launch.advance,.033,1e-6);
    EXPECT_NEAR(launch.speed,.37,1e-6);
    for(int fault=1;fault<=6;++fault) EXPECT_DOUBLE_EQ(run(fault).speed,0.)<<fault;
  }
}

TEST(RecentLane, AFragmentedTurnCannotHideThePreviouslyAdvancingEdge){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    const V2 along=sign*V2::Unit(k),out=side*V2::Unit(1-k);
    const V2 p=1.24*along+.94*out,step=-.86*out+.32*along;
    const auto car=[&](int i){
      Track o{35,12+i,(i-3)*.08*along,.14*along,.47,1.+i*.10};
      V2 half=V2::Constant(.25);
      half[k]=.31;
      o.strip={o.p-half,o.p+half,120};
      return o;
    };
    const auto check=[&](const RecentLane& h,double t,const V2& cmd){
      return h.blindApproach(p,V2::Zero(),cmd,{},t,.02);
    };
    RecentLane lane;
    for(int i=0;i<4;++i){
      auto o=car(i);
      lane.observe(o,o.stamp+.10);
      lane.observe(o,o.stamp+.12);
      if(i<3) EXPECT_FALSE(check(lane,o.stamp+.27,step));
    }
    EXPECT_FALSE(check(lane,1.45,step));
    auto tip=car(4);
    tip.strip.high[1-k]=tip.strip.low[1-k]+.035;
    lane.observe(tip,1.52);
    auto look=check(lane,1.57,step);
    ASSERT_TRUE(look);
    EXPECT_NEAR((*look-.31*along).norm(),0.,1.e-9);
    EXPECT_FALSE(check(lane,1.57,-step));
    EXPECT_FALSE(check(lane,1.57,along));
    EXPECT_FALSE(lane.blindApproach(1.24*along+.50*out,V2::Zero(),step,{},1.57,.02));
    EXPECT_FALSE(check(lane,2.17,step));
    auto next=car(5);
    lane.observe(next,1.64);
    EXPECT_FALSE(check(lane,1.70,step));
    EXPECT_FALSE(check(lane,1.84,step));
    for(int fault=0;fault<6;++fault){
      RecentLane invalid;
      for(int i=0;i<4;++i){
        auto o=car(i);
        if(fault==0) o.v=.77*along;
        if(i==1){
          if(fault==1) o.id++;
          if(fault==2) o.strip.high[1-k]+=.10;
          if(fault==3) o.strip.observations=10;
          if(fault==4) o.strip.low[k]=o.strip.high[k]-.10;
          if(fault==5) o.split_axis=k;
        }
        invalid.observe(o,o.stamp+.10);
      }
      EXPECT_FALSE(check(invalid,1.57,step))<<fault;
    }
  }
}

TEST(RecentLane, OldPositionsCanVetoOnlyAnInwardStepBeforeEntry){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),toward=V2::Unit(1-k);
    RecentLane lane;
    Track car{9,18,V2::Zero(),.80*axis,.46,2.,1.};
    const V2 p=-1.21*toward;
    for(int i=0;i<=8;++i){
      car.stamp=car.moving_stamp=2.+.10*i;car.p=.08*i*axis;
      for(int j=0;j<6;++j) lane.observe(car,car.stamp+.02*j);
    }
    const auto check=[&](const V2& q,const V2& u,double t=2.86){
      return lane.entering(car,q,.52*toward,u,t,.016);
    };
    EXPECT_TRUE(check(p,1.1*toward));
    EXPECT_FALSE(check(p,-toward));
    EXPECT_FALSE(check(p,.14*toward));
    EXPECT_FALSE(check(.65*p,toward));
    EXPECT_FALSE(check(p,toward,3.6));
    ++car.id;EXPECT_FALSE(check(p,toward));--car.id;
    car.stamp=4.95;EXPECT_FALSE(check(p,toward,5.0));
  }
}

TEST(RecentLane, DoNotBackAcrossARecentlyVacatedSideWhenAContourIsLost){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 u=sign*V2::Unit(k),n=normal(u),p=.63*u+.34*n;
    RecentLane lane;
    Track car{0,14,V2::Zero(),.41*u,.46,1.1,.1};
    lane.leaving(car,p,1.15);
    EXPECT_TRUE(lane.escapeSide(p,1.15).isZero());
    car.closing_face=true;
    lane.leaving(car,p,1.48);
    EXPECT_TRUE(lane.escapeSide(p,1.50).isZero());
    lane.leaving(car,p,1.16);
    EXPECT_TRUE(lane.escapeSide(1.54*u+.83*n,2.87).isApprox(n));
    EXPECT_TRUE(lane.escapeSide(1.54*u-.25*n,2.87).isZero());
    EXPECT_TRUE(lane.escapeSide(1.54*u+1.40*n,2.87).isZero());
    EXPECT_TRUE(lane.escapeSide(-.84*u+.65*n,2.87).isZero());
    EXPECT_TRUE(lane.escapeSide(p,1.07).isZero());
    EXPECT_TRUE(lane.escapeSide(p,3.26).isZero());
  }
}

TEST(RecentLane, BrakeBeforeTheReturnLaneAtCruiseSpeed){
  RecentLane lane;
  Track car{23,20,V2::Zero(),{.54,.72},.46,0.,0.};
  for(int i=0;i<=19;++i){
    car.stamp=car.moving_stamp=2.+.10*i;
    car.p=i*.10*car.v;
    lane.observe(car,car.stamp+.08);
  }
  // The last observed car is nearly three metres away. At 2.9 m/s
  // the braking envelope already reaches its earlier positions.
  const V2 n=-normal(car.v.normalized()),p=2.11*n;
  EXPECT_GT((car.p-p).norm(),2.70);
  EXPECT_TRUE(lane.entering(car,p,-2.90*n,-2.90*n,3.99,.016));
  EXPECT_FALSE(lane.entering(car,p,-2.90*n,n,3.99,.016));
  EXPECT_FALSE(lane.entering(car,p,-.50*n,-.50*n,3.99,.016));
  EXPECT_FALSE(lane.entering(car,.50*n,-2.90*n,-2.90*n,3.99,.016));
}

TEST(RecentLane, LeaveRoomWhenTheCarAheadBrakesAfterAShortStraightRun){
  for(double sign:{-1.,1.}){
    RecentLane lane,split;
    const V2 a(.6,.8*sign),b=normal(a);
    Track car{13,11,V2::Zero(),-.82*a,.46,0.,0.};
    for(int i=0;i<8;++i){
      car.p=(7-i)*.070*a;
      car.stamp=car.moving_stamp=4.+.1*i;
      if(i==7) car.v=-.44*a;
      lane.observe(car,car.stamp+.07);
      if(i!=4) split.observe(car,car.stamp+.07);
    }
    const V2 p=3.19*a+.18*b,v=-2.95*a;
    const auto stops=[&](const RecentLane& l,const V2& u){
      return l.entering(car,p,v,u,car.stamp+.07,.016);
    };
    EXPECT_TRUE(stops(lane,v));
    EXPECT_FALSE(stops(lane,-v));
    EXPECT_FALSE(stops(lane,b));
    EXPECT_FALSE(stops(split,v));
    EXPECT_FALSE(lane.entering(car,p,v,v,car.stamp+.22,.016));
    EXPECT_FALSE(lane.entering(car,p+1.23*b,v,v,car.stamp+.07,.016));
    EXPECT_FALSE(lane.entering(car,1.52*a,V2::Zero(),.50*a,car.stamp+.07,.016));
    car.v=-.76*a;
    EXPECT_FALSE(stops(lane,v));
    car.v.setZero();
    car.stamp+=.20;
    EXPECT_TRUE(stops(lane,v));
    car.stamp+=.75;
    EXPECT_FALSE(stops(lane,v));
  }
}

TEST(RecentLane, KeepBrakingRoomBeforeAMergeWithAStillRecedingCar){
  for(double yaw:{.23,1.32,-2.47}) for(double side:{-1.,1.}){
    const V2 a(std::cos(yaw),std::sin(yaw)),b=side*normal(a);
    const V2 p=3.25*a+.72*b,v=-2.35*a-1.55*b;
    Track car{7,11,V2::Zero(),-.95*a,.46,0.,0.};
    RecentLane lane,broken;
    for(int i=0;i<6;++i){
      car.p=(5-i)*.095*a;
      car.stamp=car.moving_stamp=2.+.10*i;
      lane.observe(car,car.stamp+.08);
      if(i!=2) broken.observe(car,car.stamp+.08);
    }
    const double t=car.stamp+.08;
    EXPECT_TRUE(lane.entering(car,p,v,v,t,.016));
    EXPECT_FALSE(broken.entering(car,p,v,v,t,.016));
    EXPECT_FALSE(lane.entering(car,p,.6*v,v,t,.016));
    EXPECT_FALSE(lane.entering(car,p,v,-a+b,t,.016));
    EXPECT_FALSE(lane.entering(car,p,v,-2.8*a,t,.016));
    EXPECT_FALSE(lane.entering(car,p,v,v,t+.16,.016));
    car.v+=.30*b;
    EXPECT_FALSE(lane.entering(car,p,v,v,t,.016));
    car.v=.90*a;
    EXPECT_FALSE(lane.entering(car,p,v,v,t,.016));
  }
}

TEST(RecentLane, AReappearingCornerDoesNotResolveAReverseCrossing){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 lane=sign*V2::Unit(k),drive=V2::Unit(1-k);
    const V2 p=-.81*drive-.84*lane;
    RecentLane history;
    Track car{10,110,V2::Zero(),.76*lane,.47,1.,0.};
    for(int i=0;i<=10;++i){
      car.stamp=car.moving_stamp=1.+.10*i;
      car.p=.076*i*lane;
      history.observe(car,car.stamp+.05);
    }
    car.p+=.13*drive+.08*lane;car.v.setZero();car.radius=.33;
    auto guard=[&](double age,const V2& step){
      car.stamp=2.+age-.06;
      return history.blindApproach(p,V2::Zero(),step,{car},2.+age,.016);
    };
    const V2 step=drive+.30*lane;
    ASSERT_TRUE(guard(2.03,step));
    EXPECT_TRUE(guard(2.26,step));
    EXPECT_FALSE(guard(2.26,-step));
    EXPECT_FALSE(guard(2.48,step));
    EXPECT_FALSE(history.blindApproach(p,V2::Zero(),step,{},4.26,.016));
    car.v=-.68*lane;EXPECT_FALSE(guard(2.02,step));
    car.v.setZero();car.quiet=6;car.box.observations=4;
    EXPECT_FALSE(guard(2.02,step));
    car.quiet=0;car.unseen=true;EXPECT_FALSE(guard(2.26,step));
    car.unseen=false;car.p+=2.*drive;EXPECT_FALSE(guard(2.26,step));
  }
}

TEST(RecentLane, LookAheadOfAContinuousTrailLostWhileBackingAway){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    const V2 axis=sign*V2::Unit(k),n=side*V2::Unit(1-k);
    const V2 p=1.41*axis+.92*n,cmd=-.22*axis-.74*n,v=-.26*axis+.12*n;
    RecentLane lane,corner,missing;
    Track car{2,25,V2::Zero(),.96*axis,.46,1.,.1};
    for(int j=0;j<=6;++j){
      car.stamp=car.moving_stamp=1.+.10*j;
      car.p=.096*(j-6)*axis;
      lane.observe(car,car.stamp+.06);
      if(j!=4) missing.observe(car,car.stamp+.06);
      if(j==3) car.p+=.10*n;
      corner.observe(car,car.stamp+.06);
    }
    bool ahead=false;
    const auto check=[&](const RecentLane& l,const V2& pos,const V2& u,double age,
                         const std::vector<Track>& others=std::vector<Track>{}){
      return l.blindApproach(pos,v,u,others,1.60+age,.016,&ahead);
    };
    auto look=check(lane,p,cmd,1.39);
    ASSERT_TRUE(look && ahead);
    EXPECT_GT(look->dot(axis),1.1);
    EXPECT_NEAR(look->dot(n),0.,1.e-6);
    EXPECT_FALSE(check(lane,p,-cmd,1.39));
    EXPECT_FALSE(check(lane,p,axis,1.39));
    EXPECT_FALSE(check(lane,p-.43*n,cmd,1.39));
    EXPECT_FALSE(check(lane,p,cmd,.4));
    EXPECT_FALSE(check(lane,p,cmd,2.16));
    EXPECT_FALSE(check(corner,p,cmd,1.39));
    EXPECT_FALSE(check(missing,p,cmd,1.39));
    car.p=1.33*axis;car.stamp=2.91;
    EXPECT_FALSE(check(lane,p,cmd,1.39,{car}));
    EXPECT_FALSE(ahead);
    car.unseen=true;
    EXPECT_TRUE(check(lane,p,cmd,1.39,{car}));
  }
}

TEST(RecentLane, ANewMatchingScanCanRecoverOnlyTheOriginalBrakeTrail){
  for(double sign:{-1.,1.}){
    const V2 u(0.,sign),out(-sign,0.);
    RecentLane old;
    Track car{1,10,V2::Zero(),.90*u,.47,2.,1.};
    for(int i=0;i<7;++i){
      car.p=(i-6)*.09*u;
      car.moving_stamp=car.stamp=1.40+.10*i;
      old.observe(car,car.stamp+.13);
    }
    const double stamp=car.stamp;
    const auto saved=old.suspend(2.31,stamp);
    ASSERT_TRUE(saved);
    EXPECT_FALSE(old.suspend(2.44,stamp));
    EXPECT_FALSE(old.suspend(2.31,stamp-.01));
    EXPECT_FALSE(old.suspend(2.11,stamp));
    car.stamp=car.moving_stamp=2.20;car.p=.18*u;
    const V2 p=1.02*out-.20*u,step=-.85*out;
    auto veto=[&](const RecentLane& a,double t){
      return bool(a.blindApproach(p,V2::Zero(),step,{},t,.016));
    };
    RecentLane blank;
    EXPECT_FALSE(veto(blank,3.58));
    EXPECT_FALSE(blank.restore({}, {car},2.33));
    EXPECT_FALSE(blank.restore(*saved,{},2.33));
    EXPECT_FALSE(blank.restore(*saved,{car},2.30));
    EXPECT_FALSE(blank.restore(*saved,{car},2.42));
    for(int mode=0;mode<9;++mode){
      auto other=car;
      if(mode==0) other.id=2;
      if(mode==1) other.unseen=true;
      if(mode==2) other.split_axis=0;
      if(mode==3) other.v=-car.v;
      if(mode==4) other.p+=.10*out;
      if(mode==5) other.moving_stamp=stamp;
      if(mode==6) other.stamp=other.moving_stamp=stamp;
      if(mode==7) other.stamp=other.moving_stamp=2.29;
      if(mode==8) other.p[0]=NAN;
      EXPECT_FALSE(blank.restore(*saved,{other},2.33))<<mode;
      EXPECT_FALSE(veto(blank,3.58));
    }
    ASSERT_TRUE(blank.restore(*saved,{car},2.33));
    blank.observe(car,2.33);
    EXPECT_TRUE(veto(blank,3.58));
    EXPECT_FALSE(veto(blank,2.20+Track::return_time+.01));
    EXPECT_FALSE(blank.blindApproach(p,V2::Zero(),-step,{},3.58,.016));
    EXPECT_TRUE(blank.escapeSide(p,2.33).isZero());
  }
}

TEST(RecentLane, CheckBothEndsOfAPassingSideWhenTheCentroidIsLost){
  for(int k:{0,1}) for(double direction:{-1.,1.}) for(double side:{-1.,1.}){
    const int n=1-k;
    const V2 axis=direction*V2::Unit(k),out=side*V2::Unit(n);
    const auto history=[&](int variant){
      RecentLane lane;
      for(int i=0;i<=2;++i){
        Track car{7,10+i,.078*(i-2)*axis,.65*axis,.40,4.+.1*i,3.};
        const V2 span=.24*V2::Unit(k)+.05*V2::Unit(n);
        car.strip={car.p-span,car.p+span,110};
        if(i==1){
          if(variant==1) car.strip.high[k]-=.08;
          if(variant==2) car.strip.low[n]-=.06;
          if(variant==3) car.split_axis=k;
          if(variant==4) car.strip.observations=30;
          if(variant==5) car.stamp=4.19;
          if(variant==6) car.v.setZero();
          if(variant==7) car.id=9;
        }
        lane.observe(car,car.stamp+.08);
        lane.observe(car,car.stamp+.09);
      }
      return lane;
    };
    const V2 p=.82*out+.66*axis,u=-.85*out;
    const auto lane=history(0);
    Track corner{7,20,.30*axis,V2::Zero(),.31,4.48,3.};
    corner.strip={-.08*V2::Ones(),.08*V2::Ones(),37};
    bool ahead=false;
    const auto look=lane.blindApproach(p,V2::Zero(),u,{corner},4.58,.016,&ahead);
    ASSERT_TRUE(look && ahead);
    EXPECT_GT(look->dot(axis),.24);
    EXPECT_NEAR(look->dot(out),.05,1.e-9);
    EXPECT_TRUE(lane.blindApproach(p,V2::Zero(),u,{},5.15,.016));
    EXPECT_FALSE(lane.blindApproach(p,V2::Zero(),u,{},4.30,.016));
    EXPECT_FALSE(lane.blindApproach(p,V2::Zero(),u,{},5.80,.016));
    EXPECT_FALSE(lane.blindApproach(p,V2::Zero(),-u,{},4.58,.016));
    EXPECT_FALSE(lane.blindApproach(p,V2::Zero(),axis,{},4.58,.016));
    EXPECT_FALSE(lane.blindApproach(p-.53*out,V2::Zero(),u,{},4.58,.016));
    EXPECT_FALSE(lane.blindApproach(p+2.5*axis,V2::Zero(),u,{},4.58,.016));
    corner.strip={V2::Constant(-.26),V2::Constant(.26),400};
    EXPECT_FALSE(lane.blindApproach(p,V2::Zero(),u,{corner},4.58,.016));
    for(int i=1;i<=7;++i)
      EXPECT_FALSE(history(i).blindApproach(p,V2::Zero(),u,{},4.58,.016))<<i;
  }
}

TEST(RecentLane, RecheckAHiddenCrossingEvenAfterTheTrackerExpires){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),u=V2::Unit(1-k),p=-1.18*u;
    RecentLane lane;
    Track car{9,18,V2::Zero(),.80*axis,.46,2.,1.};
    const auto seen=[&](const V2& q,const V2& cmd,double t,
                        const std::vector<Track>& cars=std::vector<Track>{}){
      return lane.blindApproach(q,V2::Zero(),cmd,cars,t,.016);
    };
    for(int i=0;i<=10;++i){
      car.stamp=car.moving_stamp=2.+.10*i;car.p=.08*(i-4)*axis;
      for(int j=0;j<5;++j) lane.observe(car,car.stamp+.02*j);
      if(i<=4){EXPECT_FALSE(seen(p,u,3.5));}
    }
    const auto target=seen(p,u,4.47);
    ASSERT_TRUE(target);
    EXPECT_NEAR(target->dot(u),0.,1.e-6);
    EXPECT_LT(target->norm(),.34);
    EXPECT_FALSE(seen(p,u,3.18));
    EXPECT_FALSE(seen(p,u,5.16));
    EXPECT_FALSE(seen(p,-u,4.47));
    EXPECT_FALSE(seen(p,axis,4.47));
    EXPECT_FALSE(seen(.66*p,u,4.47));
    EXPECT_FALSE(seen(2.*p,u,4.47));
    car.stamp=4.36;
    EXPECT_FALSE(seen(p,u,4.47,{car}));
    car.unseen=true;EXPECT_TRUE(seen(p,u,4.47,{car}));
    car.unseen=false;++car.id;EXPECT_TRUE(seen(p,u,4.47,{car}));
  }
}

TEST(CrossingQueue, AParallelWaitCannotApproachAnUnseenReservationOrCrossTheLane){
  for(double yaw:{0.,1.85,-2.82}) for(double sign:{-1.,1.}){
    const V2 p(.12,-1.),lane(std::cos(yaw),std::sin(yaw)),n=sign*normal(lane);
    const V2 goal=p+.91*lane-.30*n;
    Track car{12,35,p+.83*lane-1.15*n,-.57*lane,.46,5.93,1.};
    car.moving_stamp=car.stamp;car.inbound=car.v;car.strip.observations=800;
    Track old{13,24,p-4.03*lane+.66*n,V2::Zero(),.46,3.9,1.};
    old.unseen=true;
    const std::vector<Track> tracks{car,old};
    const auto pick=[&](const auto& objects,const V2& v=V2::Zero()){
      return CrossingQueue::parallelWait(p,v,goal,objects,6.);
    };
    const auto step=pick(tracks);
    ASSERT_TRUE(step);EXPECT_FALSE(step->across);
    EXPECT_TRUE((step->end-p).isApprox(.48*lane));
    EXPECT_GT((step->end-old.p).norm(),(p-old.p).norm());
    EXPECT_NEAR((step->end-car.p).dot(n),1.15,1.e-8);
    EXPECT_FALSE(pick(tracks,-.60*n));
    for(int mode=0;mode<12;++mode){
      auto q=tracks;
      if(mode==0) q[1].p=p+3.95*lane;
      if(mode==1) q[1].p=p-2.0*lane;
      if(mode==2) q[0].stamp-=.25;
      if(mode==3) q[0].brake_hint=.21*n;
      if(mode==4) q[0].p+=.14*n;
      if(mode==5) q[0].moving_stamp=3.7;
      if(mode==6) q[0].strip.observations=20;
      if(mode==7) q[0].split_axis=1;
      if(mode==8) q[0].v+=.22*n;
      if(mode==9) q[0].unseen=true;
      if(mode==10) q[1].radius=NAN;
      if(mode==11) q.pop_back();
      EXPECT_FALSE(pick(q))<<mode;
    }
    const auto reverse=pick(std::vector<Track>{old,car});
    ASSERT_TRUE(reverse);EXPECT_TRUE(reverse->end.isApprox(step->end));
  }
}

TEST(CrossingQueue, SlideOnlyOutsideTheWholeRemainingReverseSweep){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 n=sign*V2::Unit(k),u=normal(n);
    const V2 p=1.18*n-.27*u,goal=.81*n;
    Track car{3,41,V2::Zero(),V2::Zero(),.46,5.,1.};
    car.quiet=5;car.inbound=.42*(u-.07*n);car.moving_stamp=3.74;
    car.face.axis=k;car.face.sign=sign;car.face.limit=.24;
    car.face.frames=6;car.face.last=5.;car.strip.observations=1150;
    const auto slide=CrossingQueue::alongFace(p,V2::Zero(),goal,car,5.05);
    ASSERT_TRUE(slide);
    EXPECT_FALSE(slide->across);
    EXPECT_NEAR(slide->end.dot(u),0.,1.e-7);
    EXPECT_LT((slide->end-goal).norm(),(p-goal).norm());
    const V2 far=car.remainingReturn(5.05)*car.returnSweep(5.05).normalized();
    for(int i=0;i<=10;++i) for(int j=0;j<=10;++j)
      EXPECT_GE((p+.10*i*(slide->end-p)-.10*j*far).norm(),kRadius+car.radius+.20-1.e-8);
    for(int mode=0;mode<12;++mode){
      auto o=car;V2 at=p,v=V2::Zero(),aim=goal;double t=5.05;
      if(mode==0) o.face.frames=5;
      if(mode==1) o.face.last-=.10;
      if(mode==2) o.inbound=.55*n;
      if(mode==3) o.moving_stamp=2.8;
      if(mode==4) o.unseen=true;
      if(mode==5) o.brake_hint=.16*u;
      if(mode==6) o.departing=1;
      if(mode==7) o.split_axis=k;
      if(mode==8) at-=.16*n;
      if(mode==9) aim=-goal;
      if(mode==10) v=-.65*n;
      if(mode==11) t+=.12;
      EXPECT_FALSE(CrossingQueue::alongFace(at,v,aim,o,t))<<mode;
    }
  }
}

TEST(CrossingQueue, OnlyRepeatedFullStationaryNearEdgesBoundOneSide){
  for(int n:{0,1}) for(int sign:{-1,1}){
    const V2 out=sign*V2::Unit(n),across=V2::Unit(1-n);
    Track car{4,20,V2::Zero(),V2::Zero(),.46,2.,1.};
    const V2 p=1.15*out,goal=.84*out;
    const V2 centre=.19*out,half=.05*out.cwiseAbs()+.30*across;
    car.quiet=5;
    car.strip={centre-half,centre+half,570};
    StoppedEdge history;
    auto read=[&](const Track& o){return history.observe(o,p,goal,o.stamp+.06);};
    for(int i=0;i<5;++i){
      car.stamp=2.+.10*i;
      for(int j=0;j<5;++j) EXPECT_FALSE(read(car));
    }
    car.stamp=2.5;
    auto face=read(car);
    ASSERT_TRUE(face);
    EXPECT_EQ(face->axis,n);
    EXPECT_EQ(face->sign,sign);
    EXPECT_NEAR(face->limit,.24,1.e-8);
    auto clipped=car;clipped.face=*face;
    EXPECT_FALSE(clipped.shapeKnown());
    EXPECT_GT(clipped.separation(goal,2.57),kRadius+.080);
    EXPECT_NEAR(clipped.separation(-goal,2.57),goal.norm()-car.radius,1.e-8);
    EXPECT_EQ(clipped.separation(.6*across,2.57),car.separation(.6*across,2.57));
    EXPECT_FALSE(history.observe(car,p,goal,2.67));
    for(int i=0;i<10;++i){
      StoppedEdge q;
      for(int j=0;j<6;++j){
        car.stamp=2.+j*.10;
        q.observe(car,p,goal,car.stamp+.02);
      }
      auto changed=car;changed.stamp+=.1;
      switch(i){
        case 0: ++changed.id;break;
        case 1: changed.strip.low+=.08*across;break;
        case 2: changed.strip.observations=18;break;
        case 3: changed.strip.low+=.03*out;changed.strip.high+=.03*out;break;
        case 4: changed.split_axis=n;break;
        case 5: changed.stamp+=.12;break;
        case 6: changed.departing=1;break;
        case 7: changed.brake_hint=.3*out;break;
        case 8: changed.unseen=true;break;
        case 9: changed.v=.26*across;break;
      }
      EXPECT_FALSE(q.observe(changed,p,goal,changed.stamp+.05));
    }
  }
}

TEST(CrossingQueue, LongStationarySideNeedsSixIndependentOverlappingDenseScans){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 out=sign*V2::Unit(k),side=V2::Unit(1-k);
    const V2 p=out,goal=.84*out;
    Track car{4,30,V2::Zero(),V2::Zero(),.46,3.,.1};
    car.quiet=6;car.moving_stamp=1.60;
    for(int variant=0;variant<11;++variant){
      StoppedEdge history;
      auto a=car;
      if(variant==1) a.moving_stamp=2.1;
      for(int i=0;i<=10;++i){
        a.stamp=3.+i*.10;
        const double d=.004*i;
        const V2 centre=(.19+(i==3?.011:0.))*out+d*side;
        const V2 half=.05*out.cwiseAbs()+.30*side;
        a.strip={centre-half,centre+half,1200};
        if(variant==2 && i==8) a.strip.observations=420;
        if(variant==3 && i==8) a.strip.high-=.03*side;
        if(variant==4 && i==10) a.strip.low+=.03*out,a.strip.high+=.03*out;
        if(variant==5 && i==10) a.strip.low+=.045*side,a.strip.high+=.045*side;
        if(variant==6 && i==10) a.brake_hint=.32*out;
        if(variant==7 && i==10) a.stamp+=.08;
        if(variant==8 && i==10) a.id+=1;
        if(variant==9 && i==10) a.split_axis=k;
        const V2 aim=variant==10?V2(goal+.222*side):goal;
        auto read=[&]{return history.observe(a,p,aim,a.stamp+.04);};
        const auto edge=read();
        if(i==10){
          EXPECT_EQ(bool(edge),variant==0)<<variant;
          EXPECT_EQ(bool(read()),variant==0)<<variant;
          if(edge){
            EXPECT_NEAR(edge->limit,.251,1.e-9); // original nearest return
            EXPECT_EQ(edge->frames,11);
          }
        }
      }
    }
  }
}

TEST(CrossingQueue, CanWatchTheExitWhenAnotherVehicleIsVisibleButRemote){
  const V2 goal(0.,-.88),p(-.80,-1.18);
  for(int order:{0,1}){
    std::vector<Track> tracks(2,Track{4,57,V2(.2,0.),V2(-.70,0.),.46,6.,1.});
    auto& far=tracks[1-order];
    far.id=6;far.p={-5.0,-3.2};far.stamp=5.1;far.v.setZero();
    auto aim=[&]{return CrossingQueue::watchTarget(tracks,p,goal,6.06);};
    EXPECT_FALSE(CrossingQueue::conflict(tracks,p,goal,6.06));
    EXPECT_EQ(aim(),&tracks[order]);
    far.p={-1.2,-1.8};
    EXPECT_FALSE(aim());
    far.p={-5.,-3.2};far.v=V2(2.6,1.);
    EXPECT_FALSE(aim());
    far.v.setZero();tracks[order].stamp=5.62;
    EXPECT_FALSE(aim());
  }
}

TEST(CrossingQueue, AimTowardsTheActualExitWithoutForgettingTheNeighbour){
  const V2 p(1.,-2.);
  for(int axis:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    const V2 f=sign*V2::Unit(axis),l=side*V2::Unit(1-axis);
    Track car{8,38,p+.64*f+1.15*l,V2::Zero(),.46,4.92,1.};
    const auto aim=[&]{return CrossingQueue::departureView(p,.6*f,car,5.);};
    const auto view=aim();
    ASSERT_TRUE(view);
    const V2 direction=(*view-p).normalized();
    EXPECT_GT(direction.dot(f),.975);
    EXPECT_GT(direction.dot(l),.08);
    EXPECT_GT(direction.dot((car.p-p).normalized()),.60);
    EXPECT_FALSE(CrossingQueue::departureView(p,V2::Zero(),car,5.));
    EXPECT_FALSE(CrossingQueue::departureView(p,-f,car,5.));
    car.stamp=4.74; EXPECT_FALSE(aim());
    car.stamp=4.92;car.unseen=true; EXPECT_FALSE(aim());
    car.unseen=false;car.split_axis=0; EXPECT_FALSE(aim());
    car.split_axis=-1;car.p=p+l; EXPECT_FALSE(aim());
    car.p=p+.5*f; EXPECT_FALSE(aim());
  }
}

TEST(CrossingQueue, ShareADirectPivotViewOnlyWithTheSameFreshParkedFace){
  for(double sign:{-1.,1.}){
    V2 p(-1.,2.),f(sign,0.),side(0.,1.);
    Track car{8,38,p+.90*f+1.15*side,V2::Zero(),.46,4.92,1.};
    car.quiet=12;
    car.box={car.p-V2(.30,.25),car.p+V2(.30,.25),7};
    ParkedApproach face{8,1,-1,p+1.1*f};
    const auto aim=[&]{return CrossingQueue::departureView(p,.56*f,car,5.,&face);};
    ASSERT_TRUE(aim());
    EXPECT_GT((*aim()-p).normalized().dot(f),.97);
    face.id=9;EXPECT_FALSE(aim());
    face.id=8;face.pivot=p+.21*f;EXPECT_FALSE(aim());
    face.pivot=p+side;EXPECT_FALSE(aim());
    face.pivot=p+f;car.stamp=4.76;EXPECT_FALSE(aim());
    car.stamp=4.92;car.departing=true;EXPECT_FALSE(aim());
    car.departing=false;car.brake_hint=.24*side;EXPECT_FALSE(aim());
    car.brake_hint.setZero();car.quiet=0;EXPECT_FALSE(aim());
  }
}

TEST(CrossingQueue, ShareALookWithAnOldDistantBearingButNeverCertifyIt){
  for(double sign:{-1.,1.}){
    const V2 p=V2::Zero(),goal(0.,.29);
    Track car{8,38,V2(0.,1.14),V2::Zero(),.46,4.92,1.};
    car.quiet=6;
    Track old{9,18,4.7*V2(sign*.80,-.60),V2::Zero(),.46,2.50,1.};
    old.unseen=true;
    std::vector<Track> cars{car,old};
    const auto view=[&]{return CrossingQueue::sharedView(cars,p,cars[0],5.);};
    EXPECT_FALSE(CrossingQueue::watchTarget(cars,p,goal,5.));
    const auto aim=view();
    ASSERT_TRUE(aim);
    EXPECT_GT(aim->normalized().dot(car.p.normalized()),.4);
    EXPECT_GT(aim->normalized().dot(old.p.normalized()),.4);
    EXPECT_FALSE(CrossingQueue::watchTarget(cars,p,goal,5.));
    cars[1].stamp=4.7;
    EXPECT_FALSE(view());
    cars[1]=old;cars[1].unseen=false;
    EXPECT_FALSE(view());
    cars[1]=old;cars[1].p*=.43;
    EXPECT_FALSE(view());
    cars[1]=old;cars[1].p=-4.*V2::UnitY();
    EXPECT_FALSE(view());
    cars[1]=old;cars[0].v=V2(.12,0.);
    EXPECT_FALSE(view());
    cars[0]=car;cars[0].stamp=4.6;
    EXPECT_FALSE(view());
  }
}

TEST(CrossingQueue, KeepTheStoppedFaceDuringAnOverlappingDistantLook){
  const V2 p(-1.,1.);
  for(double yaw:{0.,1.6,-2.9}) for(double sign:{-1.,1.}){
    const V2 face(std::cos(yaw),std::sin(yaw));
    const auto ray=[&](double angle){return Eigen::Rotation2Dd(sign*angle)*face;};
    Track car{8,38,p+1.14*face,V2::Zero(),.46,4.92,1.};
    car.quiet=6;
    Track old{9,18,p+5.2*ray(2.22),V2::Zero(),.46,2.20,1.};
    old.unseen=true;
    Track other=old;other.id=10;other.p=p+5.4*ray(2.90);
    std::vector<Track> cars{car,old,other};
    const auto aim=[&]{return CrossingQueue::sharedView(cars,p,cars[0],5.);};
    const auto view=aim();
    ASSERT_TRUE(view);
    EXPECT_TRUE((*view-p).normalized().isApprox(ray(2.85/2.)));
    EXPECT_FALSE(CrossingQueue::watchTarget(cars,p,p+.29*face,5.));
    std::swap(cars[1],cars[2]);
    ASSERT_TRUE(aim());EXPECT_TRUE(aim()->isApprox(*view));
    cars[2].p=p+5.2*ray(-2.22);EXPECT_FALSE(aim());
    cars[2]=old;cars[1].p=p+5.4*ray(3.04);EXPECT_FALSE(aim());
    cars[1]=other;cars[2].p=p+2.4*ray(2.22);EXPECT_FALSE(aim());
    cars[2]=old;cars[1].unseen=false;EXPECT_FALSE(aim());
    cars[1]=other;cars.pop_back();EXPECT_FALSE(aim());
  }
}

TEST(CrossingQueue, TwoReturnsMayShareAViewButNeverBecomeOneConflict){
  const V2 p(.4,-.7);
  for(double yaw:{0.,-1.8,2.9}) for(double sign:{1.,-1.}){
    const V2 f(std::cos(yaw),std::sin(yaw)),l=sign*normal(f),goal=p+.92*f;
    Track first{9,14,p+.94*f+1.08*l,-.61*f,.45,5.92,1.};
    Track previous{4,86,p+2.21*f+1.21*l,V2::Zero(),.64,4.63,1.};
    previous.unseen=true;
    std::vector<Track> cars{first,previous};
    const auto view=[&]{return CrossingQueue::groupView(cars,p,goal,6.);};
    auto aim=view();
    ASSERT_TRUE(aim);
    EXPECT_GT((*aim-p).dot(f),.88);
    for(const auto& o:cars) EXPECT_GT((*aim-p).dot((o.p-p).normalized()),.88);
    std::reverse(cars.begin(),cars.end());
    ASSERT_TRUE(view());
    EXPECT_NEAR((*aim-*view()).norm(),0.,1.e-8);
    EXPECT_FALSE(CrossingQueue::watchTarget(cars,p,goal,6.));
    EXPECT_FALSE(CrossingQueue::conflict(cars,p,goal,6.));
    cars[1].stamp=5.65;EXPECT_FALSE(view());
    cars[1]=first;cars[1].unseen=true;EXPECT_FALSE(view());
    cars[1]=first;cars[0].p=p-1.95*f;EXPECT_FALSE(view());
    cars[0].p=p+.82*f;EXPECT_FALSE(view());
    cars[0]=previous;cars[0].stamp=6.01;EXPECT_FALSE(view());
    cars[0]=previous;cars[0].v.x()=NAN;EXPECT_FALSE(view());
    cars[0]=previous;cars[0].p=p+5.9*f;EXPECT_FALSE(view());
  }
}

TEST(CrossingQueue, KeepTheClosingVehicleInViewDuringAStoppedSurveyOfAFarBearing){
  for(double yaw:{0.,1.85,-2.82}) for(double sign:{-1.,1.}){
    const V2 p(.40,-2.),f(std::cos(yaw),std::sin(yaw));
    const auto ray=[&](double a){return Eigen::Rotation2Dd(sign*a)*f;};
    const V2 goal=p+1.12*ray(-.48);
    Track car{10,25,p+1.43*f,-.36*ray(-.68),.46,4.93,2.};
    Track old{11,19,p+4.4*ray(2.76),V2::Zero(),.46,3.02,1.};
    old.quiet=5;
    std::vector<Track> scene{car,old};
    const auto aim=CrossingQueue::groupView(scene,p,goal,5.);
    ASSERT_TRUE(aim);
    EXPECT_TRUE((*aim-p).isApprox(ray(1.38)));
    EXPECT_FALSE(CrossingQueue::watchTarget(scene,p,goal,5.));
    EXPECT_FALSE(CrossingQueue::brakingView(scene,p,goal-p,5.));
    for(int mode=0;mode<9;++mode){
      auto q=scene;
      if(mode==0) q[1].quiet=0;
      if(mode==1) q[1].p=p+4.4*ray(2.92);
      if(mode==2) q[0].stamp-=.2;
      if(mode==3) q[0].v=.95*ray(-1.5);
      if(mode==4) q[1].p=p+2.*ray(2.7);
      if(mode==5) q[1].stamp=4.1;
      if(mode==6) q[1].departing=1;
      if(mode==7) q.push_back(Track{12,14,p+1.33*ray(.5),V2::Zero(),.39,4.9,1.});
      if(mode==8) q[1].v.x()=NAN;
      EXPECT_FALSE(CrossingQueue::groupView(q,p,goal,5.))<<mode;
    }
    std::reverse(scene.begin(),scene.end());
    scene[0].unseen=true;
    const auto repeat=CrossingQueue::groupView(scene,p,goal,5.);
    ASSERT_TRUE(repeat);EXPECT_TRUE(repeat->isApprox(*aim));
  }
}

TEST(CrossingQueue, KeepTheDetourAndTheActualCarVisibleOnlyOnTheApproach){
  for(double yaw:{0.,-1.8,2.9}) for(double sign:{1.,-1.}){
    const V2 p(.4,-.7),f(std::cos(yaw),std::sin(yaw)),l=sign*normal(f);
    ReversingLane lane{p+4.2*f-.8*l,p+4.2*f+.65*l,2.1};
    Track car{14,60,p+4.2*f+.55*l,.73*l,.45,3.,1.};
    const V2 command=2.1*f-2.08*l;
    const auto view=[&](){return CrossingQueue::detourView(lane,car,p,command,3.06);};
    const auto aim=view();
    ASSERT_TRUE(aim);
    const V2 sight=(*aim-p).normalized();
    EXPECT_GT(sight.dot(command.normalized()),.88);
    EXPECT_GT(sight.dot((car.position(3.06)-p).normalized()),.88);
    EXPECT_FALSE(CrossingQueue::detourView(lane,car,p,-command,3.06));
    car.stamp=2.86;EXPECT_FALSE(view());
    car.stamp=3.;car.unseen=true;EXPECT_FALSE(view());
    car.unseen=false;car.p-=.36*f;EXPECT_FALSE(view());
    car.p+=.36*f;lane.stamp=.8;EXPECT_FALSE(view());
  }
}

TEST(CrossingQueue, ABrakeDoesNotLoseTheFreshReturnBesideAnOlderOne){
  for(double yaw:{0.,-1.8,2.9}) for(double sign:{1.,-1.}){
    const V2 p(.4,-.7),f(std::cos(yaw),std::sin(yaw)),l=sign*normal(f);
    const V2 command=.64*f-.48*l;
    Track old{15,6,p+2.17*f+.24*l,V2::Zero(),.33,4.79,1.};
    Track fresh{16,10,p+2.36*f+1.06*l,.48*l,.46,5.89,1.};
    std::vector<Track> cars{old,fresh};
    const auto view=[&](){return CrossingQueue::brakingView(cars,p,command,6.);};
    const auto aim=view();
    ASSERT_TRUE(aim);
    EXPECT_GT((*aim-p).dot(command.normalized()),.84);
    for(const auto& o:cars) EXPECT_GT((*aim-p).dot((o.p-p).normalized()),.84);
    EXPECT_FALSE(CrossingQueue::conflict(cars,p,p+command,6.));
    EXPECT_FALSE(CrossingQueue::brakingView(cars,p,-command,6.));
    cars[1].stamp=5.72;EXPECT_FALSE(view());
    cars[1]=fresh;cars[1].unseen=true;EXPECT_FALSE(view());
    cars[1]=fresh;cars[1].split_axis=1;EXPECT_FALSE(view());
    cars[1]=fresh;cars[0].p=p-1.9*f;EXPECT_FALSE(view());
    cars.erase(cars.begin());EXPECT_FALSE(view());
  }
}

TEST(CrossingQueue, DistantCarsCanStayInTheScanWithoutAbandoningTheLane){
  const Track crossing{7,24,V2(0.,.86),V2(.7,0.),.46,2.,.1};
  const V2 p(.38,1.12),end(-.94,-1.2);
  for(int order:{0,1}){
    std::vector<Track> tracks(2,crossing);
    auto& other=tracks[1-order];
    auto seen=[&](){return CrossingQueue::conflict(tracks,p,end,2.05);};
    EXPECT_FALSE(seen());
    other.id=12;other.p={-5.,-3.};
    EXPECT_EQ(seen(),&tracks[order]);
    other.v={2.85,1.4};
    EXPECT_FALSE(seen());
    other.v.setZero();other.stamp=1.12;
    EXPECT_FALSE(seen());
    other.stamp=2.;other.p=end+V2(0.,-3.25);
    EXPECT_FALSE(seen());
    other.p={4.2,0.};
    EXPECT_EQ(seen(),&tracks[order]);
    other.inbound.setConstant(NAN);
    EXPECT_FALSE(seen());
  }
}

TEST(ReversalHistory, OnlyAnObservedReversalCanBiasARouteAcrossTheLane){
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 axis=sign*V2::Unit(k),n=V2::Unit(1-k);
    ReversalHistory q;
    Track car{7,52,V2::Zero(),V2::Zero(),.46,1.,.1};
    for(int i=0;i<=25;++i){
      car.stamp=car.moving_stamp=1.+i*.1;
      car.p=(.072*std::abs(18-i)-.6)*axis;
      car.inbound=car.v=(i<18?-.72:.72)*axis;
      q.observe(car,car.stamp+.04);
      if(i<=21){EXPECT_FALSE(q.lane(car.stamp+.04));}
    }
    const auto lane=q.lane(3.55);
    ASSERT_TRUE(lane);
    EXPECT_NEAR((lane->a-lane->b).norm(),1.296,1e-6);
    EXPECT_TRUE(lane->separates(-3.*n,2.*n,3.55));
    EXPECT_TRUE(lane->separates(3.*n,-2.*n,3.55));
    EXPECT_FALSE(lane->separates(-3.*n,2.*n,3.45));
    EXPECT_FALSE(lane->separates(-3.*n,2.*n,3.55+Track::return_time));
    EXPECT_FALSE(lane->separates(1.*n,2.*n,3.55));
    EXPECT_FALSE(lane->separates(-3.*n,.8*n,3.55));
    EXPECT_FALSE(lane->separates(-3.*n,2.*n+2.*axis,3.55));
    EXPECT_FALSE(q.lane(3.55+Track::return_time));
  }
}

TEST(ReversalHistory, PriceOnlyTheNewlyObservedSectionAfterTheTurnExpires){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),lateral=normal(axis);
    for(int fault=0;fault<9;++fault){
      ReversalHistory h;
      Track o{5,16,V2::Zero(),V2::Zero(),.46,1.,.1};
      for(int i=0;i<=24;++i){
        o.stamp=o.moving_stamp=1.+.10*i;
        o.p=(.08*std::abs(15-i)-.6)*axis;
        o.v=(i<15?-.8:.8)*axis;
        if(fault!=1) h.observe(o,o.stamp+.05);
      }
      ASSERT_EQ(h.lane(3.45)!=nullptr,fault!=1);
      o.id=8;
      for(int i=0;i<=12;++i){
        o.stamp=o.moving_stamp=4.5+.1*i;
        o.p=(.45-.075*i)*axis+(fault==2?.45:.08)*lateral;
        o.v=-.75*axis;
        if(fault==3 && i==6) o.id=9;
        if(fault==4 && i==5) o.v=-o.v;
        if(fault==5 && i>=4 && i<=9) continue;
        if(fault==6) o.p+=.85*axis;
        if(fault==7) o.p+=.030*i*lateral;
        if(fault==8) o.moving_stamp-=.10;
        h.observe(o,o.stamp+.04);
        if(i<10) EXPECT_FALSE(h.repeatedSection(o.stamp+.04));
      }
      EXPECT_FALSE(h.lane(5.75));
      const auto section=h.repeatedSection(5.75);
      ASSERT_EQ(section.has_value(),fault==0)<<fault;
      if(section){
        EXPECT_NEAR((section->a-.45*axis-.08*lateral).norm(),0.,1.e-9);
        EXPECT_NEAR((section->b+.45*axis-.08*lateral).norm(),0.,1.e-9);
        EXPECT_DOUBLE_EQ(section->stamp,o.stamp);
      }
      EXPECT_FALSE(h.repeatedSection(5.65));
      EXPECT_FALSE(h.repeatedSection(6.2));
      EXPECT_FALSE(h.lane(5.78));
    }
  }
}

TEST(ReversalHistory, ASecondCarCanBlockCrossingWithoutErasingTheMeasuredGoalLane){
  const V2 p(-1.85,0.),goal(2.44,0.);
  for(int fault=0;fault<6;++fault){
    ReversalHistory history;
    for(int i=0;i<=24;++i){
      const double t=1.+i*.1;
      Track car{10,13+i,V2(0.,.08*std::abs(15-i)-.6),
                V2(0.,i<15?-.8:.8),.46,t,.1};
      car.moving_stamp=t;
      Track other{19,24,V2(-2.,-1.8),V2::Zero(),.41,t,.2};
      if(fault==1) other.p=V2(.6,-1.);
      if(fault==2 && i>=15) ++car.id;
      if(fault==3 && i>=15) car.unseen=true;
      if(fault==4 && i>=15) car.moving_stamp=t-.1;
      if(fault==5 && i>=15) car.split_axis=0;
      std::vector<Track> tracks{car,other};
      if(i%2) std::reverse(tracks.begin(),tracks.end());
      EXPECT_FALSE(CrossingQueue::conflict(tracks,p,goal,t+.05));
      for(int j=0;j<4;++j) history.observeNearGoal(tracks,goal,t+.02*j);
    }
    const auto* lane=history.lane(3.48);
    ASSERT_EQ(lane!=nullptr,fault==0)<<fault;
    if(lane){
      EXPECT_TRUE(lane->separates(p,goal,3.48));
      EXPECT_FALSE(history.lane(3.41+Track::return_time));
    }
  }
}

TEST(ReversalHistory, NoBridgingIdentitiesOrUsingPredictionsDuringLossOfView){
  for(int fault=0;fault<8;++fault){
    ReversalHistory history;
    for(int i=0;i<=33;++i){
      if(i>=14 && i<=19) continue;
      const double t=1.+.1*i;
      Track car{8,23,V2{0.,.075*std::abs(17-i)},V2{0.,i<17?-.75:.75},.42,t,.1};
      car.moving_stamp=t;
      if(i>17){
        if(fault==1) ++car.id;
        if(fault==2) car.moving_stamp=t-.1;
        if(fault==3) car.unseen=true;
        if(fault==4) car.p.x()=.45;
        if(fault==5) car.v.y()=-.75;
        if(fault==6) car.split_axis=0;
        if(fault==7) car.p.y()=.19;
      }
      for(int n=0;n<4;++n) history.observe(car,t+.02*n);
      if(i<=22){EXPECT_FALSE(history.lane(t+.07));}
    }
    const auto lane=history.lane(4.4);
    ASSERT_EQ(lane!=nullptr,fault==0)<<fault;
    if(lane){
      EXPECT_NEAR((lane->a-lane->b).norm(),1.05,1e-6);
      EXPECT_FALSE(history.lane(4.2));
      EXPECT_FALSE(history.lane(4.31+Track::return_time));
    }
  }
}

TEST(CrossingQueue, RequireAnObservedReturnAVisibleLevelChordAndSpaceToClearTheLane){
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=.34*lane+1.12*n,goal=-.88*n;
    CrossingQueue history;
    Track car{7,52,V2::Zero(),V2::Zero(),.46,1.,.1};
    const auto choose=[&](double t,const V2& from,bool clear){
      return history.choose(from,V2::Zero(),goal,car,t,2.95,.015,[&](const V2&){return clear;});
    };
    for(int i=0;i<=36;++i){
      const double t=1.+i*.1;
      car.p=.072*std::abs(18-i)*lane;
      car.stamp=car.moving_stamp=t;
      car.inbound=car.v=(i<18?-.72:.72)*lane;
      history.observe(car,t+.04);
      if(i<=20){EXPECT_FALSE(choose(t+.04,p,true));}
      if(i==26){
        const V2 from=1.58*lane+1.2*n;
        const auto stage=choose(t+.04,from,true);
        ASSERT_TRUE(stage);
        EXPECT_FALSE(stage->across);
        EXPECT_GT(stage->end.dot(n),1.);
        const V2 sight=(stage->look-from).normalized();
        EXPECT_GT(sight.dot((car.p-from).normalized()),.86);
        EXPECT_GT(sight.dot((stage->end-from).normalized()),.76);
        EXPECT_FALSE(choose(t+.04,from,false));
      }
    }
    EXPECT_FALSE(choose(4.64,p,false));
    EXPECT_FALSE(choose(4.81,p,true));
    EXPECT_FALSE(choose(4.64,.24*lane+.66*n,true));
    const auto exit=choose(4.64,p,true);
    ASSERT_TRUE(exit);
    ASSERT_TRUE(exit->across);
    EXPECT_LT(exit->end.dot(n),-1.);
    EXPECT_LT(exit->end.dot(lane),-.6);
    const auto stage=history.choose(p,-1.23*lane-.21*n,goal,car,4.64,2.95,.015,
                                    [](const V2&){return true;});
    ASSERT_TRUE(stage);
    EXPECT_FALSE(stage->across);
    EXPECT_GT(stage->end.dot(n),1.);
    // Forward momentum along the actual chord is not lateral slip.
    EXPECT_TRUE(CrossingQueue::opening(p,1.05*(exit->end-p).normalized(),
                                        exit->end,lane,car,4.64,2.95,.015));
    const V2 v=V2::Zero();
    car.p=.78*lane;
    EXPECT_FALSE(CrossingQueue::opening(p,v,exit->end,lane,car,4.64,2.95,.015));
    car.p=1.29*lane;car.v*=-1.;
    EXPECT_FALSE(CrossingQueue::opening(p,v,exit->end,lane,car,4.64,2.95,.015));
    history.crossing(exit->end,p,4.64);
    EXPECT_FALSE(choose(4.73,p,false));
    EXPECT_TRUE(choose(4.77,p,true));
    EXPECT_FALSE(choose(4.82,exit->end,true));
    EXPECT_FALSE(choose(6.28,p,true));
  }
}

TEST(CrossingQueue, ShelteringAndClearingDependOnTheMeasuredSideAndCurrentFrame){
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 from=.33*lane+1.15*n,exit=-1.*lane-1.22*n;
    const V2 step=(exit-from).normalized();
    CrossingQueue history;
    Track car{8,39,V2::Zero(),V2::Zero(),.46,1.,.1};
    for(int i=0;i<=36;++i){
      car.stamp=car.moving_stamp=1.+.1*i;
      car.p=.072*std::abs(18-i)*lane;
      car.inbound=car.v=(i<18?-.72:.72)*lane;
      history.observe(car,car.stamp+.05);
    }
    const V2 p=from+1.20*step;
    const auto clear=[&](const Track& o,const V2& v,double t){
      return history.clearing(p,v,2.80*step,o,t,2.95,.015,.020);
    };
    history.shoulder(from);
    EXPECT_TRUE(history.shelter(from,V2::Zero(),car,4.68));
    EXPECT_FALSE(history.shelter(from-.38*n,V2::Zero(),car,4.68));
    EXPECT_FALSE(clear(car,2.55*step,4.67));
    history.crossing(exit,from,4.07);
    EXPECT_FALSE(history.shelter(from,V2::Zero(),car,4.68));
    const auto ok=clear(car,2.55*step,4.67);
    ASSERT_TRUE(ok);
    EXPECT_GT(ok->command.dot(step),2.);
    EXPECT_FALSE(clear(car,V2::Zero(),4.67));
    EXPECT_FALSE(clear(car,2.55*step,4.79));
    auto wrong=car;wrong.id++;
    EXPECT_FALSE(clear(wrong,2.55*step,4.67));
    auto near=car;near.p=.35*lane;
    EXPECT_FALSE(clear(near,2.55*step,4.67));
  }
}

TEST(CrossingQueue, LaunchMayContinueOnlyOnAFullCorroboratingExposure){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 from=.39*lane+1.09*n,exit=-1.*lane-1.22*n;
    const V2 step=(exit-from).normalized();
    CrossingQueue q;
    Track car{8,39,V2::Zero(),V2::Zero(),.46,1.,.1};
    for(int i=0;i<=34;++i){
      car.stamp=car.moving_stamp=1.+.1*i;
      car.p=.072*std::abs(18-i)*lane;
      car.inbound=car.v=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.05);
    }
    q.shoulder(from);
    car.last_step=.072*lane;car.step_dt=.1;
    const V2 p=from+.0764*step;
    car.strip={car.p-V2(.30,.24),car.p+V2(.30,.24),420};
    const auto test=[&](const Track& o,double speed=.76,double t=4.45){
      return q.clearing(p,speed*step,1.56*step,o,t,2.95,.015,.02);
    };
    EXPECT_FALSE(test(car));
    q.crossing(exit,from,4.20);
    EXPECT_TRUE(test(car));
    EXPECT_FALSE(test(car,.0));
    EXPECT_FALSE(test(car,.76,4.54));
    auto other=car;other.last_step.setZero();
    EXPECT_FALSE(test(other));
    other=car;other.strip.observations=65;
    EXPECT_FALSE(test(other));
    other=car;other.v=-.50*lane;
    EXPECT_FALSE(test(other));
    other=car;other.p=.75*lane;
    EXPECT_FALSE(test(other));
    other=car;other.brake_hint=-.20*lane;
    EXPECT_FALSE(test(other));
  }
}

TEST(CrossingQueue, ApproachOnTheOriginalSideCannotStartACrossing){
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=2.18*lane+1.82*n,goal=-.88*n;
    CrossingQueue q;
    Track car{7,30,1.36*lane,-.72*lane,.46,1.,.1};
    for(int i=0;i<=16;++i){
      car.stamp=car.moving_stamp=1.+.10*i;
      car.inbound=car.v;
      car.p=(1.36-.072*i)*lane;
      q.observe(car,car.stamp+.06);
    }
    auto stage=[&](bool open,double age=.06){
      return q.choose(p,V2::Zero(),goal,car,car.stamp+age,2.95,.015,[&](const V2&){return open;});
    };
    EXPECT_FALSE(stage(false));
    EXPECT_FALSE(stage(true,.23));
    auto s=stage(true);
    ASSERT_TRUE(s);
    EXPECT_FALSE(s->across);
    EXPECT_NEAR(s->end.dot(n),1.12,1.e-6);
    auto tight=q.choose(p,V2::Zero(),goal,car,car.stamp+.06,2.95,.015,
                        [&](const V2& z){return z.dot(n)<1.17;});
    ASSERT_TRUE(tight);
    EXPECT_FALSE(tight->across);
    EXPECT_NEAR(tight->end.dot(n),1.12,1.e-6);
    EXPECT_LT(s->end.dot(lane),.8);
    q.shoulder(s->end);
    car.stamp+=.1;
    q.observe(car,car.stamp+.06);
    const auto next=q.choose(s->end,V2::Zero(),goal,car,car.stamp+.06,2.95,.015,
                             [](const V2&){return true;});
    ASSERT_TRUE(next);
    EXPECT_FALSE(next->across);
    EXPECT_TRUE(q.staged());
  }
}

TEST(CrossingQueue, PrepareBesideTheLaneOnAConfirmedPauseWithoutEnteringIt){
  World w;
  w.w=w.h=140;w.res=.05;w.origin={-3.5,-3.5};
  w.terrain.resize(w.w*w.h,Cell{.1f,1.f,0.f,0.f});
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=1.94*lane+1.35*n,goal=-.88*n;
    CrossingQueue q;
    Track car{7,30,1.21*lane,-.72*lane,.46,1.,.1};
    for(int i=0;i<=16;++i){
      car.stamp=car.moving_stamp=1.+.10*i;
      car.inbound=car.v;
      car.p=(1.21-.072*i)*lane;
      q.observe(car,car.stamp+.06);
    }
    car.v.setZero();car.quiet=11;car.last_measurement=car.p;
    car.measured=car.box={car.p-V2(.29,.26),car.p+V2(.29,.26),9};
    for(int i=1;i<=13;++i){
      car.stamp=car.moving_stamp+.10*i;
      car.edges={car.measured,car.measured,car.stamp-.10,car.stamp};
      q.observe(car,car.stamp+.06);
    }
    const auto stage=[&](Track subject,V2 velocity,bool free){
      return q.choose(p,velocity,goal,subject,subject.stamp+.06,2.95,.015,
                      [&](const V2&){return free;});
    };
    auto step=stage(car,V2::Zero(),true);
    ASSERT_TRUE(step);
    EXPECT_FALSE(step->across);
    EXPECT_GE(step->end.dot(n),1.12);
    EXPECT_LT(step->end.dot(lane),.8);
    EXPECT_FALSE(stage(car,V2::Zero(),false));
    EXPECT_FALSE(stage(car,-2.1*n,true));
    const auto level=[&](Track subject){
      return q.choose(p,V2::Zero(),goal,subject,subject.stamp+.06,2.95,.015,
                      [](const V2&){return true;},&w);
    };
    const auto shorter=level(car);
    ASSERT_TRUE(shorter);
    EXPECT_FALSE(shorter->across);
    EXPECT_NEAR(shorter->end.dot(n),1.17,1.e-6);
    auto large=car;large.radius=.54;
    const auto wide=level(large);
    ASSERT_TRUE(wide);
    EXPECT_FALSE(wide->across);
    EXPECT_NEAR(wide->end.dot(n),1.22,1.e-6);
    auto cropped=car;cropped.edges.older.observations=0;
    EXPECT_FALSE(stage(cropped,V2::Zero(),true));
    auto departing=car;departing.brake_hint=lane;
    EXPECT_FALSE(stage(departing,V2::Zero(),true));
    auto old=car;old.moving_stamp-=1.;
    EXPECT_FALSE(stage(old,V2::Zero(),true));
  }
}

TEST(CrossingQueue, KeepTheLaunchViewInsteadOfNudgingSidewaysBeforeAGap){
  for(double sign:{-1.,1.}){
    const V2 lane=sign*V2::UnitX(),n=V2::UnitY();
    const V2 p=.39*lane+1.11*n;
    CrossingQueue q;
    Track car{7,32,V2::Zero(),V2::Zero(),.46,1.,.1};
    for(int i=0;i<=27;++i){
      car.stamp=car.moving_stamp=1.+i*.10;
      car.p=.072*std::abs(18-i)*lane;
      car.v=car.inbound=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.05);
    }
    q.shoulder(p);
    auto step=q.choose(p,V2::Zero(),-.88*n,car,car.stamp+.05,2.95,.015,
                       [](const V2&){return true;});
    ASSERT_TRUE(step);
    EXPECT_TRUE(step->end.isApprox(p));
    EXPECT_FALSE(step->across);
    const V2 look=(step->look-p).normalized();
    EXPECT_GT(look.dot((car.p-p).normalized()),.85);
    EXPECT_GT(look.dot((-.95*lane-1.16*n-p).normalized()),.84);
  }
}

TEST(CrossingQueue, TakeUpOnlyTheObservedShoulderBeforeAnOpening){
  for(int sign:{-1,1}) for(int k:{0,1}){
    World w;
    w.w=w.h=160;w.res=.04;w.origin={-3.2,-3.2};
    w.terrain.resize(w.w*w.h,Cell{.08f,1.f,0.f,0.f});
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=.52*lane+1.19*n,goal=-.88*n;
    CrossingQueue q;
    Track car{7,48,V2::Zero(),V2::Zero(),.47,1.,.1};
    for(int i=0;i<=31;++i){
      car.stamp=car.moving_stamp=1.+.10*i;
      car.p=.072*std::abs(18-i)*lane;
      car.v=car.inbound=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.04);
    }
    q.shoulder(p);
    car.last_step=.072*lane;car.step_dt=.1;
    car.strip={car.p-V2(.30,.24),car.p+V2(.30,.24),420};
    const auto pick=[&](const Track& o,double age=.04,double limit=1.){
      return q.choose(p,V2::Zero(),goal,o,o.stamp+age,2.95,.015,
                      [&](const V2& end){return (end-p).norm()<limit;},&w);
    };
    const auto roll=pick(car);
    ASSERT_TRUE(roll && roll->prepare && !roll->across);
    EXPECT_LT(roll->end.dot(lane),p.dot(lane));
    EXPECT_LT(roll->end.dot(n),p.dot(n));
    EXPECT_GT(roll->end.dot(n),kRadius+car.radius+.20);
    EXPECT_TRUE(q.staged());
    EXPECT_FALSE(q.crossingAt(car.stamp+.04));
    const auto stopped=[](const auto& r){return !r || (!r->prepare && !r->across);};
    EXPECT_TRUE(stopped(pick(car,.14)));
    EXPECT_TRUE(stopped(pick(car,.04,(roll->end-p).norm()+.02)));
    auto other=car;other.last_step.setZero();
    EXPECT_TRUE(stopped(pick(other)));
    other=car;other.brake_hint=-.12*lane;
    EXPECT_TRUE(stopped(pick(other)));
    other=car;other.brake_hint=.72*lane+.10*n;
    EXPECT_TRUE(stopped(pick(other)));
    other=car;other.brake_hint=.47*lane;
    EXPECT_TRUE(stopped(pick(other)));
    // Recreate the controller's actual two-exposure hint, including
    // the case of steady motion along the lane away from the robot.
    other=car;
    other.stamp-=.10;
    other.p-=.072*lane;
    other.last_measurement=other.p;
    other.correct(car.p,car.radius,car.stamp);
    ASSERT_NEAR(other.brake_hint.dot(lane),.72,1.e-6);
    const auto measured=pick(other);
    ASSERT_TRUE(measured && measured->prepare && !measured->across);
    EXPECT_TRUE(measured->end.isApprox(roll->end));
    EXPECT_TRUE(stopped(pick(other,.14)));
    other=car;other.strip.observations=13;
    EXPECT_TRUE(stopped(pick(other)));
    w.terrain[w.cell(roll->end+.324*lane)].z+=.06;
    EXPECT_TRUE(stopped(pick(car)));
  }
}

TEST(CrossingQueue, AvoidABankUnderTheOutsideWheelAlongTheWholeCrossing){
  for(int sign:{-1,1}) for(int k:{0,1}){
    World w;
    w.w=w.h=160;w.res=.04;w.origin={-3.2,-3.2};
    w.terrain.resize(w.w*w.h,Cell{.08f,1.f,0.f,0.f});
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=.30*lane+1.14*n,goal=-.88*n;
    CrossingQueue q;
    Track car{7,48,V2::Zero(),V2::Zero(),.46,1.,.1};
    for(int i=0;i<=36;++i){
      car.stamp=car.moving_stamp=1.+.10*i;
      car.p=.072*std::abs(18-i)*lane;
      car.v=car.inbound=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.04);
    }
    const auto pick=[&](double minimum){
      return q.choose(p,V2::Zero(),goal,car,car.stamp+.04,2.95,.015,
                      [&](const V2& end){return end.dot(lane)<-minimum;},&w);
    };
    const auto flat=pick(.60);
    ASSERT_TRUE(flat && flat->across);
    const V2 middle=.5*(p+flat->end);
    const V2 bank=middle-.32*lane;
    for(int i=0;i<w.w*w.h;++i)
      if((w.center(i)-bank).norm()<.05) w.terrain[i].z+=.06f;
    EXPECT_TRUE(CrossingQueue::levelWheels(w,p));
    EXPECT_TRUE(CrossingQueue::levelWheels(w,flat->end));
    EXPECT_FALSE(CrossingQueue::levelWheels(w,middle));
    const auto level=pick(.60);
    ASSERT_TRUE(level && level->across);
    EXPECT_GT((level->end-flat->end).dot(lane),.04);
    EXPECT_TRUE(CrossingQueue::opening(p,V2::Zero(),level->end,lane,car,car.stamp+.04,2.95,.015));
    // A better-supported but blocked or dynamically unsafe exit cannot win.
    const auto only=pick(-flat->end.dot(lane)-.01);
    ASSERT_TRUE(only && only->across);
    EXPECT_TRUE(only->end.isApprox(flat->end));
    car.stamp-=.25;
    EXPECT_FALSE(pick(.60));
  }
}

TEST(CrossingQueue, KeepRoomForAnUncertainReturnWithoutClimbingOffTheLanding){
  for(int sign:{-1,1}) for(int k:{0,1}){
    const V2 lane=sign*V2::Unit(k),n=V2::Unit(1-k);
    const V2 p=1.65*lane+1.30*n;
    CrossingQueue q;
    Track car{7,38,V2::Zero(),V2::Zero(),.47,1.,.1};
    for(int i=0;i<=25;++i){
      car.stamp=car.moving_stamp=1.+i*.10;
      car.p=.072*std::abs(18-i)*lane;
      car.v=car.inbound=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.05);
    }
    const auto stage=[&](double limit){
      return q.choose(p,V2::Zero(),-.88*n,car,car.stamp+.05,2.95,.015,
                      [&](const V2& end){return end.dot(n)<limit;});
    };
    auto wide=stage(1.40),tight=stage(1.17);
    ASSERT_TRUE(wide);ASSERT_TRUE(tight);
    EXPECT_FALSE(wide->across || tight->across);
    EXPECT_GE(wide->end.dot(n),1.21);
    EXPECT_NEAR(tight->end.dot(n),1.10,1.e-6);
    EXPECT_FALSE(stage(1.09));
  }
}

TEST(CrossingQueue, PreferTheLevelWheelRingBeforeAShoulderAtTheFootOfARamp){
  World w;
  w.w=w.h=140;w.res=.05;w.origin={-3.5,-3.5};
  w.terrain.resize(w.w*w.h,Cell{.1f,1.f,0.f,0.f});
  for(int i=0;i<w.w*w.h;++i){
    const V2 p=w.center(i);
    if(p.x()<.15 && p.y()>1.32) w.terrain[i].z+=.065f;
  }
  EXPECT_TRUE(CrossingQueue::levelWheels(w,V2(.55,1.22)));
  EXPECT_FALSE(CrossingQueue::levelWheels(w,V2(.27,1.22)));
  EXPECT_FALSE(CrossingQueue::levelWheels(w,V2(3.25,1.22)));
  EXPECT_FALSE(CrossingQueue::levelWheels(w,V2(4.,1.22)));
  CrossingQueue q;
  Track car{7,38,V2::Zero(),V2::Zero(),.47,1.,.1};
  for(int i=0;i<=25;++i){
    car.stamp=car.moving_stamp=1.+i*.10;
    car.p={.072*std::abs(18-i),0.};
    car.v=car.inbound=V2(i<18?-.72:.72,0.);
    q.observe(car,car.stamp+.05);
  }
  const auto stage=[&](double limit){
    return q.choose(V2(1.65,1.30),V2::Zero(),V2(0.,-.88),car,car.stamp+.05,2.95,.015,
                    [&](const V2& end){return end.x()<limit;},&w);
  };
  const auto room=stage(.9),constrained=stage(.31);
  ASSERT_TRUE(room);ASSERT_TRUE(constrained);
  EXPECT_FALSE(room->across || constrained->across);
  EXPECT_TRUE(CrossingQueue::levelWheels(w,room->end));
  EXPECT_TRUE(CrossingQueue::levelWheels(w,room->end+V2(-.084,.035)));
  const auto reduced=stage(.485);
  ASSERT_TRUE(reduced);
  EXPECT_TRUE(CrossingQueue::levelWheels(w,reduced->end));
  EXPECT_FALSE(CrossingQueue::levelWheels(w,reduced->end+V2(-.084,.035)));
  EXPECT_NEAR(constrained->end.x(),.27,1.e-6);
  EXPECT_FALSE(stage(.26));
  const auto between=q.choose(V2(1.65,1.30),V2::Zero(),V2(0.,-.88),car,car.stamp+.05,
      2.95,.015,[](const V2& end){return end.y()<=1.21;},&w);
  ASSERT_TRUE(between);
  EXPECT_FALSE(between->across);
  EXPECT_TRUE(CrossingQueue::levelWheels(w,between->end));
  EXPECT_NEAR(between->end.y(),1.17,.001);

  // With an extra cell of free space near the lane end, shorten the
  // diagonal without giving up either the support or the approach pad.
  for(auto& c:w.terrain) c.z=.1f;
  const auto staged=[&](double obstruction){
    return q.choose(V2(1.65,1.30),V2::Zero(),V2(0.,-.88),car,car.stamp+.05,
                    2.95,.015,[&](const V2& end){
                      return end.x()>.40 && (end.y()<1.22 || end.x()>obstruction);
                    },&w);
  };
  const auto direct=staged(.41),shorter=staged(.46);
  ASSERT_TRUE(direct && shorter);
  EXPECT_FALSE(direct->across || shorter->across);
  EXPECT_NEAR(direct->end.x(),.50,.001);
  EXPECT_NEAR(direct->end.y(),1.22,.001);
  EXPECT_NEAR(shorter->end.x(),.50,.001);
  EXPECT_NEAR(shorter->end.y(),1.17,.001);
}

TEST(CrossingQueue, MaintainTheViewThroughAReplanWhileStillInTheLane){
  for(int sign:{-1,1}){
    CrossingQueue q;
    Track car{7,32,V2::Zero(),V2::Zero(),.46,1.,.1};
    const V2 along=sign*V2::UnitX(),side=V2::UnitY();
    for(int i=0;i<=36;++i){
      car.stamp=car.moving_stamp=1.+i*.10;
      car.p=.072*std::abs(18-i)*along;
      car.v=car.inbound=(i<18?-.72:.72)*along;
      q.observe(car,car.stamp+.05);
    }
    const V2 end=-.98*along-1.18*side;
    const V2 start=.31*along+1.12*side;
    const V2 v=1.60*(end-start).normalized(),p=.5*(start+end);
    ASSERT_FALSE(q.exitView(p,v,v,car,4.65));
    q.crossing(end,start,4.10);
    const auto look=q.exitView(p,v,v,car,4.65);
    ASSERT_TRUE(look);
    const V2 u=(*look-p).normalized();
    EXPECT_GT(u.dot(v.normalized()),.49);
    EXPECT_GT(u.dot((car.p-p).normalized()),.48);
    EXPECT_TRUE(q.exitView(p,v,V2::Zero(),car,4.82));
    EXPECT_FALSE(q.exitView(p,v,v,car,4.99));
    EXPECT_FALSE(q.exitView(p,-v,v,car,4.65));
    EXPECT_FALSE(q.exitView(end,v,v,car,4.65));
    car.id++;
    EXPECT_FALSE(q.exitView(p,v,v,car,4.65));
  }
}

TEST(CrossingQueue, ARecedingSideCanBeRecheckedWithoutSpinningOnTheShoulder){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 lane=V2::Unit(1-k),side=sign*V2::Unit(k);
    Track car{7,66,V2::Zero(),V2::Zero(),.46,1.,.1};
    CrossingQueue q;
    for(int i=0;i<=30;++i){
      car.stamp=car.moving_stamp=1.+i*.10;
      car.p=.072*std::abs(18-i)*lane;
      car.v=car.inbound=(i<18?-.72:.72)*lane;
      q.observe(car,car.stamp+.05);
    }
    const V2 p=car.p-.24*lane+1.08*side;
    q.shoulder(p);
    car.profile.axis=k;car.profile.sign=sign;car.profile.plane=.22f;
    car.radius=.66;car.strip.observations=920;
    const auto hold=[&](Track o){return q.recheckShoulder(p,V2::Zero(),-side,o,4.04);};
    EXPECT_TRUE(hold(car));
    auto x=car;x.v*=-1.;EXPECT_FALSE(hold(x));
    x=car;x.v+=.17*side;EXPECT_FALSE(hold(x));
    x=car;x.brake_hint=.24*side;EXPECT_FALSE(hold(x));
    x=car;x.p+=.06*side;EXPECT_FALSE(hold(x));
    x=car;x.strip.observations=85;EXPECT_FALSE(hold(x));
    x=car;x.profile={};EXPECT_FALSE(hold(x));
    x=car;x.id++;EXPECT_FALSE(hold(x));
    x=car;x.stamp=3.8;EXPECT_FALSE(hold(x));
    EXPECT_FALSE(q.recheckShoulder(p,.11*side,-side,car,4.04));
    EXPECT_FALSE(q.recheckShoulder(p,V2::Zero(),side,car,4.04));
    car.stamp=car.moving_stamp=4.25;
    EXPECT_FALSE(q.recheckShoulder(p,V2::Zero(),-side,car,4.30));
  }
}

TEST(CrossingQueue, InterruptedCrossingLooksBackToTheOriginalShoulder){
  for(double yaw:{0.,1.7,-2.8}) for(int sign:{-1,1}){
    const V2 along(std::cos(yaw),std::sin(yaw)),side=sign*normal(along);
    Track car{7,65,V2::Zero(),V2::Zero(),.46,1.,.1};
    CrossingQueue q;
    for(int i=0;i<=36;++i){
      car.stamp=car.moving_stamp=1.+i*.10;
      car.p=.072*std::abs(18-i)*along;
      car.v=car.inbound=(i<18?-.72:.72)*along;
      q.observe(car,car.stamp+.05);
    }
    car.stamp=4.90;car.v.setZero();q.observe(car,4.95);
    const V2 p=.13*along+.61*side,v=-.51*along-.62*side,brake=-.33*along;
    EXPECT_FALSE(q.retreatView(p,v,brake,car,4.95));
    q.crossing(-along-1.18*side,.59*along+1.22*side,4.28);
    const auto look=q.retreatView(p,v,brake,car,4.95);
    ASSERT_TRUE(look);
    EXPECT_GT((*look-p).normalized().dot(side),.4);
    EXPECT_GT((*look-p).normalized().dot((car.p-p).normalized()),.4);
    EXPECT_FALSE(q.retreatView(p,v,-1.2*side,car,4.95));
    EXPECT_FALSE(q.retreatView(p-1.1*side,v,brake,car,4.95));
    EXPECT_FALSE(q.retreatView(p+.6*side,v,brake,car,4.95));
    EXPECT_FALSE(q.retreatView(p,-2.2*side,brake,car,4.95));
    EXPECT_FALSE(q.retreatView(p,v,brake,car,5.12));
    car.v=.72*along;EXPECT_FALSE(q.retreatView(p,v,brake,car,4.95));
    car.v=-.64*along;EXPECT_TRUE(q.retreatView(p,v,brake,car,4.95));
    car.unseen=true;EXPECT_FALSE(q.retreatView(p,v,brake,car,4.95));
    car.unseen=false;++car.id;EXPECT_FALSE(q.retreatView(p,v,brake,car,4.95));
  }
}

TEST(CrossingQueue, HoldOnlyOnTheSafeShoulderWithFreshClearance){
  CrossingQueue q;
  Track car{7,32,V2::Zero(),V2::Zero(),.46,1.,.1};
  for(int i=0;i<=36;++i){
    car.stamp=car.moving_stamp=1.+i*.10;
    car.p.x()=.072*std::abs(18-i);
    car.v.x()=i<18?-.72:.72;car.inbound=car.v;
    q.observe(car,car.stamp+.05);
  }
  const V2 p(.38,1.15);
  q.shoulder(p);
  EXPECT_TRUE(q.stationaryView(p,V2::Zero(),{car},4.66));
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{},4.66));
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},5.08));
  EXPECT_FALSE(q.stationaryView(p,V2(.5,0.),{car},4.66));
  EXPECT_FALSE(q.stationaryView(p-.27*V2::UnitY(),V2::Zero(),{car},4.66));
  auto extra=car;extra.id++;extra.p=V2(.22,1.8);extra.v.setZero();
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car,extra},4.66));
  car.v.y()=.28;
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.66));
  car.stamp=4.7;
  car.last_step=V2(.07,-.027);
  car.strip.observations=400;
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.76));
  car.v.y()=-.28;
  EXPECT_TRUE(q.stationaryView(p,V2::Zero(),{car},4.76));
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.95));
  car.last_step.y()=.013;
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.76));
  car.last_step.y()=-.027;
  car.brake_hint.y()=.20;
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.76));
}

TEST(CrossingQueue, NeverSweepAwayFromTheVisibleCrossingOnOneClippedExposure){
  CrossingQueue q;
  Track car{7,32,V2::Zero(),V2::Zero(),.46,1.,.1};
  for(int i=0;i<=28;++i){
    car.stamp=car.moving_stamp=1.+i*.10;
    car.p.x()=.072*std::abs(18-i);
    car.v.x()=i<18?-.72:.72;car.inbound=car.v;
    q.observe(car,car.stamp+.05);
  }
  const V2 p(.51,1.15),low(0.,-.82);
  EXPECT_FALSE(q.keepBearing(p,low,car,3.85));
  q.shoulder(p);
  car.v.y()=.45;
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},3.85));
  EXPECT_FALSE(q.keepBearing(p,-low,car,3.85));
  EXPECT_FALSE(q.keepBearing(p,V2::Zero(),car,3.85));
  auto other=car;other.id++;
  EXPECT_FALSE(q.keepBearing(p,low,other,3.85));
  other=car;other.unseen=true;EXPECT_FALSE(q.keepBearing(p,low,other,3.85));
  EXPECT_FALSE(q.keepBearing(p,low,car,4.));
  EXPECT_TRUE(q.keepBearing(p,low,car,3.85));
  car.stamp=3.9;EXPECT_TRUE(q.keepBearing(p,low,car,3.96));
  car.stamp=4.0;EXPECT_FALSE(q.keepBearing(p,low,car,4.11));
  EXPECT_FALSE(q.stationaryView(p,V2::Zero(),{car},4.11));
}

TEST(CrossingQueue, VetoedLaunchMustAcquireAFreshOpening){
  CrossingQueue q;
  Track car{7,32,V2::Zero(),V2::Zero(),.46,1.,.1};
  for(int i=0;i<=36;++i){
    car.stamp=car.moving_stamp=1.+i*.10;
    car.p.x()=.072*std::abs(18-i);
    car.v.x()=i<18?-.72:.72;car.inbound=car.v;
    q.observe(car,car.stamp+.05);
  }
  const V2 p(.32,1.15);
  q.shoulder(p);
  q.crossing(V2(-1.,-1.18),p,4.21);
  EXPECT_FALSE(q.staged());
  const auto move=q.choose(p,V2::Zero(),V2(0.,-.88),car,4.65,2.95,.015,
                           [](const V2&){return true;});
  ASSERT_TRUE(move);
  EXPECT_FALSE(move->across);
  EXPECT_TRUE(move->end.isApprox(p));
  EXPECT_TRUE(q.staged());
}

TEST(CrossingQueue, AStationaryCarAndSmallShiftsDoNotTriggerTheBypass){
  const V2 p(1.5,1.21),end(0.,-.9);
  CrossingQueue history;
  for(int i=0;i<=86;++i){
    const double t=1.+i*.1;
    Track car{4,20,{i<31?.04*i:1.2+.04*(i%2),0.},{i<31?.40:0.,0.},.44,t,0.};
    car.moving_stamp=std::min(4.,t);
    history.observe(car,t+.10);
    EXPECT_FALSE(history.choose(p,V2::Zero(),end,car,t+.10,3.,.015,[](const V2&){return true;}));
  }
}

TEST(Perception, TwoDenseCropsDoNotTurnNormalTravelIntoLateralMotion){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<3;++mode){
    const V2 along=sign*V2::Unit(1-k),side=V2::Unit(k);
    Tracker tracker;
    for(int i=1;i<=17;++i){
      const double t=.1*i;
      const V2 p=.056*i*along;
      const double shrink=i<=14?0.:(i==15?.116:(i==16?.28:.49));
      const V2 lo=p-V2::Constant(.25)-.05*side;
      const V2 hi=p+V2::Constant(.25)+(.05-shrink)*side;
      std::vector<Track> seen={{0,1,.5*(lo+hi),V2::Zero(),i<=14?.47:.41,t,t}};
      auto& d=seen.front();
      d.strip={lo,hi,mode==2 && i==16?24:660};
      d.measured=d.box={lo,hi,1};
      tracker.match(seen,t,mode!=1);
      if(i==15){EXPECT_DOUBLE_EQ(tracker.tracks()[0].step_dt,0.);}
      if(i==16 && mode!=0){break;}
    }
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& o=tracker.tracks()[0];
    if(mode==0){
      EXPECT_NEAR(o.last_measurement[k],0.,.002);
      EXPECT_LT(std::abs(o.v[k]),.10);
      EXPECT_GT(o.v.dot(along),.30);
    } else EXPECT_LT(o.last_measurement[k],-.10);
  }
}

TEST(Perception, ADepartingSideNeedsTwoAdvancingEndsAndTheSameLateralEdge){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<5;++mode){
    const int j=1-k;
    const V2 along=sign*V2::Unit(j),side=V2::Unit(k);
    Tracker tracker;
    for(int i=1;i<=16;++i){
      const bool last=i==16;
      const double t=.1*i;
      const V2 p=(.056*i-(last && mode==3?.055:0.))*along;
      const double held=last?(mode==2?.08:.012):0.,crop=last?.168:0.;
      const V2 lo=p-V2::Constant(.25)-held*side;
      const V2 hi=p+V2::Constant(.25)+(.10-crop)*side;
      std::vector<Track> seen={{0,1,.5*(lo+hi),V2::Zero(),.44,t,t}};
      auto& d=seen.front();
      d.strip={lo,hi,mode==4?56:420};
      d.measured=d.box={lo,hi,1};
      tracker.match(seen,t,mode!=1);
    }
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& o=tracker.tracks().front();
    if(mode==0){
      EXPECT_NEAR(o.last_measurement[k],.038,.001);
      EXPECT_LT(std::abs(o.v[k]),.10);
      EXPECT_GT(o.v.dot(along),.42);
      EXPECT_GE(o.radius,(o.strip.high-o.p).norm()+.069);
    } else EXPECT_LT(o.last_measurement[k],-.028);
  }
}

TEST(Perception, AnAcceleratingStripNeedsAnUnchangedSideAndTwoForwardEnds){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<5;++mode){
    const V2 axis=sign*V2::Unit(1-k),side=V2::Unit(k);
    Tracker tracker;
    std::vector<Track> start={{0,24,V2::Zero(),.255*axis,.45,4.,1.}};
    auto& o=start.front();
    o.last_step=.041*axis-.005*side;o.step_dt=.1;o.last_extent=.45;
    o.strip={-.29*side-.24*V2::Unit(1-k),-.05*side+.24*V2::Unit(1-k),1100};
    tracker.match(start,4.,true);
    const V2 advance=.055*axis;
    std::vector<Track> next={{0,1,advance-.193*side,V2::Zero(),.404,4.1,4.1}};
    auto& d=next.front();
    d.strip={o.strip.low+advance,o.strip.high+advance-.16*side,420};
    if(mode==1) d.strip.observations=28;
    if(mode==2) d.strip.low-=advance;
    if(mode==3) d.strip.low+=.021*side;
    d.box=d.strip;d.box.observations=0;
    tracker.match(next,4.1,mode!=4);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& measured=tracker.tracks().front();
    if(mode==0){
      EXPECT_LT(std::abs(measured.v[k]),.08);
      EXPECT_GT(measured.v.dot(axis),.20);
      EXPECT_NEAR(measured.last_measurement[k],0.,.005);
      EXPECT_GE(measured.radius,(d.strip.high-measured.p).norm()+.069);
      EXPECT_GE(measured.radius,(d.strip.low-measured.p).norm()+.069);
    } else EXPECT_LT(measured.last_measurement[k],-.14);
  }
}

TEST(Perception, AChangeOfMeasurementOriginCannotCreateSidewaysSpeedOnTheNextScan){
  for(int k:{0,1}) for(double sign:{-1.,1.}) for(int mode=0;mode<6;++mode){
    const V2 axis=V2::Unit(1-k),side=sign*V2::Unit(k);
    Track car{7,80,V2::Zero(),V2::Zero(),.47,2.2,.2};
    car.quiet=4;car.last_extent=car.anchor_radius=.46;
    car.last_measurement=.060*axis+.070*side;
    car.last_step=.031*axis+.086*side;car.step_dt=.10;
    car.measured={V2::Constant(-.31),V2::Constant(.31),12};
    car.measured.low[1-k]=-.25;car.measured.high[1-k]=.28;
    car.edges.older={-.25*axis-.31*V2::Unit(k),.25*axis+.31*V2::Unit(k),1};
    car.edges.previous={car.edges.older.low+.028*axis,car.edges.older.high+.028*axis,1};
    car.edges.begin=2.;car.edges.end=2.1;
    car.previous_strip=car.edges.previous;
    car.previous_strip.observations=750;
    car.strip={car.edges.previous.low+.032*axis,car.edges.previous.high+.032*axis,830};
    (sign>0?car.strip.low:car.strip.high)+=.14*side;
    (sign>0?car.previous_strip.low:car.previous_strip.high)+=.15*side;
    if(mode==1) car.previous_strip.observations=50;
    if(mode==2) (sign>0?car.previous_strip.high:car.previous_strip.low)-=.031*side;
    if(mode==3) car.measured.observations=5;
    if(mode==4) (sign>0?car.measured.low:car.measured.high)+=.10*side;
    if(mode==5) car.last_step+=.094*side;
    const auto raw=car.strip;
    car.observeBounds(raw,&raw);
    ASSERT_FALSE(car.parked());
    EXPECT_TRUE(car.p.isApprox(.060*axis+.070*side));
    EXPECT_NEAR(car.v.dot(axis),.30,1.e-8);
    EXPECT_NEAR(car.last_step.dot(axis),.031,1.e-8);
    EXPECT_DOUBLE_EQ(car.radius,.47);
    car.correct(.115*axis+.076*side,.46,2.3);
    EXPECT_GT(car.v.dot(axis),.30);
    if(mode==0) EXPECT_LT(std::abs(car.v[k]),.03);
    else EXPECT_GT(car.v.dot(side),.10);
  }
}

TEST(Perception, TheFirstMovingFrameCanUseOnlyACorroboratedParkedEdge){
  for(int k:{0,1}) for(double sign:{-1.,1.}) for(int mode=0;mode<6;++mode){
    Tracker tracker;
    const V2 axis=sign*V2::Unit(1-k),side=V2::Unit(k);
    std::vector<Track> start={{0,67,V2::Zero(),V2::Zero(),.54,4.,1.}};
    auto& o=start.front();
    o.quiet=4;o.departing=2;o.anchor_radius=.45;o.last_extent=.40;
    o.step_dt=.1;o.last_step=.051*axis-.049*side;
    o.last_measurement=.115*axis-.15*side;
    o.strip={.115*axis-.31*side-.245*V2::Unit(1-k),
             .115*axis+.04*side+.245*V2::Unit(1-k),530};
    tracker.match(start,4.,true);
    std::vector<Track> next={{0,1,.157*axis-.22*side,V2::Zero(),.396,4.1,4.1}};
    auto& d=next.front();
    d.strip={o.strip.low+.042*axis,o.strip.high+.042*axis-.10*side,455};
    if(mode==1) d.strip.observations=82;
    if(mode==2) d.strip.low-=.04*axis;
    if(mode==3) d.strip.low-=.035*side;
    if(mode==4) d.strip.high+=.09*side;
    tracker.match(next,4.1,mode!=5);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    EXPECT_FALSE(car.parked());
    EXPECT_GT(car.v.dot(axis),.20);
    EXPECT_LT(car.p[k],-.15);
    EXPECT_LT(car.brake_hint[k],-.30);
    if(mode==0){
      EXPECT_NEAR(car.v[k],0.,.005);
      EXPECT_GE(car.radius,(d.strip.high-car.p).norm()+.069);
      EXPECT_GE(car.radius,(d.strip.low-car.p).norm()+.069);
    } else EXPECT_LT(car.v[k],-.20);
  }
}

TEST(Perception, AnIsolatedTipSurvivesTheSpeedEstimateAtAParkingDeparture){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<8;++mode){
    const V2 axis=V2::Unit(1-k),side=sign*V2::Unit(k);
    const auto bounds=[&](double y,double near,double far){
      const V2 a=(y-.25)*axis+near*side,b=(y+.25)*axis-far*side;
      return Track::Bounds{a.cwiseMin(b),a.cwiseMax(b),801};
    };
    Tracker tracker;
    std::vector<Track> start={{0,67,V2::Zero(),V2::Zero(),.54,4.,1.}};
    auto& o=start.front();
    o.quiet=4;o.departing=2;o.anchor_radius=.45;o.last_extent=.40;
    o.step_dt=.1;o.last_step=.045*axis+.048*side;
    o.last_measurement=.115*axis+.118*side;
    o.previous_strip=bounds(.070,mode==3?.265:.31,.16);
    o.strip=bounds(.115,.31,.14);
    if(mode==4) o.previous_strip.observations=55;
    if(mode==5) o.previous_strip.low+=.045*axis;
    tracker.match(start,4.,true);
    std::vector<Track> next={{0,1,.160*axis+.207*side,V2::Zero(),.396,4.1,4.1}};
    auto& d=next.front();
    d.strip=bounds(.160,.399,.106);
    std::vector<V2> hits;
    const double edge=mode==2?.335:.31;
    for(int i=0;i<40;++i) for(int n=0;n<20;++n)
      hits.push_back((-.090+n*.50/19)*axis+(edge-(edge+.106)*i/39)*side);
    hits.push_back(.16*axis+.399*side);
    if(mode==1) hits.push_back(hits.back());
    if(mode==6) hits.push_back(.16*axis+.393*side);
    d.profile=FaceProfile::measure(hits,.89*axis);
    tracker.match(next,4.1,mode!=7);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    ASSERT_FALSE(car.parked());
    EXPECT_GT(car.v.dot(axis),.20);
    EXPECT_GT(car.brake_hint.dot(side),.30);
    if(mode==0){
      EXPECT_NEAR(car.v[k],0.,.005);
      EXPECT_GE(car.radius,(d.strip.high-car.p).norm()+.069);
      EXPECT_GE(car.radius,(d.strip.low-car.p).norm()+.069);
      EXPECT_TRUE(car.strip.low.isApprox(d.strip.low));
      EXPECT_TRUE(car.strip.high.isApprox(d.strip.high));
    } else EXPECT_GT(car.v.dot(side),.20)<<mode;
  }
}

TEST(Perception, TwoDenseTranslatingFacesCanRenewOnlyTheReturnGuardAtATurn){
  for(int k:{0,1}) for(int sign:{1,-1}) for(int mode=0;mode<7;++mode){
    const V2 forward=sign*V2::Unit(k);
    Tracker tracker;
    std::vector<Track> initial{{0,60,V2::Zero(),.19*forward,.45,2.,.1}};
    auto& prior=initial.front();
    prior.inbound=.72*forward;prior.moving_stamp=.55;
    prior.last_step=.14*forward;
    prior.strip={V2::Constant(-.25),V2::Constant(.25),712};
    if(mode==1) prior.strip.observations=120;
    if(mode==2) prior.last_step=.035*forward;
    if(mode==3) prior.last_step*=-1.;
    tracker.match(initial,2.,true);
    std::vector<Track> next={{0,1,.038*forward,V2::Zero(),.46,2.1,2.1}};
    auto& d=next.front();
    d.strip={prior.strip.low+.029*forward,prior.strip.high+.047*forward,982};
    if(mode==4) d.strip.low-=.011*forward;
    if(mode==5) d.strip.high-=.011*forward;
    tracker.match(next,2.1,mode!=6);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    EXPECT_DOUBLE_EQ(car.moving_stamp,mode==0?2.1:.55);
    EXPECT_DOUBLE_EQ(car.stamp,2.1);
    EXPECT_TRUE(car.inbound.isApprox(.72*forward));
    EXPECT_LT(car.v.norm(),.38);
    EXPECT_EQ(!car.returnSweep(2.84).isZero(),mode==0);
    EXPECT_TRUE(car.returnSweep(4.3).isZero());
  }
}

TEST(Perception, ContinuingCropNeedsThreeDenseViewsAndTwoAdvancesAtBothEnds){
  for(int k:{0,1}) for(double sign:{-1.,1.}) for(int mode=0;mode<8;++mode){
    Tracker tracker;
    const V2 axis=sign*V2::Unit(1-k),side=V2::Unit(k),span=.245*V2::Unit(1-k);
    std::vector<Track> start={{0,66,V2::Zero(),V2::Zero(),.54,4.,1.}};
    auto& o=start.front();
    o.quiet=4;o.departing=1;o.anchor_radius=.46;o.last_extent=.42;
    o.step_dt=.1;o.last_step=.024*axis-.13*side;
    o.last_measurement=.024*axis-.125*side;
    o.strip={.024*axis-.30*side-span,.024*axis+.025*side+span,810};
    o.previous_strip={-.303*side-span,.105*side+span,760};
    if(mode==1) o.previous_strip.observations=140;
    if(mode==2) o.previous_strip.low+=.030*axis;
    if(mode==3) o.previous_strip.high-=.072*side;
    if(mode==4) o.previous_strip.low+=.018*side;
    if(mode==5) o.previous_strip.high+=.035*axis;
    tracker.match(start,4.,true);
    std::vector<Track> next={{0,1,.076*axis-.165*side,V2::Zero(),mode==7?.406:.420,4.1,4.1}};
    auto& d=next.front();
    d.strip={o.strip.low+.052*axis-.017*side,o.strip.high+.052*axis-.052*side,830};
    tracker.match(next,4.1,mode!=6);
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    if(mode==7){
      EXPECT_TRUE(car.parked());
      EXPECT_TRUE(car.v.isZero());
      continue;
    }
    ASSERT_FALSE(car.parked());
    EXPECT_GT(car.v.dot(axis),.18);
    if(mode==0){
      EXPECT_NEAR(car.v[k],-.07,.001);
      EXPECT_GE(car.radius,(d.strip.low-car.p).norm()+.069);
      EXPECT_GE(car.radius,(d.strip.high-car.p).norm()+.069);
    } else EXPECT_LT(car.v[k],-.30);
  }
}

TEST(Perception, LateralCropCanUseOnlyACommonEdgeOfAMovingBody){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int mode=0;mode<4;++mode){
    const V2 along=sign*V2::Unit(1-k),side=V2::Unit(k);
    Tracker tracker;
    for(int i=1;i<=14;++i){
      const double t=.1*i;
      const V2 p=.071*i*along;
      const double jump=i==14?.125:0.;
      std::vector<Track> seen={{0,1,p+jump*side,V2::Zero(),.46,t,t}};
      Track& d=seen.front();
      const V2 edge=.30*V2::Unit(1-k);
      d.strip={p-edge+(.15+(mode==2?jump:0.))*side,
               p+edge+(.25+jump)*side,mode==3?17:320};
      tracker.match(seen,t,mode!=1);
    }
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& o=tracker.tracks().front();
    if(mode==0){
      EXPECT_LT(std::abs(o.last_measurement[k]),.005);
      EXPECT_GE(o.radius,(o.strip.high-o.p).norm()+.069);
      EXPECT_GT(o.v.dot(along),.46);
    } else EXPECT_GT(o.last_measurement[k],.10);
  }
}

TEST(Perception, FieldStripsMeasureTheVisibleEdgeAndKeepBothExtrema){
  for(bool enabled:{false,true}) for(int i:{0,1}) for(double direction:{-1.,1.}){
    Tracker tracker;
    const int j=1-i;
    auto feed=[&](int step,double crop,double shift,double forward){
      V2 center=V2::Zero(),extent=V2::Constant(.25);
      extent[i]=.30;
      center[i]=direction*(.5*crop+shift);
      center[j]=forward;
      extent[i]-=.5*crop;
      const double t=.1*step;
      std::vector<Track> seen={{0,1,center,V2::Zero(),crop>0.?.40:.46,t,t}};
      auto& d=seen.front();
      d.strip={center-extent,center+extent,30};
      d.measured=d.box={center-extent,center+extent,1};
      tracker.match(seen,t,enabled);
    };
    for(int n=1;n<=13;++n) feed(n,0.,0.,0.);
    ASSERT_TRUE(tracker.tracks().front().shapeKnown());
    feed(14,.15,.002,.003);
    feed(15,.27,.004,.014);
    const auto& car=tracker.tracks().front();
    if(!enabled){
      EXPECT_GT(std::abs(car.last_measurement[i]),.12);
      continue;
    }
    EXPECT_TRUE(car.shapeKnown());
    EXPECT_LT(std::abs(car.last_measurement[i]),.008);
    EXPECT_DOUBLE_EQ(car.last_measurement[j],.014);
    EXPECT_GE(car.measured.high[j],.263);
    EXPECT_LE(car.measured.low[j],-.25);
    EXPECT_GE(car.measured.high[i]-car.measured.low[i],.60);
    EXPECT_NEAR(car.strip.high[i]-car.strip.low[i],.33,1.e-6);
    // A real shift of the surviving edge and a vehicle coming out of
    // the bay must both be visible to the controller.
    feed(16,.30,.044,.055);
    EXPECT_GT(std::abs(tracker.tracks().front().last_measurement[i]),.12);
    for(int n=17;n<=20;++n) feed(n,.24,.044,.055+.050*(n-16));
    ASSERT_EQ(tracker.tracks().size(),1u);
    EXPECT_FALSE(tracker.tracks().front().parked());
    EXPECT_GT(tracker.tracks().front().v[j],.26);
  }
}
} // namespace
} // namespace sentry
