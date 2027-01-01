#include "sentry/navigator.hpp"
#include "sentry/arrival_drift.hpp"
#include "sentry/crossing_exit.hpp"
#include "sentry/survey.hpp"
#include "sentry/online_map.hpp"
#include <gtest/gtest.h>
#include <numeric>
#include <set>

namespace sentry {
namespace {
TEST(GateExitMemory, BothDirectionsButOnlyNearFreshLanding){
  GateExitMemory memory;
  Passage link;
  link.gate=3;link.entry={0.,1.};link.exit={0.,-1.};
  EXPECT_EQ(memory.exclusion(link.exit,0.,-1),-1);
  memory.remember(link,36.);
  EXPECT_EQ(memory.exclusion(link.exit,36.02,-1),3);
  EXPECT_EQ(memory.exclusion(link.exit,36.02,2),2);
  EXPECT_EQ(memory.exclusion({1.1,-1.},36.2,-1),-1);
  EXPECT_EQ(memory.exclusion(link.exit,40.,-1),-1);
  EXPECT_EQ(memory.exclusion(link.exit,35.,-1),-1);
  memory.remember(link,42.);
  EXPECT_EQ(memory.exclusion(link.exit,42.02,-1),3);
}

TEST(InitialStandstill, OnlyBeforeFirstScanOrTask){
  for(bool task:{false,true}){
    InitialStandstill boot;
    for(int i=0;i<100;++i) EXPECT_EQ(boot.due(.02*i,false,false),i%5==0);
    EXPECT_TRUE(boot.due(2.,false,false));
    EXPECT_TRUE(boot.due(2.02,!task,task));
    for(int i=2;i<80;++i) EXPECT_TRUE(boot.due(2.+.02*i,false,false));
    EXPECT_TRUE(boot.due(.1,false,false));
    EXPECT_TRUE(boot.due(.12,false,false));
  }
  InitialStandstill rewind;
  EXPECT_TRUE(rewind.due(.5,false,false));
  EXPECT_FALSE(rewind.due(.52,false,false));
  EXPECT_TRUE(rewind.due(.3,false,false));
  EXPECT_TRUE(rewind.due(.32,false,false));
}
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
TEST(RouteMemory, ProgressCannotBeRenewedByJitterOrRetracing){
  RouteMemory h;
  h.observe(6.,1.);
  h.turned(1.2);h.turned(1.3);h.turned(3.);
  h.observe(5.9,4.);h.observe(7.,5.);h.observe(6.,6.);
  EXPECT_EQ(h.turns,2);
  EXPECT_DOUBLE_EQ(h.improved,1.);
  h.observe(5.4,7.);
  EXPECT_DOUBLE_EQ(h.improved,7.);
  EXPECT_EQ(h.turns,0);
  Passage link;link.gate=1;link.entry={-1.,0.};link.exit={1.,0.};
  h.crossed(link,8.);
  EXPECT_EQ(h.reverseCost(link,8.1),0.);
  std::swap(link.entry,link.exit);
  const double first=h.reverseCost(link,8.1);
  EXPECT_GT(first,0.);
  EXPECT_EQ(h.reverseCost(link,32.),0.);
  h.crossed(link,9.);
  std::swap(link.entry,link.exit);
  EXPECT_GT(h.reverseCost(link,9.1),first);
  link.gate=2;
  EXPECT_EQ(h.reverseCost(link,9.1),0.);
}

TEST(Planner, TemporaryClosureStagesWithoutDrivingThroughTheReservedCell){
  auto w=hall(true);w.mode="adapted";
  Planner planner(w,{});
  const V2 from(-3.,0.),goal(3.,0.);
  const Track block{1,6,V2::Zero(),V2::Zero(),.42,1.,0.};
  RouteMemory h;
  RouteDecision d;
  auto route=planner.plan(from,goal,{block},1.);
  ASSERT_EQ(route.error,"NO_CONNECTION");
  const auto mask=planner.obstacleCosts();
  planner.stabilize(route,nullptr,0,h,d,from,goal,{block},1.,-1,-1,0.,0.,0.);
  ASSERT_TRUE(route.valid() && route.yielding && !route.crossing);
  EXPECT_LT(route.points.back().p.x(),-1.);
  EXPECT_GT(route.points.back().p.x(),-2.6);
  EXPECT_EQ(mask,planner.obstacleCosts());
  EXPECT_FALSE(planner.segment(from,goal));
  EXPECT_EQ(planner.plan(from,goal,{},2.).firstGate(),0);
}

TEST(Planner, TwoGateDetourNeedsPersistentClosureOfGroundRoute){
  auto w=hall();
  w.mode="adapted";
  w.h=201;w.origin.y()=-5.025;
  w.terrain.assign(w.w*w.h,{0.,5.,0.,0.});
  for(int i=0;i<w.w*w.h;++i){
    const V2 p=w.center(i);
    auto& cell=w.terrain[i];
    if(i<w.w || i%w.w==0 || i%w.w==w.w-1 || i>=w.w*(w.h-1)) cell.blocked=1;
    if(std::abs(p.x())<.18){
      if(std::abs(std::abs(p.y())-2.)>.38) cell.blocked=1;
      else cell.headroom=.26;
    }
    if(p.x()<0. && std::abs(p.y())<.15 && std::abs(p.x()+2.5)>.60) cell.blocked=1;
  }
  for(double y:{2.,-2.}) w.gates.push_back({{0.,y},V2::UnitX(),.35,.75,0.,.26});
  w.distances();
  Planner planner(w,{});
  const V2 from(-2.5,2.8),goal(-2.5,-2.8);
  Track car{2,10,{-2.5,0.},V2::Zero(),.40,1.,0.};
  RouteMemory h;
  const auto check=[&](double t){
    car.stamp=t;
    auto route=planner.plan(from,goal,{car},t);
    EXPECT_EQ(route.firstGate(),0);
    RouteDecision d;
    planner.stabilize(route,nullptr,0,h,d,from,goal,{car},t,-1,-1,0.,0.,t);
    EXPECT_EQ(d.reference,-1);
    EXPECT_GT(d.live,d.base+8.);
    EXPECT_FALSE(planner.segment(from,goal));
    return route;
  };
  EXPECT_TRUE(check(1.).yielding);
  ++car.id;
  EXPECT_TRUE(check(4.).yielding);
  EXPECT_EQ(check(16.).firstGate(),0);
  auto clear=planner.plan(from,goal,{},16.2);
  ASSERT_TRUE(clear.valid());
  EXPECT_EQ(clear.firstGate(),-1);
}

TEST(Planner, RetainOnlyALiveRecheckedContinuation){
  auto w=hall();w.mode="adapted";
  Planner planner(w,{});
  const V2 from(-2.,0.),goal(2.,0.);
  const auto straight=planner.plan(from,goal,{},1.);
  const Track remote{1,7,{-2.,-1.8},V2::Zero(),.33,1.,0.};
  const Track block{2,7,{0.,0.},V2::Zero(),.38,1.,0.};
  auto compare=[&](const Track& car){
    auto leg=planner.plan(from,goal,{car},1.);
    leg.points={{from,0.,1.},{from+V2(0.,1.),1.,1.},{goal,5.,0.}};
    RouteMemory h;RouteDecision d;
    planner.stabilize(leg,&straight,0,h,d,from,goal,{car},1.,-1,-1,0.,0.,0.);
    return d;
  };
  EXPECT_STREQ(compare(remote).reason,"retain");
  EXPECT_NE(compare(block).remaining,straight.estimate);
  EXPECT_STRNE(compare(block).reason,"retain");
  EXPECT_FALSE(planner.segment(from,goal));
}

TEST(Planner, MovingConflictChangesWaitPriceWithoutOpeningTheMask){
  auto w=hall();w.mode="adapted";
  Planner planner(w,{});
  const V2 p(-2.,0.),goal(2.,0.);
  Track car{7,8,{-1.,.65},{0.,-.80},.4,1.,0.};
  auto q=planner.plan(p,goal,{car},1.);
  const auto mask=planner.obstacleCosts();
  // Compare a candidate with a different first passage.
  q.crossing=Passage{};
  q.crossing->gate=2;
  RouteMemory h;RouteDecision d;
  planner.stabilize(q,nullptr,0,h,d,p,goal,{car},1.,-1,-1,0.,0.,0.);
  EXPECT_EQ(d.blocker,7);
  EXPECT_GT(d.conflict,.1);
  EXPECT_EQ(mask,planner.obstacleCosts());
}

TEST(ReversingLane, PreferAFlatBypassWithoutErasingObstaclesOrLeakingAnyCost){
  auto w=hall();
  PlannerConfig cfg;
  cfg.field_grade=true;
  const V2 from{-2.7,.25},goal{2.40,.25};
  const ReversingLane lane{{0.,-.40},{0.,.93},1.};
  Planner planner(w,cfg);
  const auto plan=[&](double t,const std::vector<Track>& cars={}){
    return planner.plan(from,goal,cars,t,-1,0.,0.,0.,&lane);
  };
  const auto direct=planner.plan(from,goal,{},1.);
  const auto via=plan(1.1);
  ASSERT_TRUE(direct.valid());
  ASSERT_TRUE(via.valid());
  ASSERT_TRUE(via.around_lane);
  EXPECT_GT(via.points.back().s,direct.points.back().s+.30);
  for(const auto& point:via.points){
    if(std::abs(point.p.x())<.20){EXPECT_LT(point.p.y(),-1.30);}
  }
  const auto clear=planner.plan(from,goal,{},1.2);
  EXPECT_DOUBLE_EQ(clear.estimate,direct.estimate);
  EXPECT_DOUBLE_EQ(clear.points.back().s,direct.points.back().s);
  EXPECT_FALSE(plan(3.4).around_lane);
  Track block{4,22,goal,V2::Zero(),.42,1.,.2};
  EXPECT_EQ(plan(1.15,{block}).error,"GOAL_OCCUPIED");
  cfg.field_grade=false;
  Planner standard(w,cfg);
  const auto same=standard.plan(from,goal,{},1.1,-1,0.,0.,0.,&lane);
  EXPECT_FALSE(same.around_lane);
  EXPECT_DOUBLE_EQ(same.points.back().s,direct.points.back().s);
}
Motion stationary(V2 xy,double yaw_value=0,double joint=0){
  Motion m;
  m.base={{xy.x(),xy.y(),kAxle},rz(yaw_value)};
  m.sensor=m.base*mount(joint);
  return m;
}
TEST(CrossingExit, ClearOnlyAnObservedCommittedCrossingWithRoomToStop){
  auto w=hall();
  const auto open=[](const V2&){return true;};
  const V2 p(0.,.60),v(-.48,-2.81),goal(-2.,-1.68);
  Planner planner(w,{});
  Track car{1,22,{-1.49,.01},{.32,-.04},.47,2.,.1};
  const auto run=[&](Track o,V2 speed,double now){
    return CrossingExit::choose(w,planner,p,speed,speed,goal,o,now,.027,2.95,open);
  };
  auto exit=run(car,v,2.05);
  ASSERT_TRUE(exit);
  EXPECT_LT(exit->y(),-2.4);
  EXPECT_GT(exit->x(),0.);
  EXPECT_LE(exit->norm(),v.norm()+1.e-8);
  EXPECT_FALSE(run(car,V2::Zero(),2.05));
  EXPECT_FALSE(run(car,.54*v,2.05));
  EXPECT_FALSE(run(car,-v,2.05));
  EXPECT_FALSE(run(car,v,2.22));
  auto other=car;other.p.x()=-.82;
  EXPECT_FALSE(run(other,v,2.05));
  other=car;other.v=-car.v;
  EXPECT_FALSE(run(other,v,2.05));
  other=car;other.unseen=true;
  EXPECT_FALSE(run(other,v,2.05));
  other=car;other.quiet=5;
  EXPECT_FALSE(run(other,v,2.05));
  EXPECT_FALSE(CrossingExit::choose(w,planner,p,v,v,goal,car,2.05,.027,2.95,
                                   [](const V2&){return false;}));
  for(int i=0;i<w.w*w.h;++i) if(w.center(i).y()<-.70) w.terrain[i].blocked=1.;
  w.distances();
  Planner rail(w,{});
  EXPECT_FALSE(CrossingExit::choose(w,rail,p,v,v,goal,car,2.05,.027,2.95,open));
}

TEST(ArrivalDrift, ShiftOnlyTheBrakingRequestAgainstARecentSmallLoad){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 u=sign*V2::Unit(k);
    const V2 v=.025*u;
    auto sample=[&](double residual,double age,const V2& error){
      return ArrivalDrift::pick(error,v,V2::Zero(),V2::Zero(),residual*u,age,.015);
    };
    auto near=sample(.078,.22,V2::Zero());
    ASSERT_TRUE(near);
    EXPECT_TRUE(near->hold);
    EXPECT_GT(near->coast.dot(u),.026);
    EXPECT_LT(near->request.dot(u),-.1);
    EXPECT_LE(near->aim.norm(),.01801);
    EXPECT_LE(near->request.norm(),.26001);
    const auto ready=sample(.078,.36,.019*u);
    ASSERT_TRUE(ready);
    EXPECT_FALSE(ready->hold);
    EXPECT_FALSE(sample(.012,.4,V2::Zero()));
    EXPECT_FALSE(sample(.16,.4,V2::Zero()));
    EXPECT_FALSE(sample(.08,.09,V2::Zero()));
    EXPECT_FALSE(sample(.08,.83,V2::Zero()));
    EXPECT_FALSE(sample(.08,.30,.18*u));
  }
}

TEST(ArrivalDrift, ProjectedWallStopBrakesOnTheNormalAndPreservesTheTarget){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 n=sign*V2::Unit(k),t=V2::Unit(1-k);
    const V2 command=-.10*n+.024*t,previous=-.13*n;
    const auto edge=[&](double offset,double distance,double velocity,double lag){
      return ArrivalDrift::edge(offset*n,-distance*n,velocity*n,previous,command,lag);
    };
    const auto braking=edge(.0215,.058,-.41,.015);
    ASSERT_TRUE(braking);
    EXPECT_GT(braking->request.dot(n),command.dot(n));
    EXPECT_NEAR(braking->request.dot(t),.024,1e-9);
    EXPECT_NEAR(braking->aim.dot(n),-.058,1e-9);
    EXPECT_TRUE(braking->hold);
    const auto centred=edge(.0215,.006,-.018,.015);
    ASSERT_TRUE(centred);
    EXPECT_FALSE(centred->hold);
    EXPECT_FALSE(edge(.0215,.135,-.39,.015));
    EXPECT_FALSE(edge(.0215,.002,.10,.015));
    EXPECT_FALSE(edge(.001,.006,-.11,.015));
    EXPECT_FALSE(edge(.029,.006,-.11,.015));
    EXPECT_FALSE(edge(.0215,.006,-.11,.03));
  }
}

TEST(ArrivalDrift, TrafficAllowsBrakingButNoExtraReverseOrTangentialMotion){
  for(double yaw:{0.,.61,-1.31,2.9}){
    const V2 n(std::cos(yaw),std::sin(yaw)),side(-n.y(),n.x());
    const auto trim=[&](double v,double u,double delay=.015){
      return ArrivalDrift::edge(.0215*n,-.038*n,v*n,-.10*n,
                                 u*n-.025*side,delay,true);
    };
    for(double u:{-.034,-.16}){
      const auto a=trim(-.328,u);
      ASSERT_TRUE(a);
      EXPECT_NEAR(a->request.dot(n),std::min(0.,u+.07),1e-9);
      EXPECT_NEAR(a->request.dot(side),-.025,1e-9);
      EXPECT_TRUE(a->hold);
    }
    EXPECT_FALSE(trim(-.33,0.));
    EXPECT_FALSE(trim(-.33,.01));
    EXPECT_FALSE(trim(.03,-.03));
    EXPECT_FALSE(trim(-.08,-.03));
    EXPECT_FALSE(trim(-.33,-.03,.025));
    EXPECT_FALSE(trim(-.33,-.59));
  }
}

TEST(TrafficView, AStoppedNeighbourBesideTheBypassCanRestart){
  // Near the change from yielding to a live bypass. Preserve the side
  // exposure while the required turn lies inside the observable sector.
  for(double sign:{-1.,1.}){
    Motion m=stationary(V2::Zero(),-kPi/2);
    m.velocity={.4,sign*.6,0.};
    Track car{835,27,{1.02,-sign*.31},{0.,0.},.34,1.,0.};
    const V2 bypass(.38,sign*1.42);
    const auto aim=TrafficView::rate(m,bypass,{car},1.26);
    ASSERT_TRUE(aim);
    EXPECT_GT(*aim*sign,0.);
    EXPECT_FALSE(TrafficView::rate(m,bypass,{car},2.72));
    car.unseen=true;
    EXPECT_FALSE(TrafficView::rate(m,bypass,{car},1.26));
  }
}

TEST(TrafficView, MissingExposuresAfterASlowFragmentMustVetoTheApproach){
  // Relative lidar track and measured ego motion before a late yield.
  for(double sign:{-1.,1.}){
    auto m=stationary(V2::Zero());
    m.velocity={0.,-1.29,0.};
    Track car{266,83,{sign*1.18,-1.12},{-sign*.38,0.},.41,1.,0.};
    const V2 step(-sign*.1,-1.3);
    EXPECT_FALSE(TrafficView::closingBlind(m,car,step,1.04,.01));
    EXPECT_TRUE(TrafficView::closingBlind(m,car,step,1.34,.01));
    EXPECT_FALSE(TrafficView::closingBlind(m,car,-step,1.34,.01));
  }
}

TEST(TrafficView, AStoppedCarCanRestartOutsideTheLowSector){
  auto m=stationary({0.,0.},-kPi/2);
  m.velocity={2.8,0.,0.};
  Track car{8,11,{2.14,1.04},{0.,0.},.46,4.,3.};
  car.quiet=4;
  const V2 fast(2.95,0.);
  EXPECT_TRUE(TrafficView::closingBlind(m,car,fast,4.5,.02));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,fast,4.1,.02));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,-fast,4.5,.02));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,.25*fast,4.5,.02));
  auto aim=TrafficView::rate(m,fast,{car},4.15);
  ASSERT_TRUE(aim);
  EXPECT_GT(*aim,0.);
  EXPECT_FALSE(TrafficView::rate(m,-fast,{car},4.15));
  car.unseen=true;
  EXPECT_FALSE(TrafficView::rate(m,fast,{car},4.5));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,fast,4.5,.02));
  car.unseen=false;
  car.id=-1;
  EXPECT_FALSE(TrafficView::closingBlind(m,car,fast,4.5,.02));
  EXPECT_FALSE(TrafficView::rate(m,fast,{car},4.5));
}

TEST(TrafficView, SeeARecedingCarBeforeItBrakesOrCrossesBehindTheNextTurn){
  for(double sign:{-1.,1.}){
    Motion m=stationary(V2::Zero(),-kPi/2);
    m.velocity={2.65,0.,0.};
    Track car{1,10,{4.02,sign*1.06},{.86,sign*.40},.46,2.,1.};
    const V2 u(2.90,0.);
    const auto aim=TrafficView::rate(m,u,{car},2.06);
    ASSERT_TRUE(aim);
    EXPECT_GT(*aim*sign,.35);
    car.p={-.60,sign*1.42};car.v.setZero();
    const auto side=TrafficView::rate(m,u,{car},2.08);
    ASSERT_TRUE(side);
    EXPECT_GT(*side*sign,0.);
    EXPECT_FALSE(TrafficView::rate(m,u,{car},2.65));
    car.p.x()=-1.20;
    EXPECT_FALSE(TrafficView::rate(m,u,{car},2.06));
    car.p={4.02,sign*2.1};
    EXPECT_FALSE(TrafficView::rate(m,u,{car},2.06));
  }
}

TEST(TrafficView, AnExpiredBroadReturnCanStillVetoAnInwardStepDuringOneBlindArc){
  Motion m=stationary(V2::Zero());
  m.velocity={1.6,.4,0.};
  Track car{2,10,{2.24,.20},{.6,0.},.46,2.,1.};
  const V2 onward(2.,0.);
  const auto stop=[&](double t){return TrafficView::closingBlind(m,car,onward,t,.01);};
  EXPECT_TRUE(stop(2.50));
  car.v.setZero();car.unseen=true;car.last_extent=.43;
  EXPECT_FALSE(stop(2.65));
  EXPECT_TRUE(stop(2.86));
  EXPECT_FALSE(stop(3.50));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,-onward,2.96,.01));
  EXPECT_FALSE(TrafficView::rate(m,onward,{car},2.96));
  car.last_extent=.20;EXPECT_FALSE(stop(2.96));
  car.last_extent=.43;car.hits=3;EXPECT_FALSE(stop(2.96));
  car.hits=8;car.p.y()=3.2;EXPECT_FALSE(stop(2.96));
}

TEST(TrafficView, CatchAnOccupiedApproachBeforeTheLowSectorTurnsPastIt){
  auto m=stationary(V2::Zero(),2.98);
  m.velocity={-1.84,-1.59,0.};
  m.omega.z()=2.4;
  const V2 travel(-1.98,-1.19);
  Track car{1,6,{-4.03,-3.24},V2::Zero(),.42,3.,2.5};
  auto rate=TrafficView::rate(m,travel,{car},3.03);
  ASSERT_TRUE(rate);
  EXPECT_LT(*rate,0.);
  car.hits=4;
  EXPECT_FALSE(TrafficView::rate(m,travel,{car},3.03));
  car.hits=6;
  EXPECT_FALSE(TrafficView::rate(m,normal(travel),{car},3.03));
  m.velocity*=.55;
  EXPECT_FALSE(TrafficView::rate(m,travel,{car},3.03));
}

TEST(TrafficView, KeepTheApproachInSightDuringABriefSpeedDipAtABend){
  for(double side:{-1.,1.}){
    auto m=stationary(V2::Zero(),-kPi/2+.65*side);
    m.velocity={1.46,.19*side,0.};
    m.omega.z()=2.8*side;
    const V2 step(1.58,-.42*side);
    Track car{7,7,{5.12,.40*side},{.05,.14*side},.43,2.,1.4};
    const auto aim=TrafficView::rate(m,step,{car},2.08);
    ASSERT_TRUE(aim);
    EXPECT_LT(side * (*aim),0.);
    EXPECT_FALSE(TrafficView::rate(m,normal(step),{car},2.08));
    EXPECT_FALSE(TrafficView::rate(m,step,{car},2.25));
    car.hits=3;
    EXPECT_FALSE(TrafficView::rate(m,step,{car},2.08));
    car.hits=7;
    car.p.y()=1.98*side;
    EXPECT_FALSE(TrafficView::rate(m,step,{car},2.08));
    car.p.y()=.40*side;
    car.v.x()=1.;
    EXPECT_FALSE(TrafficView::rate(m,step,{car},2.08));
  }
}

TEST(TrafficView, ArrestTheSweepWhenAFreshOncomingCarIsBehindTheSideStep){
  for(double sign:{-1.,1.}){
    auto m=stationary(V2::Zero(),-kPi/2-.14*sign);
    m.velocity={.51,-.05*sign,0.};
    m.omega.z()=2.26*sign;
    const V2 step(1.58,-.12*sign);
    Track car{8,12,{-1.12,-1.29*sign},{.52,.68*sign},.44,3.,1.};
    const auto check=[&](const std::vector<Track>& scene,double now=3.10){
      return TrafficView::outwardBrake(m,step,scene,now);
    };
    const auto brake=check({car});
    ASSERT_TRUE(brake);
    EXPECT_LT(sign * (*brake),0.);
    EXPECT_LE(std::abs(*brake),3.4);
    EXPECT_FALSE(check({car},3.25));
    EXPECT_FALSE(TrafficView::outwardBrake(m,-step,{car},3.10));
    auto other=car;other.id=9;other.p={1.,.80};
    EXPECT_FALSE(check({car,other}));
    EXPECT_FALSE(check({other,car}));
    other.p.x()=5.;
    EXPECT_TRUE(check({car,other}));
    m.omega.z()*=-1.;
    EXPECT_FALSE(check({car}));
    m.omega.z()*=-1.;
    car.v=-car.v;
    EXPECT_FALSE(check({car}));
    car.v=-car.v;
    m.velocity.head<2>()=car.v;
    EXPECT_FALSE(check({car}));
  }
}

TEST(TrafficView, BrakingAwayFromAnOccupiedGoalDoesNotTurnOffTheMeasuredCar){
  for(double side:{-1.,1.}){
    auto m=stationary(V2::Zero(),-kPi/2-.86*side);
    m.velocity={-1.31,-2.03*side,0.};
    const V2 goal(.74,-.17*side);
    Track car{23,96,{1.93,.59*side},{.13,-.05*side},.46,1.,0.};
    const auto rate=[&]{return TrafficView::brakingAtGoal(m,goal,car,1.03,-2.4*side);};
    const auto aim=rate();
    ASSERT_TRUE(aim);
    EXPECT_GT(side * (*aim),0.);
    EXPECT_LE(std::abs(*aim),2.4);
    EXPECT_FALSE(TrafficView::brakingAtGoal(m,goal,car,1.03,2.4*side));
    EXPECT_FALSE(TrafficView::brakingAtGoal(m,-goal,car,1.03,-2.4*side));
    EXPECT_FALSE(TrafficView::brakingAtGoal(m,goal,car,1.21,-2.4*side));
    m.velocity=-m.velocity;
    EXPECT_FALSE(rate());
    m.velocity*=-.14;
    EXPECT_FALSE(rate());
    m.velocity*=6.;
    car.unseen=true;
    EXPECT_FALSE(rate());
    car.unseen=false;
    car.split_axis=1;
    EXPECT_FALSE(rate());
  }
}

TEST(TrafficView, BrakeBeforeTheBlindTurnConsumesTheLastFreeShoulder){
  auto m=stationary(V2::Zero(),.32);
  m.velocity={-2.4,-.4,0.};
  m.omega.z()=-3.80;
  const V2 step(-2.5,-.55);
  Track car{1,11,{-1.55,-.98},{.68,.05},.45,7.,4.};
  const auto aim=TrafficView::rate(m,step,{car},7.1);
  ASSERT_TRUE(aim);
  EXPECT_GT(*aim,0.);
  EXPECT_FALSE(TrafficView::closingBlind(m,car,step,7.12,.016));
  EXPECT_TRUE(TrafficView::closingBlind(m,car,step,7.19,.016));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,-step,7.19,.016));
  m.velocity*=.40;
  EXPECT_FALSE(TrafficView::closingBlind(m,car,step,7.19,.016));
}

TEST(TrafficView, OnlyFarVehiclesAllowStopFeedbackAlongTheWholeChord){
  const V2 p(0.,0.),end(1.,0.);
  Track car{2,21,{4.60,.20},{-.65,0.},.46,2.,0.};
  EXPECT_TRUE(StopLoad::distant(car,p,end,2.08));
  EXPECT_FALSE(StopLoad::distant(car,p,end,2.32));
  EXPECT_FALSE(StopLoad::distant(car,p,end,1.98));
  EXPECT_FALSE(StopLoad::distant(car,p,2.*end,2.08));
  car.inbound={-2.2,0.};
  EXPECT_FALSE(StopLoad::distant(car,p,end,2.08));
  car.inbound.setZero();car.p.x()=4.10;
  EXPECT_TRUE(StopLoad::distant(car,p,p,2.08));
  EXPECT_FALSE(StopLoad::distant(car,p,end,2.08));
  EXPECT_FALSE(StopLoad::distant(car,end,p,2.08));
  car.p={-4.6,-.2};car.unseen=true;
  EXPECT_FALSE(StopLoad::distant(car,p,end,2.08));
}

TEST(TrafficView, DistantTrafficPreservesRampDampingWithoutDismissingNearMotion){
  auto m=stationary({-4.69,-3.16});
  m.velocity={0.,.66,0.};
  const V2 cmd(0.,.78);
  Track car{25,15,{-5.22,-.68},{.83,.01},.48,3.,1.};
  EXPECT_TRUE(TrafficView::dampingClear(m,cmd,{car},3.03));
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car},3.57));
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car},2.99));
  auto close=car;
  close.p=m.base.xy()+V2(.5,-.10);
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car,close},3.03));
  car.v.y()=-2.35;
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car},3.07));
  car.v.setZero();car.unseen=true;
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car},4.05));
  // A coast into the lane or toward a stationary shadow must still
  // inhibit damping. A remote patch behind both velocity vectors
  // cannot give authority to translate or invalidate heading control.
  EXPECT_FALSE(TrafficView::dampingClear(m,-cmd,{car},6.03));
  m.velocity.y()*=-1.;
  EXPECT_FALSE(TrafficView::dampingClear(m,cmd,{car},6.03));
  EXPECT_TRUE(TrafficView::dampingClear(m,-cmd,{car},6.03));
  EXPECT_FALSE(TrafficView::dampingClear(m,-cmd,{car,close},6.03));
  auto near=car;near.p.y()=-1.55;
  EXPECT_FALSE(TrafficView::dampingClear(m,-cmd,{near},6.03));
  EXPECT_FALSE(TrafficView::dampingClear(m,-cmd,{car},7.30));
  car.unseen=false;
  EXPECT_FALSE(TrafficView::dampingClear(m,-cmd,{car},6.03));
}

TEST(TrafficView, ALastCornerCannotOpenTheRecentlyObservedMovingFootprint){
  auto m=stationary({0.,0.},-kPi/2);
  m.velocity={.62,-.41,0.};
  const V2 command(2.06,-.87);
  Track car{2,21,{1.18,.67},{-.08,.48},.270,8.57,6.};
  car.moving_stamp=8.07;car.inbound={-.15,.88};
  car.span_stamp=8.17;car.span_count=5;car.observed_span={.61,.49};
  EXPECT_TRUE(TrafficView::closingBlind(m,car,command,8.96,.015));
  EXPECT_TRUE(TrafficView::rate(m,command,{car},8.96));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,-command,8.96,.015));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,command,8.62,.015));
  EXPECT_FALSE(TrafficView::closingBlind(m,car,command,9.80,.015));
  car.span_count=1;
  EXPECT_FALSE(TrafficView::closingBlind(m,car,command,8.96,.015));
  car.span_count=5;car.moving_stamp=-1.;
  EXPECT_FALSE(TrafficView::closingBlind(m,car,command,8.96,.015));
  EXPECT_DOUBLE_EQ(car.radius,.270);
  EXPECT_DOUBLE_EQ(car.stamp,8.57);
}

TEST(TrafficView, HoldARestrictedYieldViewOnlyWhileEveryNearbyHazardIsVisible){
  for(double a:{0.,1.15,-2.38}){
    auto m=stationary({0.,0.},a);
    const V2 f(-std::sin(a),std::cos(a)),side=normal(f);
    Track car{1,7,1.20*f+.16*side,-.85*f,.46,2.,1.};
    const V2 step=-.94*f+.26*side;
    auto keep=[&](const std::vector<Track>& cars){
      return TrafficView::holdYieldView(m,step,cars,2.10);
    };
    ASSERT_TRUE(keep({car}));
    EXPECT_FALSE(TrafficView::holdYieldView(m,-step,{car},2.10));
    EXPECT_FALSE(TrafficView::holdYieldView(m,step,{car},2.20));
    EXPECT_FALSE(TrafficView::holdYieldView(m,V2::Zero(),{car},2.10));
    auto other=car;other.id=3;other.p=-1.4*side;
    EXPECT_FALSE(keep({other,car}));
    other.p=-4.3*side;
    EXPECT_TRUE(keep({car,other}));
    m.omega.z()=-7.;
    EXPECT_FALSE(keep({car}));
    m.omega.z()=0.;
    car.unseen=true;EXPECT_FALSE(keep({car}));
    car.unseen=false;car.v=-car.v;
    EXPECT_FALSE(keep({car}));
  }
}

TEST(TrafficView, WatchTheThreatWhileMakingRoomToItsSide){
  auto m=stationary({0.,0.},-kPi/2);
  Track car{1,7,{1.32,.35},{.76,0.},.41,2.,1.};
  EXPECT_TRUE(TrafficView::closingBlind(m,car,V2::UnitX(),2.5,.015));
  EXPECT_FALSE(TrafficView::retreat(m,-V2::UnitY(),{car},2.05,true,2.4));
  car.v.x()=-.76;
  auto view=TrafficView::retreat(m,-V2::UnitY(),{car},2.05,true,2.4);
  ASSERT_TRUE(view);
  EXPECT_LT(*view,0.);
  EXPECT_FALSE(TrafficView::retreat(m,-V2::UnitY(),{car},2.75,true,2.4));
}

TEST(TrafficView, AnInterruptedRetreatTurnCanOnlyBrakeAnOpposingSweep){
  for(double sign:{-1.,1.}){
    const auto m=stationary({0.,0.},-kPi/2);
    const V2 step(.6,-sign);
    Track car{8,21,{.18,sign*1.58},{-.12,-sign*.86},.47,4.,1.};
    const auto decide=[&](const std::vector<Track>& tracks,double t,bool clear,double sweep){
      return TrafficView::retreat(m,step,tracks,t,clear,sweep);
    };
    const auto aimed=decide({car},4.08,true,-sign*2.4);
    ASSERT_TRUE(aimed);EXPECT_GT(sign*(*aimed),0.);
    const auto brake=decide({car},4.08,false,-sign*2.4);
    ASSERT_TRUE(brake);EXPECT_DOUBLE_EQ(*brake,0.);
    EXPECT_FALSE(decide({car},4.08,false,sign*2.4));
    EXPECT_FALSE(decide({car},4.25,false,-sign*2.4));
    auto other=car;other.id++;other.p.y()*=-1.;
    EXPECT_FALSE(decide({car,other},4.08,false,-sign*2.4));
    car.v=-car.v;
    EXPECT_FALSE(decide({car},4.08,false,-sign*2.4));
  }
}

TEST(TrafficView, ARecentlyStoppedCarCanReverseBeforeTheNextTwoScans){
  auto m=stationary({0.,0.});
  m.velocity={2.5,0.,0.};
  for(bool field:{false,true}){
    Tracker tracker;
    for(int i=0;i<9;++i){
      const double t=1.+.1*i;
      std::vector<Track> sample{{0,1,{1.50,-.80-.08*std::min(6,i)},V2::Zero(),.44,t,t}};
      tracker.match(sample,t,field);
    }
    ASSERT_EQ(tracker.tracks().size(),1u);
    const auto& car=tracker.tracks().front();
    EXPECT_TRUE(car.v.isZero());
    EXPECT_EQ(field,car.moving_stamp>=0.);
    EXPECT_EQ(field,TrafficView::reversal(m,car,{2.5,0.},1.86,.015));
    EXPECT_FALSE(TrafficView::reversal(m,car,{-1.,0.},1.86,.015));
    EXPECT_FALSE(TrafficView::reversal(m,car,{.15,0.},1.86,.015));
    // A parked track remains live through a blind arc longer than a
    // second. Reserve it until the track or its inbound memory expires.
    EXPECT_EQ(field,TrafficView::reversal(m,car,{2.5,0.},3.1,.015));
    EXPECT_FALSE(TrafficView::reversal(m,car,{2.5,0.},4.,.015));
    EXPECT_FALSE(TrafficView::reversal(m,car,{-1.,0.},3.1,.015));
  }
}

TEST(TrafficView, OnlyTwoAdvancesWithABroadTranslationRenewTheReturnLane){
  for(bool field:{false,true}) for(bool expands:{false,true}) for(double sign:{-1.,1.}){
    Tracker tracker;
    auto sample=[&](double t,double x,double width,double extent){
      std::vector<Track> scans{{0,1,{sign*x,0.},V2::Zero(),extent,t,t}};
      auto& d=scans.front();
      d.strip={d.p-V2(width,.25),d.p+V2(width,.25),80};
      d.measured=d.box={d.strip.low,d.strip.high,1};
      tracker.match(scans,t,field);
    };
    for(int i=0;i<=12;++i) sample(.1*i,.09*i,.30,.46);
    const double old=tracker.tracks().front().moving_stamp;
    ASSERT_EQ(field,old>=0.);
    // First exposure sees only the top edge. The following two
    // silhouettes grow. A fourth exposure can provide two actual edges.
    sample(2.8,2.43,.10,.21);
    sample(2.9,2.44,.23,.40);
    sample(3.0,2.57,.30,.46);
    ASSERT_EQ(tracker.tracks().size(),1u);
    EXPECT_DOUBLE_EQ(tracker.tracks().front().moving_stamp,old);
    sample(3.1,2.62,expands?.35:.30,.46);
    const double stamp=field && !expands?3.1:old;
    EXPECT_DOUBLE_EQ(tracker.tracks().front().moving_stamp,stamp);
    // Subsequent stationary views neither create nor extend motion.
    for(int i=1;i<=8;++i) sample(3.1+.1*i,2.62,expands?.35:.30,.46);
    const auto& car=tracker.tracks().front();
    EXPECT_DOUBLE_EQ(car.moving_stamp,stamp);
    EXPECT_EQ(field && !expands,car.returnSweep(car.stamp).norm()>.4);
    EXPECT_TRUE(car.returnSweep(5.30).isZero());
  }
}

TEST(Planner, ReacquisitionDoesNotEraseOrIndefinitelyRefreshTheReturnLane){
  auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner field(w,cfg),usual(w,{});
  for(double s:{-1.,1.}){
    Track car{1,20,{s*.70,0.},V2::Zero(),.43,3.0,.5};
    car.inbound={s*.78,0.};car.moving_stamp=1.73;
    const V2 start(-s*2.5,1.4),inside(-s*.49,.54);
    EXPECT_TRUE(usual.plan(start,inside,{car},3.1).valid());
    EXPECT_EQ(field.plan(start,inside,{car},3.1).error,"GOAL_OCCUPIED");
    EXPECT_TRUE(field.plan(inside,start,{car},3.1).valid());
    EXPECT_EQ(field.plan(inside,car.p,{car},3.1).error,"GOAL_OCCUPIED");
    car.stamp=4.;
    EXPECT_TRUE(field.plan(start,inside,{car},4.).valid());
    EXPECT_EQ(field.plan(start,car.p,{car},4.).error,"GOAL_OCCUPIED");
    car.stamp=3.;
    car.unseen=true;
    EXPECT_TRUE(car.returnSweep(3.1).isZero());
    car.unseen=false;
    car.v=car.inbound;
    EXPECT_TRUE(car.returnSweep(3.1).isZero());
  }
}

TEST(Planner, FutureGoalMayOpenWhileTheReachableReverseLaneStillVetoesBraking){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  for(double s:{-1.,1.}){
    const V2 far(-2.4,0.),near(-1.15,-.25*s),goal(0.,-.25*s);
    Track car{1,35,{0.,.70*s},V2::Zero(),.45,4.8,1.};
    car.quiet=5;car.inbound={0.,.70*s};car.moving_stamp=3.;
    car.last_measurement=car.p;
    car.box=car.measured={car.p-V2(.29,.26),car.p+V2(.29,.26),7};
    car.edges={car.measured,car.measured,4.7,4.8};
    ASSERT_TRUE(car.observedStop(4.85));
    EXPECT_TRUE(planner.plan(far,goal,{car},4.85).valid());
    EXPECT_EQ(planner.plan(near,goal,{car},4.85).error,"GOAL_OCCUPIED");
    EXPECT_EQ(planner.plan(far,car.p,{car},4.85).error,"GOAL_OCCUPIED");
    EXPECT_TRUE(TrafficView::reversal(stationary(near),car,{1.9,0.},4.85,.015));
    EXPECT_FALSE(TrafficView::reversal(stationary(near),car,{-1.,0.},4.85,.015));
    car.edges.older.observations=0;
    EXPECT_EQ(planner.plan(far,goal,{car},4.85).error,"GOAL_OCCUPIED");
    EXPECT_TRUE(planner.plan(far,goal,{car},5.16).valid());
  }
}

TEST(TrafficView, StandOutsideEveryFutureExtentOfAnObservedReversal){
  for(double sign:{-1.,1.}) for(double speed:{.48,.74,1.1}){
    const V2 at(-.84,-1.78*sign),goal(.87,.0);
    Track car{1,32,V2::Zero(),V2::Zero(),.46,4.82,1.};
    car.quiet=5;car.inbound={0.,speed*sign};car.moving_stamp=3.;
    car.box=car.measured={V2::Constant(-.27),V2::Constant(.27),8};
    car.edges={car.measured,car.measured,4.72,4.82};
    for(double t=4.82;t<5.15;t+=.02){
      const double limit=car.remainingReturn(t);
      ASSERT_GT(limit,.0);
      for(double h=t;h<5.15;h+=.005)
        EXPECT_LE(car.returnSweep(h).norm(),limit+1.e-9);
    }
    const auto step=CrossingWatch::pick(at,goal,{car},4.90);
    ASSERT_TRUE(step);
    EXPECT_GT(step->stop.x(),at.x()+.12);
    EXPECT_GT(sign*(step->stop.y()-at.y()),.05);
    for(int i=0;i<=20;++i){
      const V2 p=at+.05*i*(step->stop-at);
      for(double t=4.90;t<5.15;t+=.01){
        const V2 end=car.p+car.returnSweep(t);
        EXPECT_GE((p-end).norm(),kRadius+car.radius+.199);
      }
    }
    car.edges.older.observations=0;
    const auto old=CrossingWatch::pick(at,goal,{car},4.90);
    ASSERT_TRUE(old);
    EXPECT_TRUE(old->stop.isApprox(at));
    EXPECT_EQ(car.remainingReturn(5.16),0.);
  }
}

TEST(TrafficView, AStationaryEndOfTheLaneRequiresFreshUncroppedEvidence){
  const V2 start(-1.9,0.),goal(1.,.3);
  Track car{1,35,{0.,-.32},V2::Zero(),.46,4.2,1.};
  car.quiet=5;car.inbound={0.,.70};car.moving_stamp=3.;
  car.last_measurement=car.p;
  car.box=car.measured={car.p-V2(.29,.26),car.p+V2(.29,.26),7};
  car.edges={car.measured,car.measured,4.1,4.2};
  const auto stays=[&](const Track& o,double t=4.29){
    EXPECT_FALSE(o.observedStop(t));
    EXPECT_GT(o.returnSweep(t).norm(),.5);
    EXPECT_TRUE(CrossingWatch::pick(start,goal,{o},t));
  };
  ASSERT_TRUE(car.observedStop(4.29));
  EXPECT_GT(car.returnSweep(4.29).norm(),.5);
  EXPECT_TRUE(CrossingWatch::pick(start,goal,{car},4.29));
  // Remain outside even the far corner of a delayed reversal. A
  // clipped or stale exposure cannot advance the staging point.
  for(double s:{-1.,1.}){
    auto turn=car;
    turn.inbound*=s;
    const V2 q=turn.p+V2(-1.24,-1.80*s),finish=turn.p+V2(.87,0.);
    const auto stage=CrossingWatch::pick(q,finish,{turn},4.29);
    ASSERT_TRUE(stage);
    EXPECT_GT(stage->stop.x(),q.x()+.10);
    EXPECT_NEAR(stage->stop.y(),q.y(),1.e-7);
    const V2 tail=turn.p-turn.inbound.normalized()*Track::max_return;
    EXPECT_GE((stage->stop-tail).norm(),kRadius+turn.radius+.235);
    auto blind=CrossingWatch::pick(q,finish,{turn},4.41);
    ASSERT_TRUE(blind);
    EXPECT_TRUE(blind->stop.isApprox(q));
    EXPECT_FALSE(CrossingWatch::pick(q,finish,{turn},5.16));
  }
  stays(car,4.45);
  auto c=car;c.brake_hint={0.,.24};stays(c);
  c=car;c.moving_stamp=3.22;stays(c);
  c=car;c.measured.observations=5;stays(c);
  c=car;c.edges.previous.low.y()+=.07;stays(c);
  c=car;c.edges.older.observations=0;stays(c);
  c=car;c.edges.end-=.1;stays(c);
  c=car;c.departing=1;stays(c);
}

TEST(CrossingQueue, ASoftDetourCannotReplaceTheObservedShoulder){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner field(w,cfg),plain(w,{});
  Track car{1,18,V2::Zero(),V2(.62,0.),.47,2.,1.};
  const V2 a(1.40,1.27),b(.38,1.27),goal(0.,-.91);
  const auto leg=field.crossingStep(a,b,goal,{car},2.04);
  ASSERT_TRUE(leg.valid());
  EXPECT_TRUE(leg.yielding);
  EXPECT_NEAR(leg.points.back().s,(b-a).norm(),.001);
  EXPECT_FALSE(plain.crossingStep(a,b,goal,{car},2.04).valid());
  EXPECT_FALSE(field.crossingStep(a,b,goal,{},2.04).valid());
  EXPECT_FALSE(field.crossingStep(a,goal,goal,{car},2.04).valid());
  car.p=b;
  EXPECT_FALSE(field.crossingStep(a,b,goal,{car},2.04).valid());
}

TEST(CrossingWatch, WatchAShortCrossingFromTheSafeSideWithoutBlockingAnEscape){
  auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  for(double s:{-1.,1.}){
    const V2 from(-1.9*s,0.),goal(s,.3);
    Track car{1,12,{0.,-.32},{0.,.72},.45,3.1,1.};
    car.inbound=car.v;car.moving_stamp=3.;
    auto view=CrossingWatch::pick(from,goal,{car},3.2);
    ASSERT_TRUE(view);
    EXPECT_LT(s*view->stop.x(),-1.14);
    EXPECT_GT(s*view->stop.x(),-1.24);
    auto leg=planner.plan(from,view->stop,{car},3.2);
    ASSERT_TRUE(leg.valid());
    ASSERT_TRUE(planner.plan(view->stop,view->stop,{car},3.2).valid());
    EXPECT_TRUE(view->rate(stationary(view->stop)));
    EXPECT_FALSE(CrossingWatch::pick({-s*.76,0.},goal,{car},3.2));
    EXPECT_FALSE(CrossingWatch::pick(from,from+V2(0.,1.6),{car},3.2));
    EXPECT_FALSE(CrossingWatch::pick(from,goal,{car},4.));
    car.v.setZero();car.stamp=4.;
    EXPECT_TRUE(CrossingWatch::pick(from,goal,{car},4.15));
    EXPECT_TRUE(CrossingWatch::pick(from,goal,{car},4.6));
    EXPECT_FALSE(CrossingWatch::pick(from,goal,{car},5.2));
    car.unseen=true;
    EXPECT_FALSE(CrossingWatch::pick(from,goal,{car},4.15));
  }
}

TEST(ParkingView, ObserveBothEndsOfAClosingStripWithoutOpeningTheParkedBox){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k);
    const auto sample=[&](double t,double movement,double clip){
      Track car{1,23,V2::Zero(),V2::Zero(),.42,t,1.};
      car.strip={V2(-.26,-.26)+movement*axis,V2(.26,.26)+movement*axis,18};
      car.strip.high[1-k]-=clip;
      return car;
    };
    ParkingStrip strip;
    const V2 p=V2::Zero();
    EXPECT_EQ(strip.observe(sample(4.,0.,.05),axis,.268,p).speed,0.);
    EXPECT_EQ(strip.observe(sample(4.1,.019,.2),axis,.268,p).speed,0.);
    const auto measured=sample(4.2,.065,.34);
    auto copy=strip;
    const auto event=strip.observe(measured,axis,.268,p);
    EXPECT_NEAR(event.speed,.325,1.e-7);
    EXPECT_NEAR(event.advance,.057,1.e-7);
    EXPECT_FALSE(measured.shapeKnown());
    for(int variant=0;variant<6;++variant){
      auto test=copy;
      auto o=measured;
      if(variant==0) o.strip.low[1-k]+=.045;
      if(variant==1) o.strip.observations=7;
      if(variant==2) o.split_axis=1-k;
      if(variant==3) o.stamp=4.38;
      if(variant==4) (sign>0?o.strip.low:o.strip.high)[k]-=.042*sign;
      if(variant==5) o=sample(4.2,.014,.34);
      EXPECT_EQ(test.observe(o,axis,.268,p).speed,0.);
    }
  }
}

TEST(ParkingView, OnlyKeepTheStoppingYawIfItAlsoKeepsTheParkedCarInView){
  for(double sign:{-1.,1.}){
    const Goal goal{{.34*sign,0.},0.};
    Track car{2,26,{.38*sign,.84},V2::Zero(),.45,4.81,1.};
    car.quiet=5;
    auto m=stationary(V2::Zero(),-.11*sign);
    m.velocity.x()=1.24*sign;m.omega.z()=2.16*sign;
    const auto rate=ParkingView::interruptedStop(m,goal,{car},4.92);
    ASSERT_TRUE(rate);
    EXPECT_LT(*rate*sign,-.1);
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{car,car},4.92));
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{car},5.05));
    EXPECT_FALSE(ParkingView::interruptedStop(m,{goal.p,kPi},{car},4.92));
    auto other=car;
    other.p.y()*=-1;
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{other},4.92));
    other=car;other.departing=1;
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{other},4.92));
    other=car;other.inbound={.8,0.};other.moving_stamp=4.;
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{other},4.92));
    m.velocity.setZero();
    EXPECT_FALSE(ParkingView::interruptedStop(m,goal,{car},4.92));
  }
}

TEST(ParkingView, DenseSideMotionCanPrecedeTheUnionOfParkedReturns){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=double(sign)*V2::Unit(k);
    auto sample=[&](double t,double front,double back){
      Track o{3,40,V2::Zero(),V2::Zero(),.44,t,1.};
      o.strip={V2::Constant(-.26),V2::Constant(.26),220};
      (sign==1?o.strip.high:o.strip.low)[k]=sign*front;
      (sign==1?o.strip.low:o.strip.high)[k]=sign*back;
      return o;
    };
    ParkingStrip s;
    const V2 p=V2::Zero();
    EXPECT_EQ(s.observe(sample(2.,.237,-.257),axis,.270,p).speed,0.);
    EXPECT_EQ(s.observe(sample(2.1,.244,-.241),axis,.270,p).speed,0.);
    ParkingStrip early;
    EXPECT_EQ(early.observe(sample(2.,.237,-.250),axis,.270,p).speed,0.);
    EXPECT_EQ(early.observe(sample(2.1,.243,-.246),axis,.270,p).speed,0.);
    EXPECT_GT(early.observe(sample(2.2,.268,-.239),axis,.270,p).speed,0.);
    for(int variant=0;variant<4;++variant){
      ParkingStrip cropped;
      EXPECT_EQ(cropped.observe(sample(2.,.245,-.270),axis,.260,p).speed,0.);
      EXPECT_EQ(cropped.observe(sample(2.1,.258,variant==1?-.266:-.251),axis,.260,p).speed,0.);
      auto third=sample(2.2,.270,variant==2?-.238:-.219);
      if(variant==3){third.strip.high[1-k]+=.005;third.strip.low[1-k]+=.005;}
      EXPECT_EQ(cropped.observe(third,axis,.260,p).speed>0.,variant==0);
    }
    for(int variant=0;variant<8;++variant){
      auto test=s;
      auto car=sample(2.2,.268,-.228);
      if(variant==1) car.strip.observations=175;
      if(variant==2){
        car.strip.high[1-k]+=.010;
        car.strip.low[1-k]+=.010;
      }
      if(variant==3) car=sample(2.2,.268,-.262);
      if(variant==4) car=sample(2.2,.250,-.228);
      if(variant==5) car.stamp=2.32;
      if(variant==6) car.split_axis=k;
      const auto change=test.observe(car,axis,.270,variant==7?.02*axis:p);
      if(variant==0){
        EXPECT_NEAR(change.advance,.020,1.e-7);
        EXPECT_NEAR(change.speed,.20,1.e-7);
      } else EXPECT_EQ(change.speed,0.);
    }
  }
}

TEST(ParkingStrip, ANarrowingCropNeedsBothClosingEndsAndAFixedSide){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    const V2 axis=sign*V2::Unit(k),origin=V2::Zero();
    const auto sample=[&](double t,double width,double front,double back){
      Track o{3,28,origin,origin,.46,t,1.};
      o.strip.observations=550;
      (sign>0?o.strip.high:o.strip.low)[k]=sign*front;
      (sign>0?o.strip.low:o.strip.high)[k]=sign*back;
      (side>0?o.strip.high:o.strip.low)[1-k]=side*.31;
      (side>0?o.strip.low:o.strip.high)[1-k]=side*(.31-width);
      return o;
    };
    ParkingStrip seed;
    EXPECT_EQ(seed.observe(sample(2.,.310,.249,-.230),axis,.265,origin).speed,0.);
    EXPECT_EQ(seed.observe(sample(2.1,.256,.260,-.247),axis,.265,origin).speed,0.);
    auto valid=seed;
    const auto o=sample(2.2,.171,.274,-.226);
    const auto warning=valid.observe(o,axis,.265,origin);
    EXPECT_NEAR(warning.speed,.35,1.e-6);
    EXPECT_NEAR(warning.advance,.024,1.e-6);
    EXPECT_EQ(valid.observe(o,axis,.265,origin).speed,0.);
    for(int kcase=0;kcase<8;++kcase){
      auto guard=seed;
      auto changed=o;
      if(kcase==0) changed=sample(2.2,.171,.274,-.240);
      if(kcase==1) changed=sample(2.2,.171,.264,-.226);
      if(kcase==2) changed=sample(2.2,.31,.274,-.226);
      if(kcase==3) changed.strip.observations=75;
      if(kcase==4) changed.split_axis=k;
      if(kcase==5) changed.stamp=2.4;
      if(kcase==6) changed.unseen=true;
      if(kcase==7) (side>0?changed.strip.high:changed.strip.low)[1-k]+=.02;
      EXPECT_EQ(guard.observe(changed,axis,.265,origin).speed,0.);
    }
  }
}

TEST(ParkingStrip, ReopeningCropRequiresAdvancingEdgesAndCentroid){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),origin=V2::Zero();
    const auto sample=[&](double t,double front,double back){
      Track o{3,28,origin,origin,.46,t,1.};
      o.strip={V2::Constant(-.19),V2::Constant(.17),420};
      (sign==1?o.strip.high:o.strip.low)[k]=sign*front;
      (sign==1?o.strip.low:o.strip.high)[k]=sign*back;
      return o;
    };
    ParkingStrip seed;
    EXPECT_EQ(seed.observe(sample(2.,.241,-.248),axis,.246,origin).speed,0.);
    EXPECT_EQ(seed.observe(sample(2.1,.252,-.263),axis,.246,origin).speed,0.);
    for(int mode=0;mode<7;++mode){
      auto guard=seed;
      auto o=sample(2.2,mode==1?.260:.274,mode==2?-.250:-.215);
      o.last_step=mode==3?V2::Zero().eval():V2(.035*axis);
      o.last_measurement=(mode==4?.012:.03)*axis;
      if(mode==5) o.strip.observations=182;
      if(mode==6) o.split_axis=k;
      EXPECT_EQ(guard.observe(o,axis,.246,origin).speed>0.,mode==0);
    }
  }
}

TEST(ParkingHandoff, ACoherentSmallAdvancePostponesRelease){
  for(int k:{0,1}) for(int sign:{1,-1}){
    Track car{4,24,V2::Zero(),V2::Zero(),.45,4.,1.};
    const ParkedApproach face{4,k,sign};
    car.quiet=8;
    car.measured=car.box={V2::Constant(-.30),V2::Constant(.30),7};
    car.strip={V2::Constant(-.27),V2::Constant(.27),970};
    ParkingHandoff handoff;
    for(int i=0;i<4;++i){
      car.stamp=4.+i*.10;
      EXPECT_EQ(handoff.stationary(face,car,4.,car.stamp+.03),i==3);
    }
    car.strip.low[k]+=.009*sign;car.strip.high[k]+=.008*sign;
    car.last_step[k]=.008*sign;
    car.stamp=4.4;
    EXPECT_FALSE(handoff.stationary(face,car,4.,4.43));
    EXPECT_FALSE(handoff.stationary(face,car,4.,4.46));
    EXPECT_FALSE(car.departing);
  }
}

TEST(ParkingRefuge, ClearTheNearSideOfOnlyALiveStationaryFace){
  for(int k:{0,1}) for(int sign:{1,-1}) for(int side:{1,-1}){
    const V2 axis=sign*V2::Unit(k),out=side*V2::Unit(1-k);
    Track car{4,24,V2::Zero(),V2::Zero(),.45,4.,1.};
    car.quiet=8;
    car.measured=car.box={V2::Constant(-.30),V2::Constant(.30),7};
    V2 p=.96*axis+.50*out,goal=.72*axis+.3*out;
    const auto choice=ParkingRefuge::pick(p,goal,car,4.12);
    ASSERT_TRUE(choice);
    EXPECT_GT(choice->step.dot(out),.40);
    EXPECT_NEAR(choice->step.dot(axis),0.,1.e-8);
    EXPECT_GT((p-choice->look).dot(axis),.55);
    EXPECT_FALSE(ParkingRefuge::pick(p,goal,car,4.25));
    EXPECT_FALSE(ParkingRefuge::pick(.96*axis,goal,car,4.04));
    EXPECT_FALSE(ParkingRefuge::pick(.96*axis+1.11*out,goal,car,4.04));
    car.departing=true;
    EXPECT_FALSE(ParkingRefuge::pick(p,goal,car,4.12));
  }
}

TEST(ParkingHandoff, OnlyAVisibleNeighbourWithStationaryEndsCanReleaseControl){
  for(int k:{0,1}) for(int sign:{1,-1}){
    ParkedApproach face{3,k,sign};
    Track o{3,41,{0.,0.},V2::Zero(),.45,4.,1.};
    o.quiet=5;
    o.box=o.measured={V2::Constant(-.31),V2::Constant(.31),9};
    o.strip={V2::Constant(-.29),V2::Constant(.29),227};
    ParkingHandoff handoff;
    EXPECT_FALSE(handoff.stationary(face,o,4.01,4.10));
    for(int i=1;i<=3;++i){
      o.stamp=4.+.1*i;
      EXPECT_FALSE(handoff.stationary(face,o,4.01,o.stamp+.06));
    }
    o.stamp=4.4;
    EXPECT_TRUE(handoff.stationary(face,o,4.01,4.46));
    for(int i=0;i<7;++i){
      auto check=handoff;
      Track q=o;
      q.stamp=4.5;
      if(i==0) q.strip.low[1-k]=-.125;
      if(i==1) q.strip.low[k]+=.031;
      if(i==2) q.unseen=true;
      if(i==3) q.brake_hint[k]=.33;
      if(i==4) q.id++;
      if(i==5) q.split_axis=k;
      EXPECT_FALSE(check.stationary(face,q,4.01,i==6?4.80:4.58));
    }
    o.stamp=4.5;
    EXPECT_FALSE(handoff.stationary(face,o,4.45,4.58));
  }
}

TEST(ParkingHandoff, PartialSweepCanTrackBothEndsButCannotReleaseTheVehicle){
  Track car{4,24,V2::Zero(),V2::Zero(),.45,4.,1.};
  const ParkedApproach face{4,1,1};
  car.quiet=8;
  car.measured=car.box={V2::Constant(-.30),V2::Constant(.30),7};
  car.strip={V2(-.29,-.25),V2(-.02,.25),240};
  ParkingHandoff handoff;
  for(int i=0;i<6;++i){
    car.stamp=4.+i*.1;
    EXPECT_FALSE(handoff.stationary(face,car,4.,car.stamp+.05));
  }
  car.stamp=4.6;car.strip.high.x()=.28;
  EXPECT_TRUE(handoff.stationary(face,car,4.,4.66));
  car.stamp=4.7;car.strip.low.y()+=.033;
  EXPECT_FALSE(handoff.stationary(face,car,4.,4.76));
}

TEST(ParkingHandoff, SquareViewNeedsTwoStableCornersAndExtraSeparation){
  for(int k:{0,1}) for(int sign:{1,-1}){
    const ParkedApproach face{4,k,sign};
    Track car{4,32,V2::Zero(),V2::Zero(),.45,4.,1.};
    car.quiet=8;
    car.measured=car.box={V2::Constant(-.31),V2::Constant(.31),12};
    car.strip={V2::Constant(-.30),V2::Constant(.30),1700};
    (sign>0?car.strip.low:car.strip.high)[k]=sign*.22;
    const V2 n=sign*V2::Unit(k),side=V2::Unit(1-k),p=.86*n;
    HeadOnDwell dwell;
    for(int i=0;i<5;++i){
      car.stamp=4.+.10*i;
      EXPECT_EQ(dwell.stationary(face,car,p,4.,car.stamp+.04),i==4);
      EXPECT_EQ(dwell.stationary(face,car,p,4.,car.stamp+.08),i==4);
    }
    for(int i=0;i<14;++i){
      auto check=dwell;
      auto q=car;
      q.stamp=4.5;
      V2 at=p;
      if(i==0) q.unseen=true;
      if(i==1) q.moving_stamp=3.9;
      if(i==2) q.brake_hint[k]=sign*.03;
      if(i==3) q.last_step[k]=sign*.021;
      if(i==4) q.strip.low[1-k]+=.025;
      if(i==5) q.strip.high[1-k]-=.16;
      if(i==6) q.strip.observations=350;
      if(i==7) q.split_axis=1-k;
      if(i==8){q.strip.low+=.012*n;q.strip.high+=.012*n;}
      if(i==9) at+=.15*side;
      if(i==10) at-=.06*n;
      if(i==11) q.stamp=4.57;
      EXPECT_FALSE(check.stationary(face,q,at,i==12?4.20:4.,q.stamp+(i==13?.19:.04)));
      q.stamp=4.6;
      EXPECT_FALSE(check.stationary(face,q,p,4.,4.63));
    }
  }
}

TEST(ParkingHandoff, ChangingRangeCanConfirmTheFrontButNeverReplaceTheRestDwell){
  for(int k:{0,1}) for(int sign:{1,-1}){
    const V2 n=sign*V2::Unit(k),side=V2::Unit(1-k);
    const ParkedApproach face{4,k,sign};
    Track car{4,32,V2::Zero(),V2::Zero(),.45,4.,1.};
    car.quiet=8;
    car.measured=car.box={V2::Constant(-.31),V2::Constant(.31),5};
    car.strip={V2::Constant(-.30),V2::Constant(.30),1650};
    (sign>0?car.strip.low:car.strip.high)[k]=sign*.22;
    const V2 p=.88*n;
    ApproachFace history,still;
    HeadOnDwell head,control;
    for(int i=0;i<=16;++i){
      car.stamp=4.+.10*i;
      const V2 at=p+.02*std::max(0,11-i)*n;
      history.observe(face,car,at,car.stamp+.04);
      still.observe(face,car,p,car.stamp+.04);
      EXPECT_FALSE(still.matches(face,car,p));
      if(i<12) continue;
      ASSERT_TRUE(history.matches(face,car,p));
      EXPECT_FALSE(control.stationary(face,car,p,5.16,car.stamp+.04));
      EXPECT_EQ(head.stationary(face,car,p,5.16,car.stamp+.04,&history),i==16);
      EXPECT_EQ(head.stationary(face,car,p,5.16,car.stamp+.07,&history),i==16);
    }
    for(int i=0;i<11;++i){
      auto saved=history;
      Track other=car;
      other.stamp+=.10;
      EXPECT_FALSE(saved.matches(face,other,p));
      if(i==0) other.strip.observations=600;
      if(i==1) other.strip.low+=.025*side;
      if(i==2) other.measured.observations=4;
      if(i==3) other.moving_stamp=other.stamp-.40;
      if(i==4) other.unseen=true;
      if(i==5) other.split_axis=0;
      if(i==6) other.brake_hint=.1*n;
      if(i==7) other.id++;
      if(i==8) other.stamp+=.11;
      if(i==9) other.strip.high+=.023*n;
      const V2 at=i==10?p-.05*n:p;
      saved.observe(face,other,at,other.stamp+.04);
      EXPECT_FALSE(saved.matches(face,other,at))<<i;
    }
  }
}

TEST(ParkingHandoff, RemoteReservationVetoesReleaseWithoutErasingObservedFront){
  const ParkedApproach face{4,1,-1};
  Track car{4,32,V2::Zero(),V2::Zero(),.45,4.,1.};
  car.quiet=8;
  car.measured=car.box={V2::Constant(-.31),V2::Constant(.31),12};
  car.strip={V2(-.30,-.30),V2(.30,-.22),1700};
  const V2 p(0.,-.86);
  for(int kind=0;kind<6;++kind){
    Track other{8,8,V2(0.,-6.1),V2::Zero(),.47,1.5,1.};
    other.unseen=true;
    if(kind==1) other.unseen=false;
    if(kind==2) other.p.y()=-2.;
    if(kind==3) other.id=4;
    if(kind==4) other.radius=NAN;
    if(kind==5) other.stamp=6.;
    ApproachFace history;
    HeadOnDwell guard;
    for(int i=0;i<8;++i){
      car.stamp=4.+.10*i;
      EXPECT_FALSE(guard.ready(face,{other,car},p,4.,car.stamp+.03,history));
    }
    car.stamp=4.8;
    EXPECT_EQ(guard.ready(face,{car},p,4.,4.84,history),kind==0);
    car.stamp=4.9;
    car.strip.low.y()-=.032;
    EXPECT_FALSE(guard.ready(face,{car},p,4.,4.94,history));
  }
}

TEST(ParkingHandoff, CountFiveFreshFrontalScansSinceTheLastRestBegan){
  const ParkedApproach face{4,1,-1};
  Track car{4,32,V2::Zero(),V2::Zero(),.45,4.,1.};
  car.quiet=8;
  car.measured=car.box={V2::Constant(-.31),V2::Constant(.31),12};
  car.strip={V2(-.30,-.30),V2(.30,-.22),1700};
  const V2 p(0.,-.86);
  HeadOnDwell dwell;
  // The first scan arrived after stopping but was taken while rolling.
  EXPECT_FALSE(dwell.stationary(face,car,p,4.03,4.06));
  for(int i=1;i<=4;++i){
    car.stamp=4.+i*.1;
    EXPECT_FALSE(dwell.stationary(face,car,p,4.03,car.stamp+.06));
  }
  // A brief heading correction starts an independent interval of rest.
  for(int i=5;i<=9;++i){
    car.stamp=4.+i*.1;
    EXPECT_EQ(dwell.stationary(face,car,p,4.48,car.stamp+.05),i==9);
  }
}

TEST(ParkingHandoff, ReturnToTheFaceAfterLookingBackAtTheExit){
  ParkingHandoff guard;
  EXPECT_FALSE(guard.reacquired(2.8,.12,true));
  EXPECT_FALSE(guard.reacquired(2.7,-.52,true));
  EXPECT_FALSE(guard.reacquired(2.35,-.71,false));
  EXPECT_FALSE(guard.reacquired(2.25,.65,false));
  EXPECT_FALSE(guard.reacquired(2.46,-.89,true)); // losing the side when homing
  EXPECT_FALSE(guard.reacquired(2.52,-.48,true));
  EXPECT_TRUE(guard.reacquired(2.57,.18,true));
  EXPECT_TRUE(guard.reacquired(2.7,.24,true));
  EXPECT_FALSE(guard.reacquired(2.7,.24,false));
  EXPECT_FALSE(guard.reacquired(3.2,.24,true));
  EXPECT_FALSE(guard.reacquired(2.7,.24,true));
}

TEST(ParkingHandoff, AReappearingFaceNeedsTwoIndependentStationaryViews){
  ParkingHandoff h;
  h.first=5.;h.last=5.3;
  EXPECT_FALSE(h.confirmReturn(true,2.653));
  EXPECT_FALSE(h.confirmReturn(true,2.653)); // another control tick
  h.last=5.4;
  EXPECT_FALSE(h.confirmReturn(true,2.667)); // a newly advancing face
  h.last=5.5;
  EXPECT_FALSE(h.confirmReturn(true,2.690));
  h.last=5.6;
  EXPECT_TRUE(h.confirmReturn(true,2.692));
  EXPECT_TRUE(h.confirmReturn(true,2.692));
  EXPECT_FALSE(h.confirmReturn(false,0.));
  h.last=5.7;
  EXPECT_FALSE(h.confirmReturn(true,-1.1));
  h.last=5.8;
  EXPECT_TRUE(h.confirmReturn(true,-1.099));
  h.last=6.1;
  EXPECT_FALSE(h.confirmReturn(true,-1.099));
  h.first=6.15;h.last=6.2;
  EXPECT_FALSE(h.confirmReturn(true,-1.099));
  EXPECT_FALSE(h.confirmReturn(true,NAN));
}

TEST(ParkingStrip, FastDepartureNeedsBothEndsACentreAndACommonEdge){
  for(int k:{0,1}) for(int sign:{1,-1}) for(int mode=0;mode<6;++mode){
    const V2 axis=sign*V2::Unit(k);
    Track o{2,48,V2::Zero(),V2::Zero(),.45,2.,1.};
    o.strip={V2::Constant(-.25),V2::Constant(.25),1420};
    ParkingStrip guard;
    const auto sample=[&](){return guard.observe(o,axis,.265,V2::Zero()).speed;};
    // A small opening of the crop keeps this separate from the
    // existing monotonically advancing three-scan case.
    o.strip.low+=.009*axis;o.strip.high+=.009*axis;
    EXPECT_EQ(sample(),0.);
    o.strip.low-=.009*axis;o.strip.high-=.009*axis;
    o.stamp+=.10;EXPECT_EQ(sample(),0.);
    o.stamp+=.10;
    o.last_measurement=o.last_step=.033*axis;
    o.strip.low+=.034*axis;o.strip.high+=.034*axis;
    if(mode==1) o.last_measurement.setZero();
    if(mode==2) o.last_step.setZero();
    if(mode==3) o.strip.low-=.034*axis;
    if(mode==4) o.strip.high-=.034*axis;
    if(mode==5){o.strip.low[1-k]+=.018;o.strip.high[1-k]+=.018;}
    EXPECT_EQ(sample()>0.,mode==0);
  }
}

TEST(ParkingView, HoldOnlyTwoMoreScansOnACroppedSidewaysStep){
  for(int axis:{0,1}){
    ParkedApproach face{3,axis,1};
    Track car{3,31,{0.,0.},V2::Zero(),.41,4.1,1.};
    car.quiet=5;car.anchor_radius=.47;car.last_extent=.378;
    car.brake_hint[1-axis]=-.61;
    car.measured=car.box={V2(-.30,-.26),V2(.30,.26),8};
    ParkingRecheck hold;
    ASSERT_TRUE(hold.hold(face,car,4.16));
    EXPECT_TRUE(hold.hold(face,car,4.18));
    auto copy=hold;
    EXPECT_FALSE(copy.hold(face,car,4.28));
    auto other=car;other.id=4;copy=hold;
    EXPECT_FALSE(copy.hold(face,other,4.18));
    other=car;other.brake_hint[axis]=.34;copy=hold;
    EXPECT_FALSE(copy.hold(face,other,4.15));
    other=car;other.departing=1;copy=hold;
    EXPECT_FALSE(copy.hold(face,other,4.15));
    other=car;other.last_extent=.468;copy={};
    EXPECT_FALSE(copy.hold(face,other,4.16));
    car.stamp=4.2;car.brake_hint.setZero();
    EXPECT_TRUE(hold.hold(face,car,4.22));
    EXPECT_TRUE(hold.hold(face,car,4.29));
    car.stamp=4.3;
    EXPECT_FALSE(hold.hold(face,car,4.32));
    EXPECT_LT(hold.first,0.);
  }
}

TEST(ParkingView, AReopeningSilhouetteCanOnlyRequestAStationaryRecheck){
  for(int k:{0,1}) for(double sign:{-1.,1.}){
    const int side=1-k;
    ParkedApproach face{3,k,1};
    Track o{3,51,{0.,0.},V2::Zero(),.45,4.1,1.};
    o.quiet=8;o.anchor_radius=.45;o.last_extent=.44;
    o.brake_hint[side]=sign*.29;o.last_step[side]=sign*.033;
    o.measured=o.box={V2(-.32,-.32),V2(.32,.32),47};
    o.edges.begin=4.;o.edges.end=o.stamp;
    o.edges.older={V2(-.23,-.23),V2(.23,.23),1};
    auto& now=o.edges.previous;now=o.edges.older;
    (sign>0.?now.high:now.low)[side]+=sign*.067;
    o.strip=now;o.strip.observations=250;
    const auto request=[&]{return ParkingRecheck{}.hold(face,o,4.15);};
    ASSERT_TRUE(request());
    o.strip.observations=7;EXPECT_FALSE(request());o.strip.observations=250;
    now.high[k]+=.025;EXPECT_FALSE(request());now.high[k]-=.025;
    o.last_step[side]*=-1.;EXPECT_FALSE(request());o.last_step[side]*=-1.;
    o.edges.begin-=.3;EXPECT_FALSE(request());o.edges.begin=4.;
    (sign>0.?now.low:now.high)[side]+=sign*.028;EXPECT_FALSE(request());
  }
}

TEST(ParkingView, TwoExpansionsWithAStableNearCornerCanDeferButNeverRelease){
  for(int k:{0,1}) for(int normal:{-1,1}) for(int sign:{-1,1}){
    const int s=1-k;
    const ParkedApproach face{3,k,normal};
    Track o{3,60,V2::Zero(),V2::Zero(),.46,4.,1.};
    o.quiet=7;o.anchor_radius=.46;o.last_extent=.46;o.step_dt=.1;
    o.measured=o.box={V2::Constant(-.31),V2::Constant(.31),15};
    auto strip=[&](double across,double near,double far){
      auto raw=o.box;
      (sign>0?raw.high:raw.low)[s]=sign*across;
      (normal>0?raw.high:raw.low)[k]=normal*near;
      (normal>0?raw.low:raw.high)[k]=-normal*far;
      raw.observations=1350;
      return raw;
    };
    o.previous_strip=strip(.11,.26,.25);o.strip=strip(.20,.262,.25);
    ParkingRecheck h;
    EXPECT_FALSE(h.hold(face,o,4.02));
    o.stamp=4.1;o.previous_strip=o.strip;o.strip=strip(.30,.269,.229);
    o.brake_hint[s]=sign*.46;o.last_step[s]=sign*.05;
    o.last_step[k]=normal*.014;
    for(int variant=0;variant<=7;++variant){
      auto recheck=h;auto car=o;
      if(variant==1) car.strip=strip(.30,.286,.229);
      if(variant==2) car.strip.observations=120;
      if(variant==3) car.previous_strip=strip(.105,.262,.25);
      if(variant==4) car.brake_hint[k]=.10;
      if(variant==5) car.stamp=4.18;
      if(variant==6) car.strip=strip(.30,.269,.17);
      if(variant==7) (sign>0?car.strip.low:car.strip.high)[s]+=.03;
      EXPECT_EQ(recheck.hold(face,car,car.stamp+.02),variant==0)<<variant;
    }
    ASSERT_TRUE(h.hold(face,o,4.12));
    o.stamp=4.2;o.brake_hint.setZero();
    EXPECT_TRUE(h.hold(face,o,4.22));
    o.stamp=4.3;EXPECT_FALSE(h.hold(face,o,4.32));
  }
}

TEST(ParkingHandoff, LateralRecheckPreservesOnlyACoherentEncoderStroke){
  for(int axis:{0,1})for(int sign:{-1,1}){
    const ParkedApproach face{4,axis,sign};
    Track car{4,32,V2::Zero(),V2::Zero(),.45,4.,1.};
    car.quiet=8;
    car.measured=car.box={V2::Constant(-.31),V2::Constant(.31),12};
    car.strip={V2::Constant(-.25),V2::Constant(.25),1200};
    car.brake_hint[1-axis]=.32;
    const auto m=stationary(.83*sign*V2::Unit(axis));
    Joints j;j.t=4.04;j.yaw=2.37;j.dyaw=-.25;
    ParkingHandoff proof;
    proof.scanned=2;proof.id=4;proof.last=3.90;proof.ends={-.25,.25};
    ExitObservation view;
    view.observe(face,car,m,j,4.04);
    EXPECT_EQ(view.stage,0);
    view.observe(face,car,m,j,4.04,&proof);
    ASSERT_EQ(view.stage,2);
    car.stamp=4.10;car.strip.high[1-axis]-=.09;
    j.t=4.14;j.yaw=2.43;j.dyaw=.48;
    view.observe(face,car,m,j,4.14);
    ASSERT_EQ(view.stage,3);
    ParkingHandoff fresh;
    EXPECT_FALSE(fresh.stationary(face,car,4.14,4.15));
    EXPECT_FALSE(fresh.reacquired(j.yaw,j.dyaw,false,true));
    car.brake_hint.setZero();
    car.strip.high[1-axis]=.25;
    for(int i=0;i<5;++i){
      car.stamp=4.20+i*.10;
      j.t=car.stamp+.03;j.yaw=2.66;j.dyaw=.22;
      view.observe(face,car,m,j,j.t);
      ASSERT_EQ(view.stage,3);
      const bool broad=fresh.stationary(face,car,4.14,j.t);
      EXPECT_EQ(broad,i>=3);
      const bool visible=fresh.reacquired(j.yaw,j.dyaw,broad,view.stage==3);
      EXPECT_EQ(fresh.confirmReturn(visible,.25),i==4);
    }
    for(int mode=0;mode<12;++mode){
      auto q=view;auto other=car;auto copy=m;auto encoder=j;auto f=face;
      other.stamp=4.70;encoder.t=4.73;
      if(mode==0) other.strip.low[1-axis]+=.025; // changing stable corner
      if(mode==1) other.strip.high[axis]+=.026,other.strip.low[axis]+=.026;
      if(mode==2) other.id=f.id=5;
      if(mode==3) other.brake_hint[axis]=.09;
      if(mode==4) other.unseen=true;
      if(mode==5) other.split_axis=axis;
      if(mode==6) encoder.t-=.10;
      if(mode==7) copy.velocity.x()=.032;
      if(mode==8) copy=stationary(m.base.xy()+V2(.011,0.));
      if(mode==9) other.stamp=4.88,encoder.t=4.90;
      if(mode==10) encoder.yaw=3.1;
      if(mode==11) q.began=3.4;
      q.observe(f,other,copy,encoder,mode==9?4.90:4.73);
      EXPECT_EQ(q.stage,0)<<mode;
    }
  }
}

TEST(ParkingView, SeekABroadFirstFaceAfterBrakingWithinTheOriginalScanDeadline){
  Gimbal g;g.connected=g.want_upright=g.spinning=true;g.joints.roll=kPi/2;
  g.joints.t=1.4;g.joints.yaw=2.42;g.joints.dyaw=.74;
  ParkingScan arc{1.,true};
  auto fast=arc,limited=arc;
  arc.update(g,1.41,ParkingScan::Stroke::first_face);
  EXPECT_TRUE(arc.forward);
  g.joints.t=1.45;g.joints.yaw=2.46;g.joints.dyaw=.96;
  arc.update(g,1.46,ParkingScan::Stroke::first_face);
  EXPECT_FALSE(arc.forward);
  g.joints.yaw=2.38;g.joints.dyaw=1.37;
  fast.update(g,1.46,ParkingScan::Stroke::first_face);
  EXPECT_FALSE(fast.forward);
  g.joints.yaw=2.52;g.joints.dyaw=.49;
  limited.update(g,1.46,ParkingScan::Stroke::first_face);
  EXPECT_FALSE(limited.forward);
  g.joints.t=5.01;
  arc.update(g,5.02,ParkingScan::Stroke::first_face);
  EXPECT_FALSE(arc.active());
}

TEST(ParkingView, LeaveViewingTimeForAnExitOnlyOnTheSecondStroke){
  Gimbal g;g.connected=g.want_upright=g.spinning=true;g.joints.roll=kPi/2;
  g.joints.t=1.4;g.joints.yaw=2.42;g.joints.dyaw=.74;
  ParkingScan ordinary{1.,true};
  auto final=ordinary,fast=ordinary,stale=ordinary;
  ordinary.update(g,1.41);
  EXPECT_FALSE(ordinary.forward);
  final.update(g,1.41,ParkingScan::Stroke::return_face);
  EXPECT_TRUE(final.forward);
  g.joints.yaw=2.55;
  final.update(g,1.42,ParkingScan::Stroke::return_face);
  EXPECT_FALSE(final.forward);
  g.joints.yaw=2.44;g.joints.dyaw=1.55;
  fast.update(g,1.44,ParkingScan::Stroke::return_face);
  EXPECT_FALSE(fast.forward);
  stale.update(g,1.58,ParkingScan::Stroke::return_face);
  EXPECT_FALSE(stale.active());
}

TEST(ParkingView, AnInterruptedDockKeepsAlignmentOnlyUntilTheNextReplan){
  for(int k:{0,1}) for(int s:{-1,1}){
    Motion m;
    const V2 n=s*V2::Unit(k);
    ParkedApproach face{5,k,s};
    Track car{5,28,m.base.xy()-.85*n+.34*normal(n),V2::Zero(),.47,1.1,.1};
    car.strip.observations=480;
    auto hold=[&](double now){return ParkingView::holdAlignment(face,car,m,1.,now);};
    EXPECT_TRUE(hold(1.16));
    EXPECT_FALSE(hold(1.28));
    m.omega.z()=.46;EXPECT_FALSE(hold(1.16));m.omega.z()=0.;
    m.velocity.x()=.52;EXPECT_FALSE(hold(1.16));m.velocity.setZero();
    car.id++;EXPECT_FALSE(hold(1.16));car.id--;
    car.stamp=.92;EXPECT_FALSE(hold(1.16));
    car.stamp=1.22;EXPECT_FALSE(hold(1.16));
    car.stamp=1.13;car.p+=1.7*n;EXPECT_FALSE(hold(1.16));
  }
}

TEST(ParkingView, ReacquireOnlyOnTheReturnStrokeOfAnUprightShortArc){
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  ParkingScan control{1.,false};
  const auto measure=[&](double t,double angle,double rate,bool running){
    g.joints.t=t-.015;g.joints.yaw=angle+2*kPi;g.joints.dyaw=rate;
    g.spinning=running;control.update(g,t);
  };
  measure(1.08,2.52,1.,false);
  EXPECT_FALSE(control.forward);
  measure(1.28,2.76,-.2,false);
  EXPECT_FALSE(control.forward);
  measure(1.76,2.58,-.75,false);
  EXPECT_TRUE(control.forward);
  measure(1.85,2.49,-.58,true);
  EXPECT_TRUE(control.forward);
  measure(2.37,2.40,.66,true);
  EXPECT_TRUE(control.active());
  EXPECT_FALSE(control.forward);
  auto original=control;
  control.update(g,2.49);
  EXPECT_FALSE(control.active());
  control=original;measure(2.71,3.08,.22,true);
  EXPECT_FALSE(control.active());
  control=original;measure(5.01,2.53,-.86,false);
  EXPECT_FALSE(control.active());
  control=original;g.want_upright=false;
  measure(2.90,2.50,-.87,false);
  EXPECT_FALSE(control.active());
}

TEST(ParkingView, ABriefRollRateImpulseCanPreserveOnlyTheOriginalArcDeadline){
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  g.joints.t=2.;g.joints.yaw=2.48;g.joints.dyaw=-1.;
  g.joints.droll=.065;
  ParkingScan scan{1.,true};
  scan.update(g,2.01);
  ASSERT_TRUE(scan.active());
  EXPECT_FALSE(scan.forward);
  EXPECT_DOUBLE_EQ(scan.began,1.);
  const auto paused=scan;
  g.joints.t=2.02;g.joints.droll=.005;
  scan.update(g,2.03);
  EXPECT_TRUE(scan.active());
  EXPECT_TRUE(scan.forward);
  EXPECT_LT(scan.interrupted,0.);
  for(int i=0;i<5;++i){
    auto broken=g;
    auto one=paused;
    broken.joints.droll=.065;
    if(i==0) broken.connected=false;
    if(i==1) broken.joints.roll+=.007;
    if(i==2) broken.joints.droll=.15;
    if(i==3) broken.joints.t=1.95;
    if(i==4){broken.joints.t=2.06;broken.joints.droll=0.;}
    one.update(broken,broken.joints.t>2.04?2.07:2.03);
    EXPECT_FALSE(one.active());
    EXPECT_FALSE(one.forward);
  }
}

TEST(ParkingView, AnticipateTheReturnOvershootOnlyWithAFreshFastEncoder){
  const auto reversing=[](double speed,double angle,double age){
    Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    g.joints.t=2.-age;g.joints.yaw=angle;g.joints.dyaw=speed;
    ParkingScan scan{1.,false};
    scan.update(g,2.);
    return scan.forward;
  };
  EXPECT_TRUE(reversing(-1.12,2.67,.01));
  EXPECT_FALSE(reversing(-.72,2.67,.01));
  EXPECT_FALSE(reversing(-1.12,2.67,.08));
  EXPECT_FALSE(reversing(1.12,2.67,.01));
  EXPECT_FALSE(reversing(-1.6,2.82,.01));
}

TEST(ParkingView, KeepTheEscapeSideInViewWhileHomingOnlyForTheMatchingApproach){
  for(int axis:{0,1}) for(int sign:{-1,1}){
    const V2 n=sign*V2::Unit(axis),side=normal(n);
    const double yaw=std::atan2(-n.x(),n.y());
    auto m=stationary(.93*n+.30*side,yaw+.12);
    ParkedApproach face{7,axis,sign,m.base.xy()};
    Track o{7,18,V2::Zero(),V2::Zero(),.46,2.,.1};
    o.quiet=8;o.box.observations=8;o.measured.observations=5;
    auto stop=[&](double angle,double rate=1.5,double t=2.09){
      return ParkingView::returnAcrossSide(face,o,m,yaw,angle,rate,t);
    };
    EXPECT_TRUE(stop(2.39));
    EXPECT_TRUE(stop(2.39+2*kPi));
    EXPECT_FALSE(stop(2.21));
    EXPECT_FALSE(stop(2.75));
    EXPECT_FALSE(stop(2.39,-1.5));
    EXPECT_FALSE(stop(2.39,1.5,2.23));
    o.p=.55*side;
    EXPECT_FALSE(stop(2.39));
    o.p.setZero();
    o.departing=1;
    EXPECT_FALSE(stop(2.39));
  }
}

TEST(CrossingWatch, DelayOnlyForARepeatedHeightChangeOnTheActualDetour){
  auto w=hall();
  Plan route;
  const V2 start(-2.,0.),goal(1.,0.);
  const auto time=[&](){return CrossingWatch::budget(w,route,start,goal);};
  const double ordinary=time();
  route.points.resize(3);
  route.points[0].p=start;route.points[1].p.setZero();route.points[2].p=goal;
  EXPECT_EQ(time(),ordinary);
  for(double s:{1.,-1.}){
    w.terrain[w.cell(V2::Zero())].z=s*.03;
    EXPECT_EQ(time(),ordinary);
    w.terrain[w.cell(V2::Zero())].z=s*.2;
    EXPECT_NEAR(time(),ordinary+2.*kGradeWeight*.20,1.e-5);
    w.terrain[w.cell(goal)].z=s*.2;
    EXPECT_EQ(time(),ordinary);
    w.terrain[w.cell(goal)].z=0.;
    w.terrain[w.cell(V2::Zero())].z=s*1.1;
    EXPECT_LE(time(),7.2);
  }
}

TEST(StationScan, RequiresAnOpenLevelStoppedPadAndFreshEvidence){
  auto w=hall(true);
  Navigator nav(w,{});
  Perception scene(w);
  auto m=stationary({-2.,0.});
  m.t=2.;
  EXPECT_FALSE(nav.openForScan(m,scene,2.));
  scene.stamp=1.9;
  EXPECT_TRUE(nav.openForScan(m,scene,2.01));
  EXPECT_FALSE(nav.openForScan(m,scene,2.08));
  m.velocity.x()=.1;
  EXPECT_FALSE(nav.openForScan(m,scene,2.));
  m.velocity.setZero();
  m.base.q=Q(Eigen::AngleAxisd(.08,V3::UnitY()));
  EXPECT_FALSE(nav.openForScan(m,scene,2.));
  m=stationary({0.,0.});m.t=2.;
  EXPECT_FALSE(nav.openForScan(m,scene,2.));
  ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
  m=stationary({-2.,0.});m.t=2.;
  EXPECT_FALSE(nav.openForScan(m,scene,2.));
}

TEST(SceneGuard, FieldCruiseUsesDistanceSinceLastInertialSample){
  EXPECT_TRUE(SceneGuard::inertial(.059,1.29));
  EXPECT_FALSE(SceneGuard::inertial(.060,.0));
  EXPECT_TRUE(SceneGuard::inertial(.038,2.));
  EXPECT_FALSE(SceneGuard::inertial(.040,2.));
  EXPECT_TRUE(SceneGuard::inertial(.031,3.));
  EXPECT_FALSE(SceneGuard::inertial(.032,3.));
  EXPECT_FALSE(SceneGuard::inertial(-.04,2.));
  EXPECT_FALSE(SceneGuard::inertial(.01,-.5));
  EXPECT_FALSE(SceneGuard::inertial(NAN,2.));
}

TEST(SceneGuard, BrakingAndOldFramesCannotRenewAClearanceObservation){
  SceneGuard guard;
  EXPECT_TRUE(guard.allow(8.18,8.,2.));
  EXPECT_FALSE(guard.allow(8.20,8.,2.));
  EXPECT_FALSE(guard.allow(8.23,8.,0.));
  EXPECT_FALSE(guard.allow(8.24,7.98,0.));
  EXPECT_EQ(guard.stops(),1u);
  EXPECT_TRUE(guard.allow(8.26,8.20,1.3));
  EXPECT_TRUE(guard.allow(8.47,8.20,.7));
  EXPECT_FALSE(guard.allow(8.51,8.20,.7));
  EXPECT_FALSE(guard.allow(8.51,8.60,0.));
  EXPECT_FALSE(guard.allow(8.51,8.50,NAN));
  guard.reset();
  EXPECT_TRUE(guard.allow(1.15,1.,2.));
  EXPECT_EQ(guard.stops(),2u);
}
TEST(RouteHold, AReversalWhileLookingOutIsRecheckedOnceFromRest){
  for(double heading:{0.,1.6,3.12}){
    const V2 p(-1.,.43),forward(std::cos(heading),std::sin(heading));
    const V2 side=normal(forward);
    auto m=stationary(p,heading);
    Plan route,detour;
    route.estimate=4.35;
    route.points.push_back({p+6.*forward,6.,0.});
    detour.estimate=23.4;
    detour.points.push_back({p,.01,0.});
    detour.crossing.emplace();
    detour.crossing->gate=5;
    detour.crossing->entry=p+.02*side;
    detour.crossing->exit=p-4.*forward;
    Track car{7,22,p+2.*(forward+side),-.55*forward-.46*side,.46,4.,2.};
    RouteHold hold;
    const auto check=[&]{return hold.checkReversal(route,detour,m,{car},4.33,3.12);};
    m.velocity.x()=.27;EXPECT_FALSE(check());m.velocity.setZero();
    auto wrong=detour;wrong.crossing->exit=p+4.*forward;
    EXPECT_FALSE(hold.checkReversal(route,wrong,m,{car},4.33,3.12));
    wrong=detour;wrong.estimate=6.;
    EXPECT_FALSE(hold.checkReversal(route,wrong,m,{car},4.33,3.12));
    auto blocked=car;blocked.p=p+.52*forward;
    EXPECT_FALSE(hold.checkReversal(route,detour,m,{car,blocked},4.33,3.12));
    EXPECT_FALSE(hold.checkReversal(route,detour,m,{car},4.33,-1.));
    car.stamp=3.62;EXPECT_FALSE(check());
    car.stamp=4.;car.unseen=true;EXPECT_FALSE(check());
    car.unseen=false;
    ASSERT_TRUE(check());
    EXPECT_TRUE(hold.atExit());
    car.stamp=5.58;
    EXPECT_TRUE(hold.checkReversal(route,detour,m,{car},5.62,3.12));
    EXPECT_FALSE(hold.checkReversal(route,detour,m,{car},5.8,3.12));
    hold.clear();
    EXPECT_FALSE(hold.atExit());
  }
}
TEST(RouteHold, CheckBeforeSwitchingFromAnEndIntoAMeasuredReturnLane){
  for(int sign:{-1,1}) for(int side:{-1,1}){
    const V2 x=sign*V2::UnitX(),y=side*V2::UnitY();
    const ReversingLane lane{1.5*x-.75*y,1.5*x+.75*y,3.};
    const auto path=[&](double offset){
      Plan path;
      path.points={{V2::Zero(),0.,1.},{x+offset*y,2.,1.},{2.*x+offset*y,3.,1.},{4.*x,6.,0.}};
      path.around_lane=true;
      return path;
    };
    auto m=stationary({0.,0.},-sign*kPi/2);
    m.velocity.head<2>()=.8*x-.45*y;
    Track car{5,16,1.5*x-.60*y,-.55*y,.46,3.05,1.4};
    RouteHold hold;
    const auto check=[&](double t){return hold.checkLane(path(-1.95),path(.6),lane,m,{car},t);};
    EXPECT_FALSE(check(3.4));
    EXPECT_FALSE(hold.checkLane(path(-1.95),path(-1.8),lane,m,{car},3.1));
    EXPECT_FALSE(hold.checkLane(path(.35),path(.4),lane,m,{car},3.1));
    EXPECT_FALSE(hold.checkLane(path(-1.95),path(.4),lane,m,{car,car},3.1));
    m.velocity.head<2>()=2.45*x;
    EXPECT_FALSE(check(3.1));
    m.velocity.setZero();
    ASSERT_TRUE(check(3.1));
    EXPECT_FALSE(hold.atExit());
    car.stamp=4.;
    EXPECT_TRUE(check(4.04));
    car.stamp=4.26;
    EXPECT_FALSE(check(4.28));
  }
}

TEST(RouteHold, ALongReversalNeedsOpenBrakingRoomAndFreshSightOfTheCrossing){
  Plan route,detour;
  route.crossing.emplace();route.crossing->gate=2;route.crossing->entry=V2(3.25,1.0);
  route.estimate=11.;
  detour=route;detour.points.push_back({V2(0.,-1.),0.,0.});
  detour.crossing->gate=3;detour.estimate=24.;
  auto m=stationary({0.,0.},-kPi/2);
  m.velocity.x()=2.9;
  Track crossing{1,6,{2.4,-.25},{.02,.66},.45,2.,1.5};
  RouteHold hold;
  EXPECT_FALSE(hold.wait(route,detour,m,{crossing},2.05));
  EXPECT_FALSE(hold.wait(route,detour,m,{crossing},2.19,true));
  Track cut=crossing;cut.p={1.80,.01};cut.v.setZero();
  EXPECT_TRUE(hold.safe(m,{crossing,cut},2.05,true));
  cut.p.x()=1.60;
  EXPECT_FALSE(hold.wait(route,detour,m,{crossing,cut},2.05,true));
  auto short_detour=detour;short_detour.estimate=13.;
  EXPECT_FALSE(hold.wait(route,short_detour,m,{crossing},2.05,true));
  ASSERT_TRUE(hold.wait(route,detour,m,{crossing},2.05,true));
  EXPECT_TRUE(hold.safe(m,{crossing},2.06));
  EXPECT_FALSE(hold.safe(m,{crossing,cut},2.07));
  m.velocity.setZero();
  crossing.stamp=3.05;
  EXPECT_TRUE(hold.wait(route,detour,m,{crossing},3.05,true));
  EXPECT_FALSE(hold.wait(route,detour,m,{crossing},3.21,true));
  hold.clear();
  m.velocity.x()=2.9;
  EXPECT_FALSE(hold.safe(m,{crossing},3.22));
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
TEST(Estimator, DrawingCalibratesOnlyWithQuietImuAndIndependentStationaryViews){
  auto world=hall();world.mode="coarse";
  Cloud scan;
  for(int i=-12;i<=12;++i) for(int j=-12;j<=12;++j){
    scan.emplace_back(.08*i,.08*j,-.6);
    scan.emplace_back(.08*i,-1.35,.08*j+.8);
    scan.emplace_back(1.54,.08*i,.08*j+.8);
  }
  enum Case {Quiet,Spinning,Rolling,Disturbed,ClockFault,LostJoint};
  for(Case mode:{Quiet,Spinning,Rolling,Disturbed,ClockFault,LostJoint}){
    const V3 bias(.001,-.002,.003);
    Estimator estimator(world,false,-1);
    for(int i=0;i<=120;++i){
      const double t=i*.005;
      V3 rate=bias,force=mount(0.).q.conjugate()*V3(0.,0.,9.81);
      if(mode==Spinning) rate.z()+=.4;
      if(mode==Disturbed && i==75) force.x()+=7.;
      if(mode==ClockFault && i==75) estimator.invalidateClock();
      estimator.push(Imu{t,rate,force});
      if(mode!=LostJoint || i<52 || i>80) estimator.push(Joints{t,0.,0.,0.,0.});
      if(i==40) estimator.correct(t,scan);
      if(i==120){
        Cloud later=scan;
        if(mode==Rolling) for(auto& v:later) v.x()-=.026;
        estimator.correct(t,later);
      }
    }
    EXPECT_LT((estimator.gyroBias()-(mode==Quiet?bias:V3::Zero())).norm(),1.e-8)<<mode;
    EXPECT_FALSE(estimator.trusted(.60));
    estimator.reset(true);
    EXPECT_TRUE(estimator.gyroBias().isZero());
  }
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

TEST(Estimator, CloseRivalsAllowANewSearchButCannotAuthorizeMotion){
  SearchResult s;
  s.best.matches=220;s.best.inliers=.94;s.best.rmse=.015;
  s.best.quality=.920;s.alternative=.897;
  EXPECT_TRUE(s.closeRivals());
  EXPECT_FALSE(s.confident());
  s.symmetric=true;
  EXPECT_FALSE(s.closeRivals());
  EXPECT_FALSE(s.confident());
  s.symmetric=false;s.underconstrained=true;
  EXPECT_FALSE(s.closeRivals());
  EXPECT_FALSE(s.confident());
  s.underconstrained=false;s.best.matches=32;
  EXPECT_FALSE(s.closeRivals());
  EXPECT_FALSE(s.confident());
  s.best.matches=220;s.alternative=.875;
  EXPECT_FALSE(s.closeRivals());
  EXPECT_TRUE(s.confident());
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
  EXPECT_EQ(unknown.sectionLower(w,start,other,5.),0.);
}

TEST(Estimator, CrossSectionsBoundContinuousTravelAndPreserveNarrowOpenings){
  for(bool vertical:{false,true}) for(int sign:{-1,1}){
    auto w=hall();
    w.mode="adapted";
    const auto xy=[&](double x,double y){return vertical?V2(y,x):V2(x,y);};
    const V2 from=xy(sign*2.,0.),to=-from;
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      if(std::abs(p.x())<.99 && std::abs(p.y())<.99) w.terrain[i].blocked=1;
    }
    TravelBounds bounds;
    bounds.prepare(w,from);
    const double detour=bounds.sectionLower(w,from,to,6.);
    EXPECT_GT(detour,4.35);
    EXPECT_LE(detour,2.+2.*std::sqrt(2.));
    EXPECT_GT(bounds.sectionLower(w,from,to,4.20),4.20);
    EXPECT_EQ(bounds.sectionLower(w,from,V2(20.,0.),5.),0.);
    EXPECT_EQ(bounds.sectionLower(w,to,from,5.),0.);
    w.mode="coarse";
    EXPECT_EQ(bounds.sectionLower(w,from,to,6.),bounds.lower(w,to));
    w.mode="adapted";
    // Just one half has a gap. Either orientation must admit the
    // reflected opening. A narrow lane is free even if we cannot fit.
    for(int i=0;i<w.w*w.h;++i){
      const V2 p=w.center(i);
      if(std::abs(p[vertical?0:1]-.05)<.01 && p[vertical?1:0]>=0.)
        w.terrain[i].blocked=0;
      if(std::abs(p[vertical?0:1]+.05)<.01 && p[vertical?1:0]>=0.)
        w.terrain[i].blocked=0;
    }
    TravelBounds possible;
    possible.prepare(w,from);
    EXPECT_LE(possible.sectionLower(w,from,to,5.),4.01);
  }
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
  EXPECT_DOUBLE_EQ(registerPair(last,reference,current,seed,true).horizontal_info,0.);
  EXPECT_FALSE(BrakingViews::constrained(unanchoredPair(last,reference,current,seed)));
  EXPECT_NEAR(flat.pose.p.z(),real.p.z(),.002);
  for(int i=-10;i<=10;++i) for(int j=-10;j<=10;++j){
    add({.07*i,-1.35,.07*j+.8});
    add({1.54,.07*i,.07*j+.8});
  }
  auto fit=registerPair(last,reference,current,seed);
  ASSERT_TRUE(fit.valid());
  EXPECT_GT(fit.planar,.12);
  EXPECT_DOUBLE_EQ(fit.horizontal_info,0.);
  const auto assessed=registerPair(last,reference,current,seed,true);
  EXPECT_GT(assessed.horizontal_info,8.);
  EXPECT_LT((assessed.pose.p-fit.pose.p).norm(),1.e-9);
  EXPECT_TRUE(BrakingViews::constrained(assessed));
  for(double sign:{1.,-1.}){
    Pose displaced=real;
    displaced.p+=sign*V3(.060,-.060,0.);
    const auto free=unanchoredPair(last,reference,current,displaced);
    EXPECT_TRUE(BrakingViews::constrained(free));
    EXPECT_LT((free.pose.p-real.p).norm(),.0001);
    EXPECT_LT(free.pose.q.angularDistance(real.q),.0001);
  }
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
TEST(ImuBracket, NeedsFreshLowDynamicEndpointsAndCannotBridgeWithoutALock){
  const Imu a{1.,V3::Zero(),V3(0.,0.,9.81)},b{1.04,V3(.1,0.,0.),V3(0.,.4,9.8)};
  EXPECT_TRUE(ImuBracket::usable(a,b,1.045,1.,0.));
  const auto mid=ImuBracket::midpoint(a,b);
  EXPECT_DOUBLE_EQ(mid.t,1.02);
  EXPECT_DOUBLE_EQ(mid.omega.x(),.05);
  EXPECT_DOUBLE_EQ(mid.acc.y(),.2);
  EXPECT_FALSE(ImuBracket::usable(a,b,1.039,.6,0.));
  EXPECT_FALSE(ImuBracket::usable(a,b,1.052,.6,0.));
  EXPECT_FALSE(ImuBracket::usable(a,b,1.045,2.7,0.));
  EXPECT_FALSE(ImuBracket::usable(a,b,1.045,.6,1.));
  for(const auto& other: {Imu{1.043,b.omega,b.acc},Imu{1.96,b.omega,b.acc},
                          Imu{1.04,V3(.45,0.,0.),b.acc},Imu{1.04,b.omega,V3(0.,7.,9.81)}})
    EXPECT_FALSE(ImuBracket::usable(a,other,other.t+.005,.6,0.));
  const World w=hall();
  Estimator filter(w,false,1);
  filter.push(Joints{1.,0.,0.,0.,0.});
  filter.push(a,1.005);
  filter.push(Joints{1.04,0.,0.,0.,0.});
  filter.push(b,1.045);
  EXPECT_EQ(filter.bounded_intervals,0);
  EXPECT_FALSE(filter.trusted(1.045));
  TimedScan scan{1.,.04,Cloud{Eigen::Vector3f::UnitX()},{.01f}};
  EXPECT_FALSE(filter.compensate(scan));
}
TEST(StationaryViews, RequiresUnbrokenOverlappingViewsAndFreshConfirmation){
  const auto scan=[](double delta,double yaw=0.,bool floor=false){
    Cloud c;
    const auto laser=mount(yaw).inverse();
    auto add=[&](V3 p){
      p.x()-=delta;
      c.push_back((laser*p).cast<float>());
    };
    for(int i=-15;i<=15;++i) for(int j=-15;j<=15;++j){
      add({.075*i,.075*j,-.22});
      if(floor) continue;
      add({.075*i,-1.35,.075*j+.8});
      add({1.54,.075*i,.075*j+.8});
    }
    return c;
  };
  StationaryViews chain;
  for(int k=0;k<15;++k){
    const double joint=.02*k;
    chain.add(1.,1.5+.3*k,joint,scan(.001*k,joint));
  }
  ASSERT_GE(chain.count(),10);
  const auto limit=chain.unobserved(1.,6.,.32,scan(.013,.32));
  ASSERT_TRUE(limit);
  EXPECT_LT(*limit,1.5);
  EXPECT_FALSE(chain.unobserved(1.,7.,.32,scan(.013,.32)));
  EXPECT_FALSE(chain.unobserved(1.,6.,.32,scan(.12,.32)));
  EXPECT_FALSE(chain.unobserved(2.,6.,.32,scan(.013,.32)));
  chain.add(1.,7.2,.32,scan(.015,.32));
  EXPECT_FALSE(chain.unobserved(1.,7.4,.32,scan(.016,.32)));
  chain.add(1.,7.4,.32,scan(.016,.32));
  const auto with_hole=chain.unobserved(1.,7.7,.32,scan(.017,.32));
  ASSERT_TRUE(with_hole);
  EXPECT_NEAR(*with_hole,*limit+1.5,1.e-6);
  // A late stationary suffix may follow a prolonged spin-down. None of
  // the time before the replacement anchor is credited as stationary.
  StationaryViews late;
  for(int k=0;k<9;++k) late.add(1.,4.7+.3*k,0.,scan(.001*k));
  EXPECT_FALSE(late.unobserved(1.,7.5,0.,scan(.010)));
  for(int k=9;k<13;++k) late.add(1.,4.7+.3*k,0.,scan(.001*k));
  const auto charged=late.unobserved(1.,8.6,0.,scan(.014));
  ASSERT_TRUE(charged);
  EXPECT_NEAR(*charged,3.7+.3+.10,1.e-6);
  EXPECT_FALSE(late.unobserved(1.,8.6,0.,scan(.09)));
  StationaryViews too_late;
  for(int k=0;k<15;++k) too_late.add(1.,6.2+.3*k,0.,scan(.001*k));
  EXPECT_FALSE(too_late.unobserved(1.,10.65,0.,scan(.016)));
  StationaryViews settling;
  for(int k=0;k<7;++k) settling.add(1.,1.5+.25*k,0.,scan(.001*k));
  settling.add(1.,3.8,0.,scan(.057));
  ASSERT_TRUE(settling.split());
  EXPECT_FALSE(settling.unobserved(1.,4.1,0.,scan(.058)));
  for(int k=1;k<=6;++k) settling.add(1.,3.8+.25*k,0.,scan(.057+.001*k));
  const auto budget=settling.unobserved(1.,5.55,0.,scan(.061));
  ASSERT_TRUE(budget);
  EXPECT_NEAR(*budget,.5+.8+.25+.20,1.e-6);
  // A fresh scan consistent with the second stop only is insufficient.
  EXPECT_FALSE(settling.unobserved(1.,5.55,0.,scan(.096)));
  settling.add(1.,5.6,0.,scan(.125));
  EXPECT_FALSE(settling.split());
  for(int scenario=0;scenario<4;++scenario){
    StationaryViews test;
    for(int k=0;k<15;++k){
      const double delta=scenario==0?.018*k:scenario==1?0.:.001*k;
      if(scenario!=3 || k<5 || k>=12)
        test.add(1.,1.5+.3*k,0.,scan(delta,0.,scenario==2));
    }
    EXPECT_FALSE(test.unobserved(1.,6.,.32,scan(.013,.32))) << scenario;
  }
}

TEST(DelayedView, EncoderOnlyAlignmentIncludesTheArmAndRequiresFullCoverage){
  const double start=2.005,mid=start+.05;
  for(double omega:{-1.52,1.52}){
    const auto yaw=[&](double t){return wrap(kPi+omega*(t-mid));};
    std::deque<Joints> joints;
    for(int i=0;i<=11;++i){
      const double t=2.+.01*i;
      joints.push_back({t,yaw(t),i*.1,omega,10.});
    }
    TimedScan frame{start,.1,{},{}};
    const V3 wall{2.,-.52,.33};
    for(float dt:{.1f,.071f,0.f,.013f,.050f}){
      frame.offsets.push_back(dt);
      frame.points.push_back((mount(yaw(start+dt)).inverse()*wall).cast<float>());
    }
    const auto initial=frame.points;
    const auto result=centredView(frame,joints,yaw(mid));
    ASSERT_TRUE(result);
    for(const auto& p:*result)
      EXPECT_LT((mount(yaw(mid))*p.cast<double>()-wall).norm(),1.e-6);
    EXPECT_EQ(frame.points,initial);
    auto missing=joints;
    missing.erase(missing.begin()+4);
    EXPECT_FALSE(centredView(frame,missing,yaw(mid)));
    missing=joints;missing.pop_front();
    EXPECT_FALSE(centredView(frame,missing,yaw(mid)));
    missing=joints;missing.pop_back();
    EXPECT_FALSE(centredView(frame,missing,yaw(mid)));
    missing=joints;missing[3].yaw+=.25;
    EXPECT_FALSE(centredView(frame,missing,yaw(mid)));
    frame.offsets[2]=.105f;
    EXPECT_FALSE(centredView(frame,joints,yaw(mid)));
    frame.offsets[2]=std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(centredView(frame,joints,yaw(mid)));
    frame.offsets.clear();
    EXPECT_FALSE(centredView(frame,joints,yaw(mid)));
  }
}

TEST(Estimator, RestartsNeedFreshReciprocalGeometryAndConsistentRotation){
  auto scan=[](double shift,double yaw,bool flat=false){
    const Pose base{V3(shift,0.,0.),rz(yaw)};
    const auto sensor=(base*mount(0.)).inverse();
    Cloud raw;
    for(int a=-13;a<=13;++a) for(int b=-13;b<=13;++b){
      auto add=[&](V3 p){raw.push_back((sensor*p).cast<float>());};
      add({.08*a,.08*b,-.22});
      if(!flat){
        add({.08*a,-1.43,.08*b+.85});
        add({1.65,.08*a,.08*b+.85});
      }
    }
    return raw;
  };
  const auto before=scan(0.,0.);
  auto check=[&](const Cloud& after,double gyro){
    return Estimator::sameStation(before,mount(0.),after,mount(0.),rz(gyro));
  };
  EXPECT_TRUE(check(scan(.012,.01),.011));
  EXPECT_FALSE(check(before,0.));
  EXPECT_FALSE(check(scan(.14,.01),.01));
  EXPECT_FALSE(check(scan(.001,.03),0.));
  EXPECT_FALSE(check(scan(.001,.05),.05));
  EXPECT_FALSE(check(scan(.001,.01,true),.01));
  EXPECT_FALSE(check({},0.));
}

TEST(GapContinuity, ExposureSlicesUseOnlyMeasuredPointTimes){
  Cloud cloud{{3,0,0},{2,0,0},{4,0,0},{1,0,0},{.4,0,0}};
  std::vector<float> times{.048f,-.041f,.019f,-.003f,-.05f};
  const auto edges=ExposureEdges::split(cloud,times);
  EXPECT_EQ(edges.early,Cloud({cloud[1]}));
  EXPECT_EQ(edges.late,Cloud({cloud[0]}));
  EXPECT_TRUE(ExposureEdges::split(cloud,{}).late.empty());
  times[2]=.08;
  EXPECT_TRUE(ExposureEdges::split(cloud,times).early.empty());
  times[2]=NAN;
  EXPECT_TRUE(ExposureEdges::split(cloud,times).late.empty());
}
TEST(GapContinuity, RequiresADistinctLevelMapFitOnBothSidesOfEachGap){
  const Pose origin{V3(-2.,-1.,.39),rz(-1.3)};
  const Pose stopped{V3(-2.,-.20,.39),rz(-.45)};
  SearchResult hit;
  hit.best={stopped*mount(.3),.92,.85,.017,.052,900};
  hit.alternative=.66;
  GapContinuity checks;
  EXPECT_FALSE(checks.append(10.,origin,10.45,hit,.3));
  EXPECT_FALSE(checks.append(10.,origin,11.56,hit,.3));
  EXPECT_FALSE(checks.horizon(10.,origin,11.8));
  ASSERT_TRUE(checks.append(10.,origin,11.,hit,.3));
  auto bad=hit;
  bad.symmetric=true;
  EXPECT_FALSE(checks.append(10.,origin,11.2,bad,.3));
  bad=hit;bad.alternative=.81;
  EXPECT_FALSE(checks.append(10.,origin,11.2,bad,.3));
  bad=hit;bad.best.weak_direction=.006;
  EXPECT_FALSE(checks.append(10.,origin,11.2,bad,.3));
  bad=hit;bad.best.pose.p.x()+=.12;
  EXPECT_FALSE(checks.append(10.,origin,11.2,bad,.3));
  EXPECT_FALSE(checks.append(10.,origin,12.65,hit,.3));
  EXPECT_FALSE(checks.append(10.1,origin,11.4,hit,.3));
  for(double t:{11.3,11.6,11.9,12.2,13.7,14.,14.3,14.6})
    ASSERT_TRUE(checks.append(10.,origin,t,hit,.3));
  EXPECT_FALSE(checks.horizon(10.,origin,15.));
  ASSERT_TRUE(checks.append(10.,origin,14.9,hit,.3));
  ASSERT_TRUE(checks.horizon(10.,origin,15.8));
  EXPECT_NEAR(*checks.horizon(10.,origin,15.8),1.+.9/3.65,1.e-9);
  EXPECT_FALSE(checks.horizon(10.,origin,16.2));
  EXPECT_FALSE(checks.horizon(11.,origin,15.8));
  EXPECT_TRUE(checks.corroborates(stopped));
  EXPECT_FALSE(checks.corroborates(origin));
  EXPECT_FALSE(checks.corroborates({stopped.p,rz(.50)}));
}

TEST(GapContinuity, BothFreshSearchesRequireReachabilityFromTheLastCheckedView){
  const Pose origin{{-2.285,-.087,.39},rz(-.079)};
  const Pose stopped{{-2.723,1.094,.39},rz(.12)};
  const V2 centre(-.025,1.64);
  SearchResult hit;
  hit.best={stopped*mount(.3),.99,.89,.012,.041,900};
  hit.alternative=.63;
  GapContinuity checks;
  for(int i=0;i<12;++i)
    ASSERT_TRUE(checks.append(0.,origin,1.+.4*i,hit,.3));
  const double t=6.45;
  const auto age=checks.horizon(0.,origin,t);
  ASSERT_TRUE(age);
  auto reach=Reach::afterLoss(*age);
  const HeadingWindow full{origin.heading(),kPi};
  ASSERT_TRUE(reach.admitsTwin(centre,origin,stopped,full));
  checks.intersect(reach,.1,origin,t);
  EXPECT_TRUE(reach.admitsTwin(centre,origin,stopped,full));
  checks.intersect(reach,0.,origin,t+.25);
  EXPECT_TRUE(reach.admitsTwin(centre,origin,stopped,full));
  checks.intersect(reach,0.,origin,t);
  EXPECT_FALSE(reach.admitsTwin(centre,origin,stopped,full));
  EXPECT_TRUE(reach.possibleFromCheck(stopped.xy()));
  EXPECT_FALSE(reach.possibleFromCheck(2.*centre-stopped.xy()));
  EXPECT_TRUE(reach.admitsTwin(centre,origin,Pose{{-1.,1.,.39},rz(.12)},full));
  EXPECT_NEAR(reach.last_radius,.14+3.65*1.15+.35,1.e-9);
}

TEST(GapContinuity, PlaneOnlySeedsAGlobalSearchAndRejectsConcentratedReturns){
  const Q tilt=Q(Eigen::AngleAxisd(.14,V3::UnitX()));
  const auto to_sensor=(Pose{V3::Zero(),rz(.38)*tilt}*mount(-.92)).inverse();
  Cloud patch;
  for(int i=-18;i<=18;++i) for(int j=-14;j<=14;++j)
    patch.push_back((to_sensor*V3(2.6+.09*i,.09*j,-.31)).cast<float>());
  const auto seed=exposureLevel(patch,-.92);
  ASSERT_TRUE(seed);
  EXPECT_LT(tilt.angularDistance(*seed),.005);
  EXPECT_FALSE(exposureLevel(patch,NAN));
  patch[45].x()=NAN;
  EXPECT_FALSE(exposureLevel(patch,-.92));
  EXPECT_FALSE(exposureLevel(Cloud(900,patch.back()),-.92));
  EXPECT_FALSE(exposureLevel({},0.));
}

TEST(GapContinuity, InclinedViewsRequireAgreementAndAQuietTail){
  const Pose origin{V3(-2.2,-4.2,.28),rz(.17)};
  const Q tilt=Q(Eigen::AngleAxisd(.14,V3::UnitX()));
  const auto fit=[&](double yaw){
    const Pose stopped{V3(-2.2,-3.78,.31),rz(yaw)*tilt};
    SearchResult hit;
    hit.best={stopped*mount(.25),.96,.93,.014,.048,950};
    hit.alternative=.61;
    return hit;
  };
  GapContinuity checks;
  EXPECT_FALSE(checks.append(10.,origin,11.,fit(.50),.25));
  EXPECT_FALSE(checks.append(10.,origin,11.,fit(.50),.25,Q::Identity()));
  ASSERT_TRUE(checks.append(10.,origin,11.,fit(.50),.25,tilt));
  EXPECT_TRUE(checks.inclined());
  EXPECT_FALSE(checks.append(10.,origin,11.2,fit(-.5),.25,tilt));
  ASSERT_TRUE(checks.append(10.,origin,11.3,fit(.34),.25,tilt));
  EXPECT_FALSE(checks.append(10.,origin,13.7,fit(-.12),.25,tilt));
  for(int i=0;i<10;++i)
    ASSERT_TRUE(checks.append(10.,origin,13.4+i*.31,fit(-.12),.25,tilt));
  EXPECT_FALSE(checks.horizon(10.,origin,16.3));
  ASSERT_TRUE(checks.append(10.,origin,16.5,fit(-.12),.25,tilt));
  EXPECT_TRUE(checks.horizon(10.,origin,17.5));
  EXPECT_FALSE(checks.horizon(10.,origin,17.8));
}
TEST(GapContinuity, LevelYawDriftRestartsTheQuietPeriodOnlyWithStrongEvidence){
  Pose origin{V3(-2.4,2.9,.39),rz(-1.1)};
  SearchResult hit;
  hit.best={origin*mount(.1),.98,.92,.012,.046,800};
  hit.support.sectors=19;
  hit.alternative=.64;
  GapContinuity checks;
  for(int i=0;i<=12;++i){
    hit.best.pose=Pose{origin.p,rz(-1.1+.015*i)}*mount(.1);
    ASSERT_TRUE(checks.append(10.,origin,11.+.25*i,hit,.1));
  }
  EXPECT_FALSE(checks.horizon(10.,origin,14.2));
  auto jump=hit;
  jump.best.pose=Pose{origin.p,rz(-.70)}*mount(.1);
  EXPECT_FALSE(checks.append(10.,origin,14.3,jump,.1));
  jump.best.pose=Pose{origin.p,rz(-.88)}*mount(.1);
  jump.best.weak_direction=.025;
  EXPECT_FALSE(checks.append(10.,origin,14.3,jump,.1));
  for(int i=1;i<=9;++i)
    ASSERT_TRUE(checks.append(10.,origin,14.+.3*i,hit,.1));
  EXPECT_TRUE(checks.horizon(10.,origin,17.2));
}

TEST(BrakingViews, DenseReciprocalFitNeedsBothWallDirectionsAndBoundedClosure){
  PairMatch first,back;
  first.pairs=1890; first.support=.63; first.residual=.011; first.planar=.027;
  back=first;back.planar=.031;
  Pose loop{V3(.004,.001,.002),rz(.001)};
  auto accepts=[&](){return BrakingViews::reciprocal(first,3000,back,2800,loop);};
  EXPECT_TRUE(accepts());
  EXPECT_FALSE(BrakingViews::reciprocal(first,2200,back,2800,loop));
  EXPECT_FALSE(BrakingViews::reciprocal(first,3000,back,2000,loop));
  back.planar=.020; EXPECT_FALSE(accepts());
  back=first;back.pairs=900; EXPECT_FALSE(accepts());
  back=first;back.residual=.014; EXPECT_FALSE(accepts());
  back=first;first.support=.57; EXPECT_FALSE(accepts());
  first=back;loop.p.x()=.011; EXPECT_FALSE(accepts());
  loop.p.setZero();loop.q=rz(.005); EXPECT_FALSE(accepts());
}

TEST(BrakingViews, HorizontalFitRejectsUnobservedAndNoisyDirections){
  PairMatch m;
  m.support=.7;m.planar=.016;m.residual=.014;m.pairs=1100;
  EXPECT_FALSE(BrakingViews::constrained(m));
  m.horizontal_info=9.;
  EXPECT_TRUE(BrakingViews::constrained(m));
  m.residual=.0155;
  EXPECT_FALSE(BrakingViews::constrained(m));
  m.residual=.002;
  m.horizontal_info=6.;
  EXPECT_FALSE(BrakingViews::constrained(m));
  m.horizontal_info=100.;
  m.planar=.003;
  EXPECT_FALSE(BrakingViews::constrained(m));
}

TEST(StopWindow, ZeroNetTravelDoesNotAuthorizeAnOscillatingBrake){
  std::array<V2,11> velocity;
  velocity.fill(V2(.003,-.001));
  EXPECT_TRUE(StopWindow::steady(velocity));
  EXPECT_FALSE(StopWindow::steady(std::span(velocity).first(10)));
  velocity[4].x()+=.004;
  velocity[5].x()-=.004;
  EXPECT_FALSE(StopWindow::steady(velocity));
  for(int i=0;i<11;++i) velocity[i]=V2(.002*(i-5),0.);
  EXPECT_FALSE(StopWindow::steady(velocity));
  velocity.fill(V2::Zero());velocity[8].y()=NAN;
  EXPECT_FALSE(StopWindow::steady(velocity));
}

TEST(StopWindow, RequiresDistinctStationaryViewsOnBothAxesAndContinuousExposure){
  for(int trial=0;trial<7;++trial){
    StopWindow window;
    for(int i=0;i<12;++i){
      const double speed=trial==1?.032:trial==6?.006:0.;
      // The estimated pose is deliberately frozen on the slipping trial.
      // A map registration cannot manufacture a stationary observation.
      const Pose base{V3(.1*speed*i,0.,0.),Q::Identity()};
      const Pose veto{V3(0.,trial==5?.004*i:0.,0.),Q::Identity()};
      const Pose arm=mount(trial==4?0.:.001*std::sin(i));
      const auto sensor=(base*arm).inverse();
      Cloud cloud;
      auto add=[&](V3 p){cloud.push_back((sensor*p).cast<float>());};
      const double shift=trial==4?0.:.0002*i;
      for(int a=-17;a<=17;++a) for(int b=-12;b<=12;++b){
        add({.072*a+shift,.072*b,-.08});
        if(trial==2) continue;
        add({.072*a+shift,-1.45,.072*b+.90});
        add({1.65,.072*a,.072*b+.90+shift});
      }
      window.push(.1*i+(trial==3 && i>5?.10:0.),veto,arm,cloud);
      if(i<11){EXPECT_FALSE(window.velocity());}
    }
    const auto velocity=window.velocity();
    if(trial==0 || trial==6){
      ASSERT_TRUE(velocity)<<trial;
      EXPECT_NEAR(velocity->x(),trial==6?.006:0.,.002);
      EXPECT_NEAR(velocity->y(),0.,.002);
    }else EXPECT_FALSE(velocity)<<trial;
    window.clear();
    EXPECT_FALSE(window.velocity());
  }
}

TEST(BrakingViews, CoastingNeedsAStableTailAndReciprocalFreshOverlap){
  const auto scan=[](double x,double turn,bool only_floor=false){
    const Pose base{V3(x,0.,0.),rz(turn)};
    const auto sensor=(base*mount(0.)).inverse();
    Cloud cloud;
    auto add=[&](V3 p){cloud.push_back((sensor*p).cast<float>());};
    for(int a=-16;a<=16;++a) for(int b=-16;b<=16;++b){
      add({.075*a,.075*b,-.23});
      if(only_floor) continue;
      add({.075*a,-1.45,.075*b+.85});
      add({1.65,.075*a,.075*b+.85});
    }
    return cloud;
  };
  for(int scenario:{0,1,2,3,4}){
    BrakingViews sequence;
    for(int i=0;i<=21;++i){
      if(scenario==3 && i>=7 && i<=15) continue;
      const double x=scenario==1?.009*i:scenario==2?.026*i:.091*(1.-std::exp(-.39*i));
      sequence.add(1.,2.2+.25*i,0.,scan(x,.005*i,scenario==4));
    }
    const auto bound=sequence.unobserved(1.,7.8,0.,scan(.092,.110));
    if(scenario==0){
      ASSERT_TRUE(bound) << sequence.count()<<" "<<sequence.settled();
      EXPECT_NEAR(*bound,1.2+.35+.20,1.e-6);
      EXPECT_FALSE(sequence.unobserved(1.,7.8,0.,scan(.175,.12)));
      EXPECT_FALSE(sequence.unobserved(1.,7.8,0.,scan(.092,.110,true)));
      EXPECT_FALSE(sequence.unobserved(1.,8.9,0.,scan(.092,.110)));
    } else {
      EXPECT_FALSE(bound) << scenario;
    }
  }
  BrakingViews late,ordinary;
  for(int i=0;i<16;++i){
    auto frame=scan(.0005*i,.0003*i);
    ordinary.add(1.,5.+.25*i,0.,frame);
    late.add(1.,5.+.25*i,0.,frame,true);
  }
  EXPECT_EQ(ordinary.count(),0);
  ASSERT_TRUE(late.late(1.));
  EXPECT_FALSE(late.unobserved(1.,9.1,0.,scan(.007,.005)));
  auto bound=late.unobserved(1.,9.1,0.,scan(.007,.005),true);
  ASSERT_TRUE(bound);
  EXPECT_NEAR(*bound,4.+.35+.20,1.e-6);
  EXPECT_FALSE(late.unobserved(1.,9.1,0.,scan(.07,.005),true));
}

TEST(Correlation, DiscretizationAndBounds){
  auto w=hall();auto& v=w.volume;
  v.scores[0]=41;v.scores[1]=128;v.scores[v.dims.x()]=17;
  Correlation cpu(false);
  const auto scores=cpu.run(v,{{0,0,0},{1,0,0}},{{0,0,0},{0,1,0},{0,0,0},{-1,0,0}},2);
  EXPECT_EQ(scores,(std::vector<int>{58,128,41,169}));
  EXPECT_THROW(cpu.run(v,{},{{1,2,3}},1),std::invalid_argument);
}
TEST(Correlation, BatchedRowsMatchScalarScoresIncludingClippedOddOffsetsAndTies){
  Volume v;
  v.dims={89,7,5};
  v.scores.resize(v.dims.prod());
  for(size_t i=0;i<v.scores.size();++i) v.scores[i]=uint8_t(101*i+71);
  std::vector<Correlation::Voxel> bases,rays;
  for(int z:{0,2,4}) for(int y:{0,3,6}){
    for(int x=0;x<89;x+=2)
      if(x!=18 && x!=20 && (x<42 || x>62)) bases.push_back({x,y,z});
    for(int x:{3,5,5,4,6,11,13,15,40,86,87}) bases.push_back({x,y,z});
  }
  constexpr int headings=7,points=384;
  for(int k=0;k<headings;++k) for(int j=0;j<points;++j)
    rays.push_back({(3*k+5*j)%201-100,(k+11*j)%15-7,(17*k+9*j)%13-6});
  Correlation cpu(false);
  const auto scores=cpu.run(v,bases,rays,headings);
  ASSERT_EQ(scores.size(),headings*bases.size());
  for(int k=0;k<headings;++k) for(size_t i=0;i<bases.size();++i){
    const auto p=bases[i];
    int sum=0;
    for(int j=k*points;j<(k+1)*points;++j){
      const auto r=rays[j];
      const int x=p.x+r.x,y=p.y+r.y,z=p.z+r.z;
      if(x>=0 && x<89 && y>=0 && y<7 && z>=0 && z<5)
        sum+=v.scores[x+89*(y+7*z)];
    }
    ASSERT_EQ(scores[k*bases.size()+i],sum);
  }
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
TEST(Planner, TemporaryPortalClosureDoesNotProveAnIsolatedGoal){
  auto w=hall(true);
  w.mode="adapted";
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  const V2 a(-3.,0.),b(2.,0.);
  ASSERT_TRUE(planner.plan(a,b,{},0.).valid());
  const auto unavailable=planner.plan(a,b,{},0.,0);
  EXPECT_FALSE(unavailable.valid());
  EXPECT_FALSE(unavailable.disconnected);
}

TEST(Navigation, OnlyConfirmedStaticIslandsAbortAndAllowTheNextGoal){
  auto w=hall();w.mode="adapted";
  for(int i=0;i<int(w.terrain.size());++i)
    if(std::abs(w.center(i).x())<.15) w.terrain[i].blocked=1;
  w.distances();
  for(int trial=0;trial<4;++trial){
    PlannerConfig cfg;cfg.field_grade=trial!=1;
    Navigator nav(w,cfg);
    nav.fixedMap(trial!=2);
    Gimbal g;
    g.connected=g.want_upright=true;
    g.joints.roll=kPi/2;
    Perception scene(w);
    auto m=stationary({-2.,0.});
    ASSERT_TRUE(nav.accept({{2.,0.},0.},1.));
    bool rejected=false;
    for(int i=0;i<90;++i){
      m.t=g.joints.t=1.+i*.02;
      scene.stamp=1.+(i/5)*.10;
      if(trial==3 && i%23==0) nav.hold();
      const auto cmd=nav.update(m,scene,g,m.t);
      EXPECT_FALSE(cmd.success);
      if(!trial){
        EXPECT_TRUE(cmd.world.isZero());
        EXPECT_EQ(cmd.yaw_rate,0.);
      }
      if(cmd.abort){
        EXPECT_GE(m.t,1.80);
        EXPECT_EQ(nav.detail(),"NO_STATIC_ROUTE");
        rejected=true;
        break;
      }
    }
    EXPECT_EQ(rejected,trial==0)<<trial;
    if(rejected){
      ASSERT_TRUE(nav.accept({{-1.,.2},0.},3.));
      m.t=g.joints.t=scene.stamp=3.;
      EXPECT_FALSE(nav.update(m,scene,g,m.t).abort);
      EXPECT_TRUE(nav.plan().valid());
    }
  }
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

TEST(Planner, FieldExitBendsOnlyBeyondTheAxialStrip){
  for(double sign:{-1.,1.}) for(double bank:{0.,-.215,.215}){
    SCOPED_TRACE(sign);
    SCOPED_TRACE(bank);
    auto w=axialAisle();
    if(bank) w.terrain[w.cell({-1.35,bank})].slope=.09;
    w.distances();
    PlannerConfig cfg;
    cfg.field_grade=true;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),2u);
    const auto& gate=planner.links().front();
    const V2 target(3.44,sign*1.98);
    const auto trip=planner.plan(gate.exit,target,{},1.);
    ASSERT_TRUE(trip.valid());
    ASSERT_EQ(trip.lane.has_value(),bank==0.);
    if(bank) continue;
    EXPECT_FALSE(trip.lane->incoming);
    EXPECT_GT(trip.lane->length,1.60);
    EXPECT_LT((trip.points.back().p-target).norm(),1.e-6);
    V2 last=gate.exit;
    for(const auto& x:trip.points){
      if(x.s<trip.lane->length) {EXPECT_NEAR(x.p.y(),gate.exit.y(),.001);}
      EXPECT_TRUE(planner.spinSegment(last,x.p));
      last=x.p;
    }
    cfg.field_grade=false;
    EXPECT_FALSE(Planner(w,cfg).plan(gate.exit,target,{},1.).lane);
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

TEST(Planner, FieldClimbReappliesToeLimitAfterAnIsolatedBank){
  auto w=hall(true);
  auto& gate=w.gates.front();
  gate.minus_wall=1.55;
  gate.plus_wall=1.30;
  for(int i=0;i<w.w*w.h;++i){
    const auto p=w.center(i);
    auto& ground=w.terrain[i];
    ground.z=std::clamp(.20*p.x(),0.,.20);
    if(p.x()>0. && p.x()<1.) ground.slope=.20;
    if(p.y()>.15 && p.x()<-1.15 && p.x()>-1.45) ground.slope=.09;
  }
  PlannerConfig cfg;
  Planner normal(w,cfg);
  cfg.field_grade=true;
  Planner field(w,cfg);
  ASSERT_EQ(field.links().size(),2u);
  ASSERT_EQ(normal.links().size(),2u);
  for(size_t j=0;j<2;++j){
    const auto& edge=field.links()[j];
    const auto& ref=normal.links()[j];
    if(edge.dir().x()<0.){
      EXPECT_EQ(edge.limits,ref.limits);
      continue;
    }
    EXPECT_GT(ref.speed(edge.exit.x()+.25),1.);
    EXPECT_LE(edge.speed(edge.exit.x()+.25),.711);
    EXPECT_GT(edge.travel_time,ref.travel_time);
    ASSERT_EQ(edge.limits.size(),ref.limits.size());
    for(size_t k=0;k<edge.limits.size();++k) EXPECT_LE(edge.limits[k],ref.limits[k]);
  }
}

TEST(Planner, SurveyedGradientSpikeNeedsIndependentHeightSupport){
  auto w=hall(true);
  w.mode="adapted";
  w.gates.front().minus_wall=w.gates.front().plus_wall=1.65;
  for(int i=0;i<w.w*w.h;++i){
    const double x=w.center(i).x();
    w.terrain[i].z=std::clamp(.10+.20*x,0.,.20);
    w.terrain[i].slope=std::abs(x)<.5?.20:0.;
  }
  PlannerConfig cfg;
  cfg.field_grade=true;
  auto approach=[&](){
    Planner p(w,cfg);
    for(const auto& edge:p.links()) if(edge.dir().x()>0.) return edge.limits.back();
    return -1.;
  };
  const int spike=w.cell({0.,-.215}),neighbour=w.cell({.05,-.215});
  const double clear=approach();
  ASSERT_GT(clear,1.);
  w.terrain[spike].slope=.251;
  EXPECT_EQ(approach(),clear);
  w.terrain[neighbour].slope=.25;
  EXPECT_LT(approach(),clear);
  w.terrain[neighbour].slope=.20;
  w.terrain[spike].z+=.025;
  EXPECT_LT(approach(),clear);
  w.terrain[spike].z-=.025;
  w.terrain[spike].slope=.30;
  EXPECT_LT(approach(),clear);
  w.terrain[spike].slope=.251;
  cfg.field_grade=false;
  EXPECT_LT(approach(),clear);
}

TEST(Planner, FieldShallowRampSeparatesTyreImpactsAndRetainsLevelCruise){
  auto w=hall(true);
  w.gates.front().minus_wall=1.65;
  w.gates.front().plus_wall=1.65;
  for(int i=0;i<w.w*w.h;++i){
    const double x=w.center(i).x();
    w.terrain[i].z=std::clamp(.05-.20*x,0.,.20);
    w.terrain[i].slope=(x>-.75 && x<.25)?.20:0.;
  }
  PlannerConfig cfg;
  cfg.drive_delay=.015;
  Planner baseline(w,cfg);
  cfg.field_grade=true;
  Planner field(w,cfg);
  ASSERT_EQ(field.links().size(),2u);
  ASSERT_EQ(baseline.links().size(),2u);
  for(size_t i=0;i<2;++i){
    const auto& edge=field.links()[i];
    const double entry=std::abs(edge.exit.x());
    const auto& previous=baseline.links()[i];
    ASSERT_EQ(edge.limits.size(),previous.limits.size());
    for(size_t k=0;k<edge.limits.size();++k) EXPECT_LE(edge.limits[k],previous.limits[k]+1.e-10);
    if(edge.dir().x()<0.){
      EXPECT_LE(edge.speed(entry+.45),.611);
      EXPECT_LE(edge.speed(entry+.04),.761);
    }else{
      EXPECT_LE(edge.speed(entry-.04),.551);
      EXPECT_LE(edge.speed(entry-.45),.406);
      EXPECT_GT(edge.speed(entry-1.1),.80);
    }
  }
}

TEST(PassageControl, FollowRisingProfileOnlyAfterRearAxleLanding){
  Passage p;
  p.spacing=.05;
  p.limits.resize(41,1.27);
  for(int i=17;i<=40;++i) p.limits[i]=std::max(.405,1.27-.08*(i-17));
  const double limit=p.speed(1.20);
  EXPECT_DOUBLE_EQ(p.recover(1.20,.62,limit,.015),limit);
  p.level_runout=1.30;
  EXPECT_GT(p.recover(1.20,.62,limit,.015),limit);
  EXPECT_LE(p.recover(1.20,.62,limit,.015),p.speed(1.10));
  EXPECT_DOUBLE_EQ(p.recover(1.20,.62,limit,.04),limit);
  EXPECT_DOUBLE_EQ(p.recover(1.20,.80,limit,.015),limit);
  EXPECT_DOUBLE_EQ(p.recover(1.20,.62,limit-.03,.015),limit-.03);
  EXPECT_DOUBLE_EQ(p.recover(1.35,.30,p.speed(1.35),.015),p.speed(1.35));
  p.limits[22]=.34;
  EXPECT_DOUBLE_EQ(p.recover(1.20,.62,limit,.015),limit);
}

TEST(PassageControl, RelievesOnlySmallLoadedYawErrorsDuringPitchRise){
  for(double s:{1.,-1.}){
    const double u=.72*s, error=.030*s;
    EXPECT_NEAR(gradeYaw(u,error,0.,.235,.42),.18*s,1.e-9);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.202,.42),u);
    EXPECT_NEAR(gradeYaw(u,error,0.,.202,.42,.195),.18*s,1.e-9);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.202,.42,.28),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.162,.32,.195),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.198,.09,.195),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,-.25*s,.20,.33,.195),u);
    EXPECT_DOUBLE_EQ(gradeYaw(-u,error,0.,.20,.33,.195),-u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.202,-.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,.42*s,.202,.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,-.235,.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.235,-.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,0.,.235,0.),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,.6*s,.235,.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,.060*s,0.,.235,.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(u,error,-.38*s,.235,.42),u);
    EXPECT_DOUBLE_EQ(gradeYaw(-u,error,0.,.235,.42),-u);
  }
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

TEST(Planner, DelayedSteeringReservesBothAxlesAtASteepUphillToe){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    w.gates.front().minus_wall=1.3;
    w.gates.front().plus_wall=1.3;
    for(int i=0;i<w.w*w.h;++i){
      const double x=sign*w.center(i).x();
      w.terrain[i].z=std::clamp(.12+.27*x,0.,.24);
      w.terrain[i].slope=std::abs(x)<.45?.27:0.;
    }
    PlannerConfig cfg;
    Planner nominal(w,cfg);
    cfg.drive_delay=.015;
    Planner delayed(w,cfg);
    cfg.drive_delay=.040;
    Planner slow(w,cfg);
    ASSERT_EQ(delayed.links().size(),2u);
    ASSERT_EQ(nominal.links().size(),delayed.links().size());
    ASSERT_EQ(slow.links().size(),delayed.links().size());
    for(size_t i=0;i<delayed.links().size();++i){
      const auto& lane=delayed.links()[i];
      const auto& base=nominal.links()[i];
      if(lane.dir().x()*sign<0.){
        EXPECT_EQ(lane.limits,base.limits);
        continue;
      }
      for(double centre:{-.67,-.23}){
        const double remaining=sign*lane.exit.x()-centre;
        EXPECT_GT(base.speed(remaining),.81);
        EXPECT_NEAR(lane.speed(remaining),.218/(.218/.84+.015),1.e-6);
        EXPECT_NEAR(slow.links()[i].speed(remaining),.218/(.218/.84+.040),1.e-6);
      }
      EXPECT_GT(lane.travel_time,base.travel_time);
      EXPECT_DOUBLE_EQ(lane.speed(.1),base.speed(.1));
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
  PlannerConfig delayed_cfg;
  delayed_cfg.drive_delay=.015;
  Planner delayed(w,delayed_cfg);
  ASSERT_EQ(delayed.links().size(),p.links().size());
  for(size_t i=0;i<p.links().size();++i)
    EXPECT_EQ(delayed.links()[i].limits,p.links()[i].limits);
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
  for(size_t i=0;i<steep.links().size();++i){
    const auto& edge=steep.links()[i];
    EXPECT_LE(edge.speed(std::abs(edge.exit.x())),.85);
    EXPECT_NEAR(edge.grade_cost,p.links()[i].grade_cost,1.e-6);
  }
  // A steep feature on both wheel tracks should affect path selection
  // even when the centreline elevations have not changed.
  for(int i=0;i<w.w*w.h;++i){
    const auto at=w.center(i);
    if(std::abs(at.x())<.32 && std::abs(at.y())>.15) w.terrain[i].slope=.28;
  }
  Planner confirmed(w,{});
  ASSERT_EQ(confirmed.links().size(),2u);
  for(size_t i=0;i<confirmed.links().size();++i)
    EXPECT_GT(confirmed.links()[i].grade_cost,p.links()[i].grade_cost+.40);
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

TEST(Planner, DownhillLandingLimitChangesOnlyTheDescendingLink){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    for(int i=0;i<w.w*w.h;++i){
      const double x=sign*w.center(i).x();
      w.terrain[i].z=std::clamp(.15-.27*x,0.,.20);
      w.terrain[i].slope=x>-.19 && x<.56?.27:0.;
    }
    PlannerConfig cfg;cfg.drive_delay=.015;
    Planner original(w,cfg);
    cfg.landing_limit=.50;
    Planner limited(w,cfg);
    ASSERT_EQ(original.links().size(),2u);
    ASSERT_EQ(limited.links().size(),2u);
    for(size_t i=0;i<2;++i){
      const auto& prior=original.links()[i];
      const auto& edge=limited.links()[i];
      ASSERT_EQ(edge.limits.size(),prior.limits.size());
      if(sign*edge.dir().x()<0.){
        EXPECT_EQ(edge.limits,prior.limits);
        continue;
      }
      for(size_t j=0;j<edge.limits.size();++j) EXPECT_LE(edge.limits[j],prior.limits[j]);
      EXPECT_LE(edge.speed(.64),.50);
      EXPECT_GT(edge.travel_time,prior.travel_time);
      EXPECT_LE(edge.speed(.13),.37);
    }
  }
}

TEST(Planner, KeepOriginalGoalAndReservationsWhenApproachingADistantQueue){
  auto w=hall();w.mode="adapted";
  PlannerConfig cfg;
  const V2 start(-2.8,0.),goal(2.,0.);
  Track car{6,8,goal,V2::Zero(),.43,4.,3.};
  for(bool field:{false,true}){
    cfg.field_grade=field;
    Planner planner(w,cfg);
    auto approach=[&](V2 from){return planner.busyApproach(from,goal,{car},4.,-1,0.,0.,0.);};
    EXPECT_EQ(planner.plan(start,goal,{car},4.).error,"GOAL_OCCUPIED");
    auto hold=approach(start);
    ASSERT_EQ(field,hold.valid());
    if(field){
      ASSERT_TRUE(hold.yielding);
      EXPECT_FALSE(hold.crossing);
      EXPECT_GT((hold.points.back().p-start).norm(),1.);
      EXPECT_GT((hold.points.back().p-goal).norm(),1.32);
      EXPECT_FALSE(approach(hold.points.back().p).valid());
      EXPECT_EQ(planner.plan(start,goal,{car},4.).error,"GOAL_OCCUPIED");
      EXPECT_TRUE(planner.plan(start,goal,{},4.).valid());
    }
  }
}

TEST(Planner, ARemoteQueueCannotOpenAReservedGateOrItsExit){
  auto w=hall(true);w.mode="adapted";
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  const V2 from(-2.8,0.),to(3.35,0.);
  Track car{2,9,to,V2::Zero(),.46,4.,3.};
  auto candidate=[&](const std::vector<Track>& tracks){
    return planner.busyApproach(from,to,tracks,4.1,-1,0.,0.,2.);
  };
  auto waiting=candidate({car});
  ASSERT_TRUE(waiting.valid());
  ASSERT_TRUE(waiting.crossing);
  EXPECT_LT(waiting.points.back().p.x(),0.);
  const auto portal=*waiting.crossing;
  for(const V2& block:std::array<V2,3>{portal.entry,V2::Zero(),portal.exit}){
    Track other{3,8,block,V2::Zero(),.42,4.,3.};
    EXPECT_FALSE(candidate({car,other}).valid());
  }
  EXPECT_EQ(planner.plan(from,to,{car},4.1).error,"GOAL_OCCUPIED");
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

TEST(Planner, YieldToAnEmergingNeighbourBeforeItsFilteredSpeedCatchesUp){
  auto w=hall();
  Planner planner(w,{});
  const V2 start(-.54,.83);
  Track o{1,25,V2::Zero(),{0.,.23},.47,2.,.1};
  o.last_step={-.005,.042};o.step_dt=.10;
  auto slide=[&]{return planner.yieldVelocity(start,V2::Zero(),{o},2.12);};
  EXPECT_LT(slide().x(),-.25);
  EXPECT_GT(slide().norm(),.80);
  EXPECT_LE(slide().norm(),1.12+1.e-8);
  EXPECT_TRUE(planner.yieldVelocity(start,V2::Zero(),{o},2.31).isZero());
  o.last_step.y()=-.04;EXPECT_TRUE(slide().isZero());
  o.last_step.y()=.04;o.unseen=true;EXPECT_TRUE(slide().isZero());
  o.unseen=false;o.hits=2;EXPECT_TRUE(slide().isZero());
  o.hits=25;o.quiet=6;EXPECT_TRUE(slide().isZero());
}

TEST(Planner, AConfirmedSlowDepartureSurvivesOneLowVelocityUpdateWithoutInventingSteps){
  auto w=hall();
  Planner planner(w,{});
  const V2 p(-.31,.92);
  const ParkedApproach face{2,1,1,p};
  Track car{2,25,V2::Zero(),V2::Zero(),.46,4.,2.};
  car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},8};
  ParkingDeparture guard;
  EXPECT_FALSE(guard.observe(face,p,{car},4.08));
  car.stamp=4.1;car.p.y()=.082;car.v.y()=.23;car.quiet=0;
  ASSERT_TRUE(guard.observe(face,p,{car},4.18));
  car.stamp=4.2;car.p.y()=.18;car.v.y()=.14;
  auto projection=guard.observe({},p,{car},4.32);
  ASSERT_TRUE(projection);
  EXPECT_TRUE(projection->closing_face);
  EXPECT_TRUE(projection->last_step.isZero());
  EXPECT_DOUBLE_EQ(projection->stamp,4.1);
  const V2 v(-.29,.08);
  auto exit=[&](double t){return planner.yieldVelocity(p,v,{car,*projection},t);};
  EXPECT_LT(exit(4.32).x(),-.35);
  EXPECT_TRUE(exit(4.74).isZero());
  EXPECT_TRUE(planner.yieldVelocity(p,v,{car,*projection},4.32,
      [](const V2&){return false;}).isZero());
  projection->closing_face=false;
  EXPECT_TRUE(exit(4.32).isZero());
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
TEST(Planner, TwoCoherentStepsReserveBrakingWithoutClaimingAVelocity){
  const V2 start(-1.15,-.58),velocity(1.18,-1.1),command(1.22,-1.11);
  Track car{1,20,V2::Zero(),V2::Zero(),.47,2.,.4};
  car.correct({.02,-.055},.47,2.1);
  EXPECT_EQ(car.brake_hint,V2::Zero());
  car.correct({-.02,-.115},.47,2.2);
  EXPECT_NEAR(car.brake_hint.y(),-.575,1.e-7);
  EXPECT_NEAR(car.brake_hint.x(),0.,1.e-7);
  // Isolate the safety check from the nominal reporting track.
  car.v.setZero();
  EXPECT_TRUE(car.crossesStop(start,velocity,command,2.23));
  EXPECT_FALSE(car.crossesStop(start,velocity,-command,2.23));
  EXPECT_FALSE(car.crossesStop(start,velocity,command,2.40));
  EXPECT_EQ(car.position(2.4),car.p);
  car.correct({-.02,-.065},.47,2.3);
  EXPECT_TRUE(car.brake_hint.isZero());
}
TEST(Planner, InFlightCommandAndDelayedFeedbackExtendTheStop){
  Track car{1,9,V2::Zero(),{0.,-.55},.46,2.,.4};
  const V2 start(-1.342,-.42),velocity(1.1,-.4),command(.63,-.42);
  EXPECT_FALSE(car.crossesStop(start,velocity,command,2.08));
  EXPECT_TRUE(car.crossesStop(start,velocity,command,2.08,.055));
  EXPECT_FALSE(car.crossesStop(start,velocity,-command,2.08,.055));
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

TEST(Planner, ABlindEscapeCannotEclipseAnObservedSafeDirection){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  const V2 start(-.71,0.),goal(1.,0.);
  std::vector<Track> cars={{1,9,{0.,0.},{0.,0.},.44,1.,.2}};
  const V2 unconstrained=planner.escape(start,goal,cars,1.);
  ASSERT_LT(unconstrained.x(),-.08);
  for(double side:{-1.,1.}){
    const auto visible=[&](const V2& u){return u.y()*side>.22;};
    ASSERT_FALSE(visible(unconstrained));
    const V2 alternate=planner.escape(start,goal,cars,1.,visible);
    EXPECT_NEAR(alternate.norm(),.42,1.e-6);
    EXPECT_LT(alternate.x(),-.09);
    EXPECT_TRUE(visible(alternate));
  }
  EXPECT_TRUE(planner.escape(start,goal,cars,1.,[](const V2&){return false;}).isZero());
  cars.push_back({2,5,{-1.42,0},{0,0},.44,1.,.2});
  EXPECT_TRUE(planner.escape(start,goal,cars,1.,[](const V2&){return true;}).isZero());
}

TEST(Planner, PreserveTheTurningDiskDuringADiscretionaryBackoff){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  for(double sign:{-1.,1.}){
    Planner planner(w,cfg);
    const V2 p(0.,sign*2.00),coast(0.,sign*.36);
    const V2 along(-.42,0.),toward(0.,sign*.42);
    ASSERT_TRUE(planner.spinClear(p));
    EXPECT_TRUE(planner.backoffSweep(p,V2::Zero(),along));
    EXPECT_FALSE(planner.backoffSweep(p,V2::Zero(),toward));
    EXPECT_TRUE(planner.backoffSweep(p,V2::Zero(),.35*toward));
    EXPECT_FALSE(planner.backoffSweep(p,coast,.35*toward));
    const std::vector<Track> cars={{1,9,p+V2(.71,0.),V2::Zero(),.44,1.,.2}};
    ASSERT_EQ(planner.plan(p,{-2.,0.},cars,1.).error,"START_OCCUPIED");
    ASSERT_FALSE(planner.spinSegment(p,p+.37*along));
    EXPECT_TRUE(planner.backoffSweep(p,V2::Zero(),along));
    EXPECT_FALSE(planner.backoffSweep(p,V2::Zero(),toward));
    const auto observed=[&](const V2& step){return planner.backoffSweep(p,coast,step);};
    const auto escape=planner.escape(p,{-2.,0.},cars,1.,observed);
    EXPECT_LT(escape.x(),-.1);
    EXPECT_TRUE(observed(escape));
    EXPECT_EQ(planner.plan(p,{-2.,0.},cars,1.).error,"START_OCCUPIED");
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

TEST(Planner, AVerifiedDiagonalCanLeaveTheLiveStartMaskWithoutOpeningIt){
  PlannerConfig cfg;cfg.field_grade=true;
  const V2 start(-.30,.72),goal(-2.,.72);
  const auto visible=[](const V2& u){return u.x()<-.54*u.norm() && u.y()>.48*u.norm();};
  std::vector<Track> cars={{1,24,V2::Zero(),V2::Zero(),.47,1.,.1}};
  const auto w=hall();
  Planner planner(w,cfg);
  ASSERT_EQ(planner.plan(start,goal,cars,1.).error,"START_OCCUPIED");
  EXPECT_FALSE(planner.spinSegment(start,start));
  const auto move=planner.escape(start,goal,cars,1.,visible,1.06,V2(-.03,.02));
  ASSERT_NEAR(move.norm(),1.06,1.e-6);
  EXPECT_TRUE(visible(move));
  EXPECT_GT((start+.25*move).norm(),start.norm()+.20);
  EXPECT_FALSE(planner.spinSegment(start,start+.37*move));
  EXPECT_EQ(planner.plan(start,goal,cars,1.).error,"START_OCCUPIED");
  const auto veto=[](const V2&){return false;};
  EXPECT_TRUE(planner.escape(start,goal,cars,1.,veto,1.06).isZero());
  EXPECT_TRUE(planner.escape(start,goal,cars,1.5,visible,1.06).isZero());
  EXPECT_TRUE(planner.escape(start,goal,cars,1.,visible,1.06,V2::UnitY()).isZero());
  auto missing=cars;missing.front().unseen=true;
  EXPECT_TRUE(planner.escape(start,goal,missing,1.,visible,1.06).isZero());
  auto pair=cars;pair.push_back({2,20,start+V2(-.62,.34),V2::Zero(),.46,1.,.2});
  EXPECT_TRUE(planner.escape(start,goal,pair,1.,visible,1.06).isZero());
  auto wall=w;
  for(int i=0;i<wall.w*wall.h;++i)
    if(wall.center(i).y()>=1.20) wall.terrain[i].blocked=1;
  wall.distances();
  Planner blocked(wall,cfg);
  ASSERT_TRUE(blocked.spinClear(start));
  EXPECT_EQ(blocked.plan(start,goal,cars,1.).error,"START_OCCUPIED");
  EXPECT_TRUE(blocked.escape(start,goal,cars,1.,visible,1.06).isZero());
}

TEST(Planner, FasterExitRequiresTheActualSpeedToPassEveryVeto){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner field(w,cfg),plain(w,{});
  const V2 start(-.71,0.),goal(1.,0.);
  std::vector<Track> cars={{1,9,{0.,0.},{0.,0.},.44,1.,.2}};
  const auto check=[](const V2& u){
    return u.x()<-.50 && u.y()>.53 && u.norm()<=1.06+1.e-7;
  };
  EXPECT_TRUE(field.escape(start,goal,cars,1.,{},.96).isZero());
  EXPECT_TRUE(plain.escape(start,goal,cars,1.,check,.96).isZero());
  EXPECT_TRUE(field.escape(start,goal,cars,1.,check,-.86).isZero());
  const auto motion=field.escape(start,goal,cars,1.,check,1.2);
  EXPECT_NEAR(motion.norm(),1.06,1.e-6);
  EXPECT_TRUE(check(motion));
  EXPECT_TRUE(field.escape(start,goal,cars,1.,[](const V2& u){return u.norm()<.8;},1.).isZero());
  cars.push_back({2,5,{-1.42,0},{0,0},.44,1.,.2});
  EXPECT_TRUE(field.escape(start,goal,cars,1.,check,1.).isZero());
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

TEST(Planner, ReserveCoastAtATightProjectedStopWithoutMovingAlongTheWall){
  auto w=hall();
  Planner planner(w,{});
  for(double side:{-1.,1.}){
    V2 goal(1.23,side*2.175);
    const auto q=planner.terminal(goal,0.);
    ASSERT_TRUE(q);
    EXPECT_DOUBLE_EQ(q->x(),goal.x());
    EXPECT_LT((*q-goal).norm(),.024);
    const V2 jitter=*q+V2(0.,.006*side);
    EXPECT_TRUE(planner.fixedHeading(*q,jitter,0.));
    EXPECT_TRUE(planner.plan(jitter,{.20,0.},{},1.).valid());
    EXPECT_FALSE(planner.poseClear(goal,0.));
    EXPECT_FALSE(planner.terminal(goal+V2(0.,side*.016),0.));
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

TEST(Perception, AClippedMovingCornerMustAgreeWithBothAxesAndCannotRenewItsOwnSpan){
  Track a{5,16,{0.,0.},{-.72,0.},.47,2.,1.};
  a.observed_span={.61,.52};
  a.span_stamp=a.moving_stamp=1.44;
  a.span_count=4;
  a.inbound=a.v;
  const Track::Bounds corner{{-.375,.19},{-.17,.26},0};
  auto accepted=[&](Track car){
    return car.correctFragment(corner,.27,2.10);
  };
  EXPECT_FALSE(accepted(a));  // no dense field strip
  a.strip={corner.low,corner.high,98};
  auto stale=a;stale.span_stamp=.93;
  EXPECT_FALSE(accepted(stale));
  auto turning=a;turning.v.y()=.4;
  EXPECT_FALSE(accepted(turning));
  auto shifted=a;shifted.p.y()=.10;
  EXPECT_FALSE(accepted(shifted));
  auto short_view=a;short_view.strip.observations=11;
  EXPECT_FALSE(accepted(short_view));
  ASSERT_TRUE(a.correctFragment(corner,.27,2.10));
  EXPECT_NEAR(a.p.y(),0.,.005);
  EXPECT_NEAR(a.v.x(),-.72,.015);
  EXPECT_GE(a.radius,.47);
  EXPECT_DOUBLE_EQ(a.span_stamp,1.44);
  EXPECT_DOUBLE_EQ(a.moving_stamp,1.44);
}

TEST(Perception, AFullReturnAfterATurnUsesBothMeasuredEdgesWithoutDeclaringAStop){
  auto replay=[](bool field){
    Tracker tracker;
    for(int i=0;i<=10;++i){
      const double t=1.+(i==10?1.70:.1*i);
      const V2 p(i==10?.83:.08*i,.04);
      const V2 half(.31,.255);
      std::vector<Track> bodies{{0,1,p,V2::Zero(),.47,t,t}};
      auto& car=bodies.front();
      car.box=car.measured={p-half,p+half,1};
      if(field) car.strip={p-half,p+half,113};
      tracker.match(bodies,t,field);
    }
    EXPECT_EQ(tracker.tracks().size(),1u);
    return tracker.tracks().back();
  };
  auto field=replay(true);
  EXPECT_NEAR(field.p.x(),.83,1.e-6);
  EXPECT_FALSE(field.parked());
  EXPECT_EQ(field.hits,11);
  EXPECT_GT(replay(false).p.x(),.91);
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

TEST(Perception, AFullParkedFaceCanExplainTwoSliversOnlyOnTheSameSide){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 n=sign*V2::Unit(k),u=V2::Unit(1-k);
    const V2 half=.32*u+.27*n.cwiseAbs();
    Tracker base;
    for(int i=0;i<16;++i){
      const double t=1.+.10*i;
      std::vector<Track> views{{0,1,V2::Zero(),V2::Zero(),.47,t,t}};
      views[0].box=views[0].measured={-half,half,1};
      views[0].strip={-half,half,960};
      base.match(views,t,true);
    }
    ASSERT_EQ(base.tracks().size(),1u);
    ASSERT_TRUE(base.tracks()[0].shapeKnown());
    const int count=base.tracks()[0].measured.observations;
    for(int variant=0;variant<=10;++variant){
      Tracker scan=base;
      double t=variant==6?2.7:2.6;
      if(variant>=7){
        // A single wide, thin return can connect the last broad body
        // to two patches. A second crop or an opposite face cannot.
        const V2 extent=(variant==8?.20:.28)*u+.03*n.cwiseAbs();
        const V2 centre=(variant==9?-.23:.23)*n;
        for(int i=0;i<(variant==10?2:1);++i,t+=.1){
          std::vector<Track> edge{{0,1,centre,V2::Zero(),.36,t,t}};
          edge[0].box={centre-extent,centre+extent,0};
          edge[0].strip={centre-extent,centre+extent,465};
          scan.match(edge,t,true);
        }
      }
      std::vector<Track> detections;
      const auto add=[&](V2 centre,int hits){
        const V2 extent=.055*u+.03*n.cwiseAbs();
        detections.push_back({0,1,centre,V2::Zero(),.20,t,t});
        detections.back().box={centre-extent,centre+extent,0};
        detections.back().strip={centre-extent,centre+extent,hits};
      };
      add(-.124*u+.215*n,34);
      add((variant==1?.31:.235)*u+(variant==2?-.23:.244)*n,variant==3?11:73);
      if(variant==4) detections.back().split_axis=1-k;
      scan.match(detections,t,variant!=5);
      const bool one=variant==0 || variant==7;
      ASSERT_EQ(scan.tracks().size(),one?1u:2u)<<variant;
      if(!one) continue;
      const auto& car=scan.tracks().front();
      EXPECT_EQ(car.measured.observations,count);
      EXPECT_TRUE(car.shapeKnown());
      EXPECT_TRUE(car.v.isZero());
      EXPECT_LE(car.strip.observations,73); // no synthetic full face
      EXPECT_NEAR(sign>0?car.box.high[k]:-car.box.low[k],.274,1.e-7);
    }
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

TEST(Perception, TwoBroadAdvancingEdgesCanRevealMotionBeforeTheCentreFilter){
  for(int axis:{0,1}) for(int sign:{-1,1}){
    const V2 direction=sign*V2::Unit(axis);
    for(int challenge=0;challenge<7;++challenge){
      Tracker tracker;
      auto view=[&](double t,double near,double far,bool broad=true,bool split=false){
        V2 low=V2::Constant(-.25),high=V2::Constant(.25);
        (sign>0?high:low)[axis]+=sign*near;
        (sign>0?low:high)[axis]+=sign*far;
        std::vector<Track> detections={{0,1,.5*(low+high),V2::Zero(),.46,t,t}};
        detections[0].box={low,high,1};
        detections[0].measured={low,high,int(broad)};
        if(split) detections[0].split_axis=axis;
        tracker.match(detections,t);
      };
      for(int i=0;i<=14;++i) view(.1*i,0.,0.);
      ASSERT_TRUE(tracker.tracks().front().shapeKnown());
      // An advancing silhouette, a single jump, a widening view, a
      // clipped view, an uncertain split, a missed frame, and a reversal.
      view(1.5,challenge==1?0.:.022,challenge==2?0.:.026,
           challenge!=3,challenge==4);
      ASSERT_TRUE(tracker.tracks().front().parked());
      view(challenge==5?1.7:1.6,challenge==6?.003:.058,challenge==2?0.:.019);
      ASSERT_EQ(tracker.tracks().size(),1u);
      const auto& o=tracker.tracks().front();
      EXPECT_EQ(o.hits,17);
      if(challenge==0){
        EXPECT_FALSE(o.parked());
        EXPECT_NEAR(o.v.dot(direction),.29,.001);
        EXPECT_FALSE(o.shapeKnown());
        EXPECT_GE(o.radius,.45);
      } else {
        EXPECT_TRUE(o.parked())<<challenge;
        EXPECT_TRUE(o.v.isZero())<<challenge;
      }
    }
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
TEST(Perception, AChangingPartitionDoesNotImmediatelyLaunchATrack){
  for(int axis:{0,1}){
    Tracker tracker;
    for(int k=0;k<5;++k){
      V2 p(.07*k,.07*k);
      double t=1.+.10*k;
      std::vector<Track> faces={{0,1,p,V2::Zero(),.39,t,t}};
      faces[0].split_axis=axis;
      tracker.match(faces,t);
      ASSERT_EQ(tracker.tracks().size(),1u);
      const auto& v=tracker.tracks().front().v;
      if(k==1){
        EXPECT_LT(v[axis],.10);
        EXPECT_GT(v[1-axis],.20);
      }
      if(k==4) {EXPECT_GT(v.minCoeff(),.40);}
    }
  }
}
TEST(Perception, DiagonalNeighboursAreSplitAcrossTheirCompactFaces){
  auto world=hall();
  for(int axis:{0,1}){
    Perception scene(world);
    auto m=stationary({-1.65,-.48});
    m.t=1.;
    Cloud cloud;
    for(double sign:{-1.,1.}) for(int i=0;i<=10;++i) for(int j=0;j<=15;++j){
      V3 p(0.,0.,.14);
      p[axis]=sign*(.05+.04*i);
      p[1-axis]=sign*(-.10+.04*j);
      cloud.push_back((m.sensor.inverse()*p).cast<float>());
    }
    scene.observe(cloud,m);
    const auto& seen=scene.detections();
    ASSERT_EQ(seen.size(),2u);
    EXPECT_LT(seen[0].p[axis]*seen[1].p[axis],-.04);
    for(auto& o:seen) EXPECT_LT(o.radius,.5);
  }
}

TEST(Perception, TwoConsistentReturnsBehindACrossingCarProtectOnlyTheObservedPatch){
  const auto w=hall();
  auto m=stationary({-1.7,0.});
  m.sensor={{-1.6,0.,.15},Q::Identity()};
  for(int mode=0;mode<8;++mode){
    OccupancyHistory history;
    m.t=1.1;
    Track near{3,12,{-.35,.23},{0.,-.52},.44,m.t,.1};
    Track far{4,1,{1.25,.10},V2::Zero(),.32,1.,1.};
    far.correct({1.23,.10},.35,m.t);
    if(mode==1) far.hits=1;
    if(mode==2) near.p.y()=1.;
    if(mode==3) near.stamp=.89;
    if(mode==4) far.split_axis=0;
    if(mode==5) far.last_step.x()=.12;
    if(mode==6) far.step_dt=.28;
    if(mode==7) near.p.x()=1.8;
    history.observe(w,{},m,{near,far});
    std::vector<Track> active{far};
    history.append(1.18,active);
    EXPECT_EQ(active.size(),1u);
    active.clear();
    history.append(2.98,active);
    if(mode){ EXPECT_TRUE(active.empty());continue; }
    ASSERT_EQ(active.size(),1u);
    EXPECT_EQ(active.front().id,far.id);
    EXPECT_TRUE(active.front().unseen);
    EXPECT_TRUE(active.front().v.isZero());
    EXPECT_FALSE(active.front().shapeKnown());
    EXPECT_GE(active.front().radius,.55);
    EXPECT_DOUBLE_EQ(active.front().stamp,far.stamp);
    active.clear();history.append(4.12,active);
    EXPECT_TRUE(active.empty());
    // A broader view replaces the tentative reserve immediately.
    far.hits=4;far.stamp=m.t=1.32;far.last_extent=far.radius=.42;
    history.observe(w,{},m,{far});
    history.append(2.42,active);
    ASSERT_EQ(active.size(),1u);
    EXPECT_DOUBLE_EQ(active.front().radius,.42);
  }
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

TEST(Perception, ABrakingAimInsideTheArrivalDiscStillNeedsTheFullLiveEnvelope){
  const auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner field(w,cfg),plain(w,{});
  for(int k:{0,1}) for(double sign:{-1.,1.}){
    const V2 n=sign*V2::Unit(k);
    const V2 goal=.664*n+.29*normal(n);
    Track car{1,19,V2::Zero(),V2::Zero(),.47,2.,1.};
    car.quiet=7;
    car.box=car.measured={V2::Constant(-.25),V2::Constant(.25),9};
    const auto face=field.beside(goal,0.,{car},2.05);
    ASSERT_TRUE(face);
    EXPECT_FALSE(plain.beside(goal,0.,{car},2.05));
    EXPECT_LT(face->goalMargin(car,goal,2.05),ParkedApproach::stopped);
    const auto aim=field.besideAim(*face,goal,{car},2.05);
    EXPECT_LT((aim-goal).norm(),.024);
    EXPECT_GT((aim-goal).dot(n),.020);
    EXPECT_GT(face->margin(car,aim,2.05),ParkedApproach::rolling);
    EXPECT_TRUE(field.besideClear(*face,aim,goal,{car},2.05));
    EXPECT_FALSE(field.besideClear(*face,goal,goal,{car},2.05));
    EXPECT_FALSE(field.besideClear(*face,aim,goal,{car},2.28));
    EXPECT_FALSE(field.besideClear(*face,aim,goal,{car,car},2.05));
    EXPECT_FALSE(field.besideClear(*face,aim,goal-.005*n,{car},2.05));
    car.brake_hint=.12*n;
    EXPECT_FALSE(field.besideClear(*face,aim,goal,{car},2.05));
    car.brake_hint.setZero();car.measured.observations=5;
    EXPECT_FALSE(field.besideClear(*face,aim,goal,{car},2.05));
  }
}

TEST(Perception, FieldPivotKeepsTheSameStoppingPoseAndMoreRoomToWithdraw){
  auto w=hall();
  PlannerConfig cfg;cfg.field_grade=true;
  Planner planner(w,cfg);
  for(int k:{0,1}) for(double sign:{-1.,1.}) for(double side:{-1.,1.}){
    const V2 n=sign*V2::Unit(k),lateral=side*normal(n);
    Track car{1,18,V2::Zero(),V2::Zero(),.47,2.,1.};
    car.quiet=6;
    car.box=car.measured={V2::Constant(-.25),V2::Constant(.25),8};
    const V2 goal=.705*n+.29*lateral;
    auto face=planner.beside(goal,0.,{car},2.);
    ASSERT_TRUE(face);
    EXPECT_GT((face->pivot-goal).dot(n),.25);
    EXPECT_GT((face->pivot-goal).dot(lateral),.15);
    EXPECT_LT((face->pivot-goal).norm(),.34);
    EXPECT_TRUE(planner.besideClear(*face,face->pivot,goal,{car},2.1));
    EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},3.7));
    car.departing=1;
    EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},2.1));
  }
}

TEST(Perception, AShortFixedHeadingDockKeepsTheRequestedPoseAndNeedsALiveFace){
  auto w=hall();
  Planner planner(w,{});
  Track car{1,12,{0.,0.},{0.,0.},.47,2.,1.};
  car.quiet=8;
  car.box={{-.31,-.25},{.31,.25},7};
  const V2 goal{-.29,.705};
  EXPECT_EQ(planner.plan({-2.,.9},goal,{car},2.).error,"GOAL_OCCUPIED");
  const auto face=planner.beside(goal,0.,{car},2.);
  ASSERT_TRUE(face);
  EXPECT_NEAR(face->pivot.x(),goal.x(),1.e-10);
  EXPECT_GT(face->pivot.y(),goal.y());
  EXPECT_NEAR(face->pivot.y()-goal.y(),.225,1.e-10);
  EXPECT_TRUE(planner.plan({-2.,.9},face->pivot,{car},2.).valid());
  EXPECT_TRUE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  EXPECT_FALSE(planner.beside(goal,.16,{car},2.));
  EXPECT_FALSE(planner.beside({0.,.60},0.,{car},2.));
  EXPECT_FALSE(planner.beside({0.,.10},0.,{car},2.));
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{},2.));
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},3.7));
  EXPECT_FALSE(ParkedApproach::aligned(.023,.5));
  EXPECT_TRUE(ParkedApproach::aligned(kPi/2-.02,.06));
  Track approaching{2,8,{.91,.80},{-.86,0.},.4,2.,1.};
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car,approaching},2.));
  car.box.high.y()+=.05;
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  car.measured={{-.31,-.25},{.31,.25},3};
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  car.measured.observations=4;
  EXPECT_TRUE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  car.measured.high.y()+=.022;
  EXPECT_TRUE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  EXPECT_LT(face->margin(car,goal,2.),ParkedApproach::rolling);
  EXPECT_GE(face->goalMargin(car,goal,2.),ParkedApproach::stopped);
  EXPECT_FALSE(ParkedApproach::aligned(.044));
  EXPECT_FALSE(planner.besideClear(*face,goal,goal,{car},2.));
  car.measured.high.y()-=.022;
  car.measured.high.y()+=.04;
  EXPECT_FALSE(planner.besideClear(*face,face->pivot,goal,{car},2.));
  car.measured={};
  car.box.high.y()-=.05;
  car.departing=1;
  EXPECT_FALSE(planner.beside(goal,0.,{car},2.));
  car.departing=0;car.unseen=true;
  EXPECT_FALSE(planner.beside(goal,0.,{car},2.));
  car.unseen=false;car.box.observations=4;
  EXPECT_FALSE(planner.beside(goal,0.,{car},2.));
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

TEST(Perception, DenseNearEdgeStaysVisibleInsideOneOlderExtension){
  for(int i:{0,1}) for(int sign:{-1,1}) for(int variant=0;variant<4;++variant){
    Tracker tracker;
    auto feed=[&](int n,double crop,double shift,int count){
      V2 near=V2::Constant(-.25),far=V2::Constant(.25);
      near[i]=-.30+shift;far[i]=.30-crop+shift;
      if(sign<0){const double tmp=near[i];near[i]=-far[i];far[i]=-tmp;}
      const double t=.1*n;
      std::vector<Track> seen={{0,1,.5*(near+far),V2::Zero(),crop>0.?.41:.46,t,t}};
      auto& d=seen.front();
      d.strip={near,far,count};d.measured=d.box={near,far,1};
      if(n==10) (sign==1?d.measured.low:d.measured.high)[i]-=sign*.038;
      tracker.match(seen,t,true);
    };
    for(int n=1;n<=17;++n) feed(n,0.,0.,580);
    ASSERT_TRUE(tracker.tracks().front().shapeKnown());
    feed(18,.13,0.,580);
    feed(19,variant==3?.15:.26,variant==2?.022:.002,variant==1?16:415);
    ASSERT_EQ(tracker.tracks().size(),1U);
    const auto& car=tracker.tracks().front();
    if(variant==0){
      EXPECT_LT(std::abs(car.last_measurement[i]),.010);
      EXPECT_GE(car.measured.high[i]-car.measured.low[i],.637);
      EXPECT_FALSE(car.departing);
      for(int k=20;k<=24;++k){
        feed(k,.26+.026*(k-19),.003,525);
        const auto& next=tracker.tracks().front();
        EXPECT_TRUE(next.shapeKnown());
        EXPECT_LT(std::abs(next.last_measurement[i]),.010);
        EXPECT_GE(next.measured.high[i]-next.measured.low[i],.637);
      }
      feed(25,.40,.023,555);
      EXPECT_GT(std::abs(tracker.tracks().front().last_measurement[i]),.14);
    } else EXPECT_GT(std::abs(car.last_measurement[i]),.07);
  }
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

TEST(Perception, IsolatedShortEchoesNeedSpatialSupportButARealCloseFaceDoesNotWait){
  auto w=hall();
  Perception scene(w);
  auto m=stationary({0.,0.});
  Cloud scan;
  for(int i=0;i<5;++i)
    scan.push_back((m.sensor.inverse()*V3(.62,-.30+.15*i,.08+.21*(i%2))).cast<float>());
  m.t=1.;
  scene.observe(scan,m);
  EXPECT_TRUE(scene.active(1.).empty());
  for(int i=1;i<=2;++i)
    scan.push_back((m.sensor.inverse()*V3(.62,.03*i,.08+.025*i)).cast<float>());
  m.t=1.1;
  scene.observe(scan,m);
  ASSERT_EQ(scene.active(m.t).size(),1u);
}
TEST(Perception, OnlyIsolatedFirstReturnsWithBackgroundOnBothSidesCanWaitOneScan){
  auto w=hall();
  auto m=stationary({0.,0.});
  m.t=1.;
  auto sample=[&](int obscured,bool pair){
    Cloud cloud;
    for(int i=0;i<6;++i){
      const auto echo=(m.sensor.inverse()*V3(.57,-.22+.10*i,.13)).cast<float>().eval();
      cloud.push_back(echo);
      if(i==obscured) continue;
      Eigen::Vector3f ray=echo.normalized();
      Eigen::Vector3f h=ray.cross(Eigen::Vector3f::UnitZ()).normalized();
      for(int a=-16;a<=16;++a) for(int b=-16;b<=16;++b)
        cloud.push_back(9.f*(ray+.0016f*(a*h+b*ray.cross(h))));
    }
    if(pair) cloud.push_back((m.sensor.inverse()*V3(.58,-.21,.14)).cast<float>());
    return cloud;
  };
  const auto cloud=sample(-1,false);
  Perception control(w),field(w,true);
  control.observe(cloud,m);
  ASSERT_EQ(control.detections().size(),1u);
  field.observe(cloud,m);
  EXPECT_EQ(field.sparse_checks,1);
  EXPECT_TRUE(field.detections().empty());
  m.t+=.1;
  field.observe(cloud,m);
  EXPECT_EQ(field.detections().size(),1u);
  // Never suppress an existing track, a close pair or a group with
  // even one missing background patch.
  m.t+=.1;
  field.observe(cloud,m);
  EXPECT_EQ(field.detections().size(),1u);
  for(const auto& scan:{sample(2,false),sample(-1,true)}){
    field.clear();
    field.observe(scan,m);
    EXPECT_EQ(field.detections().size(),1u);
    EXPECT_EQ(field.sparse_checks,0);
  }
  field.clear();
  m.velocity.x()=1.;
  field.observe(cloud,m);
  EXPECT_EQ(field.detections().size(),1u);
}
TEST(Perception, OnlyOneTruncatedBackgroundCanUseThePreviousExposure){
  auto w=hall();
  auto m=stationary({0.,0.});
  auto sample=[&](bool ghosts,int clipped,bool near){
    Cloud cloud;
    for(int i=0;i<8;++i){
      const V3 p(.57,-.28+.08*i,.14);
      const Eigen::Vector3f echo=(m.sensor.inverse()*p).cast<float>();
      if(ghosts || (near && i==0)) cloud.push_back(echo);
      const auto ray=echo.normalized();
      const auto h=ray.cross(Eigen::Vector3f::UnitZ()).normalized();
      for(int a=i<clipped?5:-16;a<=16;++a) for(int b=-16;b<=16;++b)
        cloud.push_back(9.f*(ray+.0016f*(a*h+b*ray.cross(h))));
    }
    return cloud;
  };
  for(int fault=0;fault<7;++fault){
    m.t=2.;
    Perception scene(w,true);
    scene.observe(sample(false,fault==5?1:0,fault==1),m);
    if(fault==2) scene.clear();
    m.t+=fault==3?.20:.10;
    if(fault==6) m.sensor.p.z()+=.17;
    const auto scan=sample(true,fault==4?2:1,false);
    scene.observe(scan,m);
    EXPECT_EQ(scene.detections().empty(),fault==0) << fault;
    EXPECT_EQ(scene.sparse_checks,int(fault==0)) << fault;
    m.t+=.1;
    scene.observe(scan,m);
    EXPECT_FALSE(scene.detections().empty()) << fault;
  }
}

TEST(Perception, OneOutlierCannotPermanentlyExtendADenseCarButRepeatedEdgesRemain){
  auto w=hall();
  Perception scene(w);
  auto m=stationary({0.,0.});
  Cloud scan;
  const auto add=[&](double x,double y){
    scan.push_back((m.sensor.inverse()*V3(x,y,.155)).cast<float>());
  };
  for(int i=0;i<=20;++i){
    add(.9+.026*i,.22);
    add(.9,-.22+.022*i);
  }
  add(1.16,.37);
  m.t=1.;
  scene.observe(scan,m);
  ASSERT_EQ(scene.detections().size(),1u);
  EXPECT_EQ(scene.isolated,1u);
  EXPECT_LT(scene.detections().front().box.high.y(),.30);
  m.t+=.1;
  scene.observe(scan,m);
  ASSERT_EQ(scene.detections().size(),1u);
  EXPECT_EQ(scene.isolated,0u);
  EXPECT_GE(scene.detections().front().box.high.y(),.369);
  m.t+=.4;
  scene.observe(scan,m);
  EXPECT_EQ(scene.isolated,1u);
  scene.clear();
  add(1.17,.375);
  m.t+=.1;
  scene.observe(scan,m);
  ASSERT_EQ(scene.detections().size(),1u);
  EXPECT_EQ(scene.isolated,0u);
  EXPECT_GE(scene.detections().front().box.high.y(),.374);
}
TEST(Perception, FieldDenseEdgeRetainsARepeatedProtrusionAfterManyIsolatedReturns){
  auto w=hall();
  for(bool field:{false,true}) for(bool near:{false,true}){
    Perception scene(w,field);
    auto m=stationary({near?.32:0.,0.});
    Cloud scan;
    auto add=[&](double x,double y,double z){
      scan.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    };
    for(int i=0;i<56;++i) for(int j=0;j<48;++j)
      add(1.36+.011*i,-.255+.011*j,.12);
    for(int i=0;i<14;++i){
      m.t=1.+.1*i;
      scene.observe(scan,m);
    }
    auto cars=scene.active(m.t);
    ASSERT_EQ(cars.size(),1u);
    ASSERT_TRUE(cars.front().shapeKnown());
    ASSERT_GE(cars.front().measured.observations,5);
    // An isolated echo at the end of the scan must be tested in 3D
    // even after many other isolated high points over this same face.
    for(int i=0;i<12;++i) for(int j=0;j<10;++j)
      add(1.42+.037*i,-.17+.037*j,.245);
    add(1.61,.308,.202);
    m.t+=.1;
    scene.observe(scan,m);
    ASSERT_EQ(scene.detections().size(),1u);
    if(field){
      EXPECT_EQ(scene.isolated,121u);
      EXPECT_LT(scene.detections().front().measured.high.y(),.27);
    } else {
      EXPECT_LE(scene.isolated,96u);
      EXPECT_GT(scene.detections().front().measured.high.y(),.30);
    }
    m.t+=.1;
    scene.observe(scan,m);
    ASSERT_EQ(scene.detections().size(),1u);
    EXPECT_GT(scene.detections().front().measured.high.y(),.30);
  }
}

TEST(Perception, AStationaryFrontalStripDelaysOnlyUnsupportedExtensionsInFieldMode){
  auto w=hall();
  for(bool field:{false,true}) for(int count:{1,2,3}){
    Perception scene(w,field);
    auto m=stationary({0.,0.});
    Cloud scan;
    const auto add=[&](double x,double y,double z){
      scan.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    };
    for(int i=0;i<12;++i) for(int j=0;j<60;++j)
      add(.89+.008*i,-.30+.010*j,.125);
    for(int i=0;i<14;++i){
      m.t=1.+.1*i;
      scene.observe(scan,m);
    }
    auto cars=scene.active(m.t);
    ASSERT_EQ(cars.size(),1u);
    ASSERT_TRUE(cars.front().parked());
    ASSERT_FALSE(cars.front().shapeKnown());
    // A projected pair 30 mm apart and a lone non-repeating echo
    // both lack support. Three adjacent 3D returns must remain.
    add(.77,.06,.115);
    if(count==2) add(.80,.06,.115);
    if(count==3){add(.771,.066,.118);add(.772,.070,.119);}
    for(int pass=0;pass<2;++pass){
      m.t+=.10;
      scene.observe(scan,m);
      ASSERT_EQ(scene.detections().size(),1u);
      const bool isolated=!pass && (count==1 || (count==2 && field));
      EXPECT_EQ(scene.isolated,isolated?count:0);
      EXPECT_EQ(scene.detections().front().box.low.x()>.82,isolated);
    }
  }
}

TEST(Perception, AReturnAboveADenseFaceNeedsThreeDimensionalSupport){
  auto world=hall();
  Perception scene(world);
  auto m=stationary({0.,0.});
  Cloud scan;
  for(int i=0;i<48;++i) for(int j=0;j<30;++j)
    scan.push_back((m.sensor.inverse()*V3(.9+.011*i,.011*j,.12)).cast<float>());
  m.t=1.;
  for(int i=0;i<10;++i){
    scene.observe(scan,m);
    m.t+=.1;
  }
  scan.push_back((m.sensor.inverse()*V3(1.13,.070,.28)).cast<float>());
  scene.observe(scan,m);
  EXPECT_EQ(scene.isolated,1u);
  ASSERT_EQ(scene.detections().size(),1u);
  m.t+=.1;
  scene.observe(scan,m);
  EXPECT_EQ(scene.isolated,0u);
  scene.clear();
  m.t+=.1;
  scene.observe(scan,m);
  EXPECT_EQ(scene.isolated,0u);  // no previous parked footprint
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
TEST(Staging, SingleJambLargeDisagreementRequiresConsistentFreshViews){
  Aperture a;
  a.sides=1;a.t=a.relative_t=61.17;a.offset=-.083;a.relative=-.084;a.rate=1.3;
  EXPECT_FALSE(initialWall(a));
  a.intervals=1;
  EXPECT_FALSE(initialWall(a));
  a.intervals=2;a.rate=.035;
  EXPECT_TRUE(initialWall(a));
  a.t+=.10;
  EXPECT_FALSE(initialWall(a)); // a cached observation is not another exposure
  a.intervals=0;a.relative_t=a.t;a.offset=-.004;
  EXPECT_TRUE(initialWall(a));
  a.offset=.081;a.sides=2;
  EXPECT_TRUE(initialWall(a));
  a.offset=NAN;
  EXPECT_FALSE(initialWall(a));
}

TEST(Staging, FirstWallDuringBrakingNeedsConsistentShortDisplacement){
  for(double sign:{-1.,1.}){
    Aperture a;
    a.sides=1;a.relative_t=17.97;a.t=18.27;
    a.relative=sign*1.009;a.rate=-sign*2.628;a.offset=sign*.012;
    ASSERT_TRUE(a.recent(18.32));
    EXPECT_TRUE(initialWall(a));
    EXPECT_FALSE(approachWall(a,18.32,sign*.197,-sign*1.71));
    a.t=a.relative_t=18.47;
    a.relative=-.004*sign;a.rate=-.85*sign;
    EXPECT_TRUE(approachWall(a,18.52,-.029*sign,-.63*sign));
    EXPECT_FALSE(approachWall(a,18.52,.015*sign,-.63*sign));
    EXPECT_FALSE(approachWall(a,18.32,0.,0.));
    EXPECT_FALSE(approachWall(a,18.52,NAN,0.));
    a.offset=sign*.082;
    EXPECT_FALSE(approachWall(a,18.52,.041*sign,-.63*sign));
    a.sides=2;
    EXPECT_TRUE(approachWall(a,18.52,.041*sign,-.63*sign));
  }
}

TEST(Staging, CachedWallBeforeHardBrakingCannotLockOutFreshCentres){
  auto w=hall(true);
  PlannerConfig cfg;
  cfg.sweep=false;
  const auto link=Planner(w,cfg).links().front();
  const V2 side=normal(w.gates.front().axis);
  for(double sign:{-1.,1.}){
    Perception scene(w);
    Navigator nav(w,cfg);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    auto observe=[&](double t,double y,double rate,bool walls){
      auto m=stationary(link.entry+y*side);
      m.t=t;m.velocity.y()=rate;
      Cloud points;
      if(walls) for(double dy:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
        for(double z:{.09,.15,.19}) points.push_back((m.sensor.inverse()*V3(x,dy,z)).cast<float>());
      scene.observe(points,m);
      return m;
    };
    // 0.28 s before ALIGN, lateral speed was 1.86 m/s. Extrapolating
    // this view across braking creates a false 8 cm centre shift.
    observe(1.80,-sign*.726,sign*1.86,true);
    observe(2.00,-sign*.31,sign*1.6,false);
    ASSERT_TRUE(scene.opening(0).recent(2.08));
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.06));
    auto m=stationary(link.entry-sign*.197*side);
    m.t=2.08;m.velocity.y()=sign*1.35;
    nav.update(m,scene,g,m.t);
    ASSERT_EQ(nav.phase(),Phase::align);
    EXPECT_LT(std::abs(nav.shift()),.02);
    for(int i=0;i<5;++i){
      m=observe(2.68+.02*i,sign*.078,0.,true);
      const auto cmd=nav.update(m,scene,g,m.t);
      EXPECT_FALSE(cmd.request_up);
      EXPECT_LT(sign*cmd.world.y(),-.08);
    }
    EXPECT_NEAR(nav.lateral(),sign*.078,.003);
    for(int i=0;i<35 && nav.phase()==Phase::align;++i){
      m=observe(2.80+.02*i,sign*std::max(0.,.078-.006*i),i<13?-sign*.30:0.,true);
      nav.update(m,scene,g,m.t);
    }
    EXPECT_EQ(nav.phase(),Phase::fold);
  }
}

TEST(Staging, WallReacquisitionCannotReuseAStaleOrUnsupportedFace){
  Aperture a;
  a.t=a.relative_t=52.57;a.sides=1;a.right=2734;a.spacing=.790;
  a.relative=-.073;a.offset=.017;a.rate=.023;
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.04));
  a.intervals=1;
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.04));
  a.intervals=2;
  EXPECT_TRUE(recoveryWall(a,52.6,.03,.04));
  EXPECT_FALSE(recoveryWall(a,52.8,.03,.04));
  EXPECT_FALSE(recoveryWall(a,52.6,.16,.04));
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.26));
  a.spacing=0.;
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.04));
  a.intervals=0;a.sides=2;a.left=5;a.gap=.78;
  EXPECT_TRUE(recoveryWall(a,52.6,.03,.04));
  a.relative_t-=.1;
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.04));
  a.relative_t=a.t;a.rate=NAN;
  EXPECT_FALSE(recoveryWall(a,52.6,.03,.04));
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
TEST(Gimbal, FoldedStaticEffortCannotSurviveMotionOrStaleFeedback){
  Gimbal g;
  g.connected=true;
  for(double s:{1.,-1.}){
    g.joints={1.,0.,0.,0.,0.};
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.8,0.,1.01,.14),s*.9);
    EXPECT_NEAR(g.foldedYaw(s*1.8,0.,1.01,.30),s*1.14,1.e-8);
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.8,0.,1.01,1.),s*1.55);
    EXPECT_LE(std::abs(g.foldedYaw(s*1.8,s*.04,1.01,1.)),.9);
    EXPECT_LE(std::abs(g.foldedYaw(s*1.8,0.,1.03,1.)),.9);
    g.joints.dyaw=.065;
    EXPECT_LE(std::abs(g.foldedYaw(s*1.8,0.,1.01,1.)),.9);
    g.joints.yaw=.026;
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.8,0.,1.01,1.),0.);
  }
}
TEST(Gimbal, StationaryRecoveryTapersWithActualAndProjectedJointMotion){
  Gimbal g;
  g.connected=true;
  for(double sign:{1.,-1.}){
    g.joints={.99,-sign*.005,0.,0.,0.};
    const auto effort=[&](){return sign*g.foldedYaw(sign*1.8,0.,1.,.55);};
    EXPECT_NEAR(effort(),.90+.64*.75,1.e-6);
    g.joints.dyaw=-sign*.030;
    EXPECT_NEAR(effort(),.90+.64*.375,1.e-6);
    g.joints.yaw=-sign*.007;
    EXPECT_LE(effort(),.90);
    g.joints.dyaw=sign*.030;
    g.joints.yaw=-sign*.009;
    EXPECT_LE(effort(),.90);
    g.joints.yaw=-sign*.005;
    g.spinning=true;
    EXPECT_DOUBLE_EQ(effort(),0.);
    g.spinning=false;
  }
}
TEST(Gimbal, FoldedReversalReservesRoomForDelayedEncoder){
  Gimbal g;
  g.connected=true;
  for(double sign:{-1.,1.}){
    // Reproduce the rate reversal observed at a grade transition.
    g.joints={38.487,sign*.003,0.,sign*.030,0.};
    double turn=g.foldedYaw(-sign*1.95,sign*.64,38.50);
    EXPECT_LT(turn*sign,0.);
    EXPECT_LE(std::abs(turn-sign*.64),1.05+1.e-9);
    EXPECT_DOUBLE_EQ(g.foldedYaw(0.,sign*.64,38.50),0.);
    g.joints={38.537,sign*.013,0.,sign*.47,0.};
    EXPECT_DOUBLE_EQ(g.foldedYaw(-sign*1.95,0.,38.55),0.);
    EXPECT_DOUBLE_EQ(g.foldedYaw(sign*.34,0.,38.55),sign*.34);
    g.joints.yaw=sign*.026;
    EXPECT_DOUBLE_EQ(g.foldedYaw(sign*.34,0.,38.55),0.);
  }
}
TEST(Gimbal, AdvancingRetainsDampingOnlyWithMeasuredJointReserve){
  Gimbal g;
  g.connected=true;
  for(double s:{1.,-1.}){
    g.joints={.99,s*.003,0.,s*.070,0.};
    EXPECT_NEAR(g.foldedYaw(s*1.45,-s*.58,1.,0.,true),s*1.45,1.e-6);
    EXPECT_NEAR(g.foldedYaw(s*1.45,-s*.58,1.),s*.47,1.e-6);
    g.joints.dyaw=-s*.22;
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.45,-s*.58,1.,0.,true),
                     g.foldedYaw(s*1.45,-s*.58,1.));
    g.joints.dyaw=0.;
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.45,-s*.58,1.03,0.,true),
                     g.foldedYaw(s*1.45,-s*.58,1.03));
    g.joints={.99,-s*.011,0.,0.,0.};
    EXPECT_GT(s*g.foldedYaw(s*1.6,-s*.18,1.,0.,true),1.);
    g.joints.dyaw=-s*.13;
    EXPECT_DOUBLE_EQ(g.foldedYaw(s*1.6,-s*.18,1.,0.,true),
                     g.foldedYaw(s*1.6,-s*.18,1.));
  }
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
TEST(Passage, QuantizedRailGapRequiresTwoFragmentsAndIndependentSupport){
  for(int mode=0;mode<6;++mode){
    auto w=hall(true);
    for(int sign:{-1,1}){
      for(int i=1;i<=30;++i){
        const double x=sign*i*w.res;
        const bool gap=i>=21 && i<=27;
        for(int side:{-1,1}){
          const float y=side*.4f;
          if(!(mode==1 && i==23 && side==sign)) w.terrain[w.cell({x,y})].blocked=1;
          if(gap && (side==sign || mode==2)) continue;
          if(side==sign && mode==3 && i>28) continue;
          if(side==sign && mode==4 && i>=18 && i<20) continue;
          if(side==sign && mode==5 && i==19) continue;
          const double offset=(side==sign && i==20)?(mode==5?-.059:-.003):0.;
          w.volume.planes.push_back({{float(x+sign*offset),y,.13f},{0,1,0},1});
        }
      }
    }
    w.measurePassages();
    const double expected=mode==0?1.50:(mode==5?.941:.997);
    for(int sign:{-1,1})
      EXPECT_NEAR(w.gates[0].extent(sign),expected,1e-5)<<mode;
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

TEST(Spin, ShortApproachToGateStillNeedsAViewAfterCruiseEnds){
  auto w=hall(true);
  PlannerConfig cfg;
  cfg.sweep=true;
  auto link=Planner(w,cfg).links().front();
  for(bool respond:{false,true}){
    Perception scene(w);
    Navigator nav(w,cfg);
    Gimbal g;
    g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    ASSERT_TRUE(nav.accept({{2.,0.},0.},2.));
    auto tick=[&](int i,double distance,double joint){
      auto m=stationary(link.entry-V2(distance,0.),kPi,joint);
      g.joints.yaw=joint;
      m.t=2.02+i*.02;
      scene.observe(clearHorizon(m),m);
      return nav.update(m,scene,g,m.t);
    };
    // A small change of the nearest path sample after LOOK brings
    // remaining length below the cruise threshold, with a view pending.
    tick(0,1.18,0.);
    ASSERT_EQ(nav.detail(),"WAIT_VIEW");
    for(int i=1;i<=12;++i) tick(i,1.08,0.);
    ASSERT_EQ(nav.phase(),Phase::drive);
    ASSERT_EQ(nav.gate(),0);
    ASSERT_LE(nav.remaining(),1.15);
    ASSERT_FALSE(nav.spinRestricted());
    ASSERT_TRUE(nav.wantSweep());
    if(respond){
      g.spinning=true;
      for(int i=13;i<=16;++i){
        EXPECT_LE(tick(i,1.08,0.).world.norm(),.18);
        EXPECT_TRUE(nav.wantSweep());
      }
      tick(17,1.08,-kPi);
      EXPECT_FALSE(nav.wantSweep());
      tick(18,1.08,-kPi);
      EXPECT_GT(tick(19,1.08,-kPi).world.x(),.18);
    }else{
      for(int i=13;i<250;++i){
        const auto cmd=tick(i,1.08,0.);
        ASSERT_FALSE(cmd.abort);
        ASSERT_LE(cmd.world.norm(),.18);
      }
      auto cmd=tick(250,1.08,0.);
      if(!cmd.abort) cmd=tick(251,1.08,0.);
      EXPECT_TRUE(cmd.abort);
      EXPECT_TRUE(cmd.world.isZero());
      EXPECT_EQ(nav.detail(),"VIEW_TIMEOUT");
    }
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

TEST(Spin, ACancelledFirstSideStepNeedsANewExposureAndCannotWaitIndefinitely){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()<-.36) w.terrain[i].blocked=1;
  w.distances();
  PlannerConfig cfg;cfg.shortest=true;
  for(int scenario=0;scenario<4;++scenario){
    Navigator control(w,cfg);
    Perception scene(w);
    Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
    ASSERT_TRUE(control.accept({{.64,0.},0.},1.));
    auto step=[&](double y,double t,bool observe){
      auto m=stationary({0.,y});m.t=g.joints.t=t;
      if(observe) scene.observe(clearHorizon(m),m);
      return control.update(m,scene,g,t);
    };
    EXPECT_TRUE(step(0.,1.02,true).world.isZero());
    ASSERT_EQ(control.phase(),Phase::look);
    // The shifted estimate loses the visible ray before the first command.
    EXPECT_TRUE(step(.019,1.04,true).world.isZero());
    ASSERT_EQ(control.detail(),"LOOK_RECHECK");
    EXPECT_TRUE(step(0.,1.06,false).world.isZero());
    EXPECT_FALSE(control.wantSweep());
    if(scenario==1) g.joints.droll=.2;
    if(scenario==2){ EXPECT_TRUE(step(.019,1.24,true).world.isZero()); }
    const auto cmd=step(scenario==3?.019:0.,scenario>=2?1.32:1.14,true);
    EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
    if(!scenario){
      EXPECT_EQ(control.phase(),Phase::look);
      EXPECT_GT(cmd.world.y(),.15);
      EXPECT_TRUE(control.detail().empty());
    }else{
      EXPECT_EQ(control.phase(),Phase::plan);
      EXPECT_TRUE(cmd.world.isZero());
    }
  }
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

TEST(Spin, ShortFieldExitKeepsAnActiveSweepUntilTheTravelDirectionIsActuallyObserved){
  auto w=hall();
  for(int i=0;i<w.w*w.h;++i)
    if(w.center(i).y()<-.36) w.terrain[i].blocked=1;
  w.distances();
  PlannerConfig cfg;
  cfg.field_grade=true;
  Navigator nav(w,cfg);
  Perception scene(w,true);
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2;
  ASSERT_TRUE(nav.accept({{-.84,0.},0.},1.));
  double t=1.;
  auto step=[&](double joint){
    g.joints.yaw=joint;
    auto m=stationary(V2::Zero(),kPi,joint);
    m.t=t+=.02;
    scene.observe(clearHorizon(m),m);
    return nav.update(m,scene,g,t);
  };
  for(int i=0;i<15;++i) EXPECT_TRUE(step(0.).world.isZero());
  ASSERT_TRUE(nav.wantSweep());
  g.spinning=true;
  g.joints.dyaw=1.5;
  bool cleared=false;
  for(int i=1;i<=165;++i){
    const auto cmd=step(.03*i);
    ASSERT_NE(nav.phase(),Phase::look);
    if(cmd.world.norm()>.01){
      EXPECT_LE(scene.departureAge(cmd.world,t),.45);
      EXPECT_LT(cmd.world.x(),0.);
      cleared=true;
      break;
    }
    ASSERT_TRUE(nav.wantSweep());
  }
  EXPECT_TRUE(cleared);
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

TEST(Settle, OnlyDelayedAppliedCommandsBelongInTheBrakeLoad){
  constexpr double dt=.020,delay=.015,tau=10.2/80.;
  for(double effort:{0.,.075,-.072}){
    StopLoad filter;
    V2 v(1.1,0.),last(.98,0.);
    ASSERT_TRUE(filter.update(dt,v,last,true,false,delay).isZero());
    for(int i=0;i<12;++i){
      V2 next(.88-.10*i,0.);
      V2 applied=.75*last+.25*next;
      v=((tau-.5*dt)*v+dt*(applied+V2(effort,0.)))/(tau+.5*dt);
      filter.update(dt,v,next,true,false,delay);
      last=next;
    }
    EXPECT_NEAR(filter.load.x(),effort,.006);
    EXPECT_NEAR(filter.load.y(),0.,1.e-10);
    EXPECT_TRUE(filter.update(dt,v,last,true,false,.050).isZero());
    EXPECT_LT(filter.age,0.);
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

TEST(ParkingView, RemovePivotYawOnlyIfTheFinalLookKeepsTheStationaryFace){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),tangent=normal(axis);
    const double yaw=std::atan2(axis.x(),-axis.y());
    Track car{2,18,V2::Zero(),V2::Zero(),.47,4.,2.};
    car.quiet=10;
    car.measured=car.box={V2::Constant(-.29),V2::Constant(.29),9};
    ParkedApproach face{2,k,sign,1.08*axis+.060*tangent};
    Motion m=stationary(face.pivot+.26*tangent,yaw-.14);
    const auto initial=ParkingView::approach(m,face,{car},4.08);
    const auto target=ParkingView::approach(m,face,{car},4.08,yaw);
    ASSERT_TRUE(initial && target);
    EXPECT_FALSE(initial->aligning);
    EXPECT_TRUE(target->aligning);
    EXPECT_GT(target->rate,.80);
    EXPECT_DOUBLE_EQ(initial->speed,target->speed);
    auto active=[&](double angle,double t,const std::vector<Track>& scene){
      auto watch=ParkingView::approach(m,face,scene,t,angle);
      return watch && watch->aligning;
    };
    EXPECT_FALSE(active(yaw,4.21,{car}));
    EXPECT_FALSE(active(yaw+kPi/2,4.08,{car}));
    auto second=car;second.id=3;second.p=1.5*tangent;
    EXPECT_FALSE(active(yaw,4.08,{car,second}));
    second.p=5.*tangent;
    EXPECT_TRUE(active(yaw,4.08,{car,second}));
    face.pivot+=.15*tangent;EXPECT_FALSE(active(yaw,4.08,{car}));
    face.pivot-=.15*tangent;
    car.brake_hint=.08*axis;EXPECT_FALSE(active(yaw,4.08,{car}));
    car.brake_hint.setZero();car.inbound=.74*tangent;car.moving_stamp=3.4;
    EXPECT_FALSE(active(yaw,4.08,{car}));
  }
}

TEST(ParkingView, TheReturningJointMustExposeMoreThanATipBeforeTheApproachResumes){
  for(double sign:{-1.,1.}){
    Track car{1,30,V2::Zero(),V2::Zero(),.46,4.,1.};
    car.quiet=9;
    car.measured=car.box={V2::Constant(-.27),V2::Constant(.27),9};
    car.strip={{-.28,.15},{-.25,.22},30};
    ParkedApproach face{1,1,1,{-.48*sign,.95}};
    Joints joint{4.06,2.02*sign,kPi/2,-1.56*sign,0.};
    Motion m=stationary({-.71*sign,.88},sign*.33,joint.yaw);
    m.omega.z()=1.56*sign;
    const auto see=[&]{return ParkingView::approach(m,face,{car},4.07,{},&joint);};
    const auto hold=see();
    ASSERT_TRUE(hold);
    EXPECT_DOUBLE_EQ(hold->speed,0.);
    EXPECT_GT(hold->rate*sign,1.56);
    EXPECT_LE(std::abs(hold->rate),3.2);
    const auto nominal=ParkingView::approach(m,face,{car},4.07);
    ASSERT_TRUE(nominal);
    EXPECT_GT(nominal->speed,0.);
    joint.t=3.8;
    EXPECT_DOUBLE_EQ(see()->rate,nominal->rate);
    joint.t=4.06;
    car.strip.observations=140;
    EXPECT_DOUBLE_EQ(see()->speed,0.);
    m=stationary({-.71*sign,.88},1.10*sign,joint.yaw);
    car.strip={{-.3,-.18},{.05,.25},240};
    EXPECT_DOUBLE_EQ(see()->speed,nominal->speed);
    car.stamp=3.86;
    EXPECT_DOUBLE_EQ(see()->speed,0.);
  }
}

TEST(ParkingView, ReacquireFrontalYawOnlyAfterTheReturnCorridorExpires){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),side=normal(axis);
    const double yaw=std::atan2(axis.x(),-axis.y());
    Track car{2,18,V2::Zero(),V2::Zero(),.47,4.,1.1};
    car.quiet=10;
    car.measured=car.box={V2::Constant(-.29),V2::Constant(.29),9};
    car.inbound=.80*side;
    car.moving_stamp=4.11-Track::return_time;
    ParkedApproach face{2,k,sign,1.08*axis+.05*side};
    Motion m=stationary(face.pivot+.12*axis,yaw-.13);
    m.velocity.head<2>()=-.44*axis;
    const auto before=ParkingView::approach(m,face,{car},4.10,yaw);
    const auto after=ParkingView::approach(m,face,{car},4.12,yaw);
    ASSERT_TRUE(before && after);
    EXPECT_FALSE(before->aligning);
    EXPECT_TRUE(after->aligning);
    EXPECT_GT(after->rate,.8);
    EXPECT_DOUBLE_EQ(after->speed,before->speed);
    auto align=[&]{auto a=ParkingView::approach(m,face,{car},4.12,yaw);return a && a->aligning;};
    car.split_axis=k;EXPECT_FALSE(align());
    car.split_axis=-1;car.departing=1;EXPECT_FALSE(align());
    car.departing=0;car.unseen=true;EXPECT_FALSE(align());
  }
}

TEST(ParkingView, AMeasuredParallelReturnMayBeWatchedOnlyFromOutsideTheEntireLane){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),side=normal(axis);
    const double yaw=std::atan2(axis.x(),-axis.y());
    Track car{2,28,V2::Zero(),V2::Zero(),.47,4.,1.1};
    car.quiet=7;
    car.measured=car.box={V2::Constant(-.29),V2::Constant(.29),9};
    car.strip=car.measured;car.strip.observations=1200;
    (sign>0?car.strip.low:car.strip.high)[k]=sign*.20;
    car.previous_strip=car.strip;
    car.inbound=.75*side;car.moving_stamp=2.71;car.step_dt=.10;
    ParkedApproach face{2,k,sign,1.08*axis+.05*side};
    Motion m=stationary(face.pivot+.21*side,yaw-.16);
    m.velocity.head<2>()=-.46*side;
    const auto normal=ParkingView::approach(m,face,{car},4.09);
    ASSERT_TRUE(normal);EXPECT_FALSE(normal->aligning);
    const V2 reserve=car.returnSweep(4.09);
    ASSERT_GT(reserve.norm(),.40);
    const auto watch=ParkingView::approach(m,face,{car},4.09,yaw);
    ASSERT_TRUE(watch && watch->parallel && watch->aligning);
    EXPECT_GT(watch->rate,.85);EXPECT_DOUBLE_EQ(watch->speed,normal->speed);
    EXPECT_TRUE(car.returnSweep(4.09).isApprox(reserve));
    for(int i=0;i<11;++i){
      auto o=car;auto a=face;auto b=m;
      if(i==0) o.inbound-=.084*axis; // the far tip can approach the pivot
      if(i==1) o.previous_strip.observations=0;
      if(i==2) o.previous_strip.low[1-k]+=.053;
      if(i==3) (sign>0?o.strip.high:o.strip.low)[k]+=sign*.021;
      if(i==4) a.pivot-=.12*axis;
      if(i==5) b.velocity.head<2>()-=.24*axis;
      if(i==6) o.moving_stamp=3.62;
      if(i==7) o.brake_hint=.18*axis;
      if(i==8) o.step_dt=.22;
      if(i==9) o.split_axis=1-k;
      if(i==10) o.previous_strip.high[1-k]=NAN;
      const auto veto=ParkingView::approach(b,a,{o},4.09,yaw);
      EXPECT_FALSE(veto && veto->aligning)<<i;
    }
  }
}

TEST(Settle, ParkedFootprintIsNotPermissionToAdvanceIntoABlindCorner){
  Track car{2,14,{0.,0.},{0.,0.},.47,4.,2.};
  car.quiet=10;
  car.box={{-.31,-.25},{.31,.25},7};
  const ParkedApproach face{2,1,1,{-.29,.86}};
  Motion m=stationary({-1.5,.90},-kPi/2);
  const auto watch=[&](double now=4.11){return ParkingView::approach(m,face,{car},now);};
  const auto far=watch();
  ASSERT_TRUE(far);
  EXPECT_LT(far->rate,0.);
  EXPECT_GT(far->speed,.5);
  m=stationary(face.pivot,-kPi/2);
  const auto near=watch();
  ASSERT_TRUE(near);
  EXPECT_GT(near->speed,0.);
  EXPECT_LT(near->speed,far->speed);
  // When looking directly at the face, turn toward the open diagonal
  // on the current side. Mirror the direction on the opposite side.
  for(double sign:{-1.,1.}){
    ParkedApproach entry=face;
    entry.pivot.x()=.29*sign;
    Motion on_axis=stationary(entry.pivot,kPi);
    const auto angled=ParkingView::approach(on_axis,entry,{car},4.11);
    ASSERT_TRUE(angled);
    EXPECT_GT(sign*angled->rate,.40);
  }
  ASSERT_TRUE(watch(4.30));
  EXPECT_DOUBLE_EQ(watch(4.30)->speed,0.);
  EXPECT_FALSE(watch(4.70));
  EXPECT_FALSE(face.stationaryHold({car},5.6));
  EXPECT_TRUE(face.stationaryHold({car},5.8));
  EXPECT_FALSE(face.stationaryHold({car},6.2));
  EXPECT_FALSE(face.stationaryHold({car,car},5.8));
  EXPECT_FALSE(face.stationaryHold({},5.8));
  EXPECT_FALSE(watch(3.90));
  EXPECT_FALSE(ParkingView::approach(m,face,{},4.1));
  car.id=3;EXPECT_FALSE(watch());
  car.id=2;car.departing=1;EXPECT_FALSE(watch());
  EXPECT_FALSE(face.stationaryHold({car},5.8));
  car.departing=0;car.unseen=true;EXPECT_FALSE(watch());
  EXPECT_FALSE(face.stationaryHold({car},5.8));
  car.unseen=false;car.brake_hint={0.,.34};EXPECT_FALSE(watch());
  EXPECT_FALSE(face.stationaryHold({car},5.8));
  car.brake_hint.setZero();car.v.y()=.22;EXPECT_FALSE(watch());
}

TEST(Settle, ConfirmTwoObservedFacesBeforeTheParkingCentroidIsClipped){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 axis=sign*V2::Unit(k),p=.9*axis+.30*normal(axis);
    const ParkedApproach face{1,k,sign,p};
    Track car{1,15,V2::Zero(),V2::Zero(),.46,1.,.1};
    car.quiet=6;
    car.box=car.measured={V2::Constant(-.29),V2::Constant(.29),10};
    const auto scan=[&](double near,double far){
      auto b=car.box;
      b.observations=1;
      (sign>0?b.high:b.low)[k]=sign*(.29+near);
      (sign>0?b.low:b.high)[k]=sign*(-.23+far);
      return b;
    };
    ParkingDeparture guard;
    car.edges.update(scan(-.009,0.),car.measured,1.);
    EXPECT_FALSE(guard.observe(face,p,{car},1.08,true));
    car.stamp=1.1;
    car.edges.update(scan(.003,-.012),car.measured,1.1);
    EXPECT_FALSE(guard.observe(face,p,{car},1.19,true));
    car.stamp=1.2;
    car.last_step=.037*axis;
    car.last_measurement=.052*axis;
    auto rejected=[&](Track sample,bool enable=true){
      auto g=guard;
      EXPECT_FALSE(g.observe(face,p,{sample},1.30,enable));
      EXPECT_TRUE(g.withdrawalSide(p,1.30).isZero());
    };
    Track changed=car;
    changed.edges.update(scan(.041,0.),car.measured,1.2);
    rejected(changed);
    const auto next=scan(.041,.025);
    car.edges.update(next,car.measured,1.2);
    car.measured=next;
    car.measured.observations=12;
    rejected(car,false);
    changed=car;changed.edges.previous.observations=0;rejected(changed);
    changed=car;changed.edges.end=1.19;rejected(changed);
    changed=car;changed.split_axis=k;rejected(changed);
    changed=car;changed.last_step.setZero();rejected(changed);
    const auto seen=guard.observe(face,p,{car},1.29,true);
    ASSERT_TRUE(seen);
    EXPECT_EQ(seen->id,0);
    EXPECT_TRUE(seen->closing_face);
    EXPECT_NEAR(seen->v.dot(axis),.25,1.e-7);
    EXPECT_TRUE(guard.withdrawalSide(p,1.30).isApprox(normal(axis)));
    EXPECT_FALSE(guard.observe({},p,{},1.83,true));
  }
}

TEST(ParkingObservation, ContinuousSameCarEvidenceSurvivesAStoppedHandoff){
  for(int k:{0,1}) for(int sign:{1,-1}){
    const V2 n=sign*V2::Unit(k),p=.78*n+.32*normal(n);
    const ParkedApproach face{2,k,sign,p};
    Track car{2,15,V2::Zero(),V2::Zero(),.46,1.,.1};
    car.quiet=6;
    car.box=car.measured={V2::Constant(-.26),V2::Constant(.26),10};
    ParkingDeparture arrival;
    EXPECT_FALSE(arrival.observe(face,p,{car},1.05,true));
    ParkingObservation watch{face,arrival,p,1.05,1.};
    EXPECT_TRUE(watch.observe(p,{car},1.07));
    car.stamp=1.10;
    (sign>0?car.measured.high:car.measured.low)+=.021*n;
    EXPECT_TRUE(watch.observe(p,{car},1.16));
    EXPECT_TRUE(watch.observe(p,{car},1.18));
    EXPECT_FALSE(watch.history.observe(face,p,{car},1.18,true));
    car.stamp=1.20;
    car.last_measurement=.04*n;
    (sign>0?car.measured.high:car.measured.low)+=.038*n;
    EXPECT_TRUE(watch.observe(p,{car},1.28));
    const auto warning=watch.history.observe(face,p,{car},1.28,true);
    ASSERT_TRUE(warning);
    EXPECT_DOUBLE_EQ(warning->stamp,1.20);
    EXPECT_TRUE(warning->closing_face);
    EXPECT_GT(warning->v.dot(n),.28);
    EXPECT_FALSE(watch.observe(p,{},1.29));
    EXPECT_FALSE(watch.observe(p,{car,car},1.29));
    EXPECT_FALSE(watch.observe(p+.10*n,{car},1.29));
    EXPECT_FALSE(watch.observe(p,{car},1.39));
    auto changed=car;
    ++changed.id; EXPECT_FALSE(watch.observe(p,{changed},1.29));
    changed=car;changed.unseen=true;EXPECT_FALSE(watch.observe(p,{changed},1.29));
    changed=car;changed.stamp=1.41;EXPECT_FALSE(watch.observe(p,{changed},1.42));
    changed=car;changed.stamp=1.19;EXPECT_FALSE(watch.observe(p,{changed},1.25));
    watch.began=-1.;EXPECT_FALSE(watch.observe(p,{car},1.26));
  }
}

TEST(Settle, AnUprightRateSpikeCannotEraseARecentClosingFaceOrRenewIt){
  const V2 p(.92,.32);
  const ParkedApproach face{1,0,1,p};
  Track car{1,15,V2::Zero(),V2::Zero(),.46,1.,.1};
  car.quiet=6;
  car.box=car.measured={V2::Constant(-.26),V2::Constant(.26),10};
  Gimbal g;
  g.connected=g.want_upright=true;
  g.joints.roll=kPi/2+.00005;g.joints.droll=.05;g.joints.t=1.383;
  ParkingDeparture guard;
  ASSERT_FALSE(guard.retainWarning(g,p,1.40));
  for(double advance:{0.,.021,.059}){
    car.measured.high.x()=.26+advance;
    car.last_measurement.x()=advance;
    guard.observe(face,p,{car},car.stamp+.03,true);
    car.stamp+=.10;
  }
  EXPECT_FALSE(g.raisedForView());
  ASSERT_TRUE(guard.retainWarning(g,p,1.40));
  EXPECT_FALSE(guard.retainWarning(g,p,1.45));
  g.joints.t=1.495;
  EXPECT_FALSE(guard.retainWarning(g,p,1.50));
  g.joints.t=1.399;g.connected=false;
  EXPECT_FALSE(guard.retainWarning(g,p,1.40));
  g.connected=true;g.joints.roll-=.07;
  EXPECT_FALSE(guard.retainWarning(g,p,1.40));
  g.joints.roll=kPi/2;g.joints.droll=0.;
  EXPECT_TRUE(g.raisedForView());
  EXPECT_FALSE(guard.retainWarning(g,p,1.40));
  const auto warning=guard.observe({},p,{},1.42,true);
  ASSERT_TRUE(warning);
  EXPECT_NEAR(warning->stamp,1.20,1.e-9);
  EXPECT_FALSE(guard.observe({},p,{},1.84,true));
}

TEST(Settle, ReserveAClosingEdgeThroughAShortOcclusionWithoutReusingAnExposure){
  for(int k:{0,1}) for(int sign:{-1,1}){
    const V2 n=sign*V2::Unit(k);
    const V2 p=.92*n+.32*normal(n);
    const ParkedApproach face{1,k,sign,p};
    Track car{1,15,V2::Zero(),V2::Zero(),.46,1.,.1};
    car.quiet=6;
    car.box=car.measured={V2::Constant(-.26),V2::Constant(.26),10};
    ParkingDeparture guard;
    EXPECT_FALSE(guard.observe(face,p,{car},1.10));
    car.stamp=1.1;
    (sign>0?car.measured.high:car.measured.low)+=.021*n;
    EXPECT_FALSE(guard.observe(face,p,{car},1.19));
    EXPECT_FALSE(guard.observe(face,p,{car},1.20));
    auto no_centroid=guard;
    car.stamp=1.2;
    (sign>0?car.measured.high:car.measured.low)+=.038*n;
    EXPECT_FALSE(no_centroid.observe(face,p,{car},1.30));
    car.last_measurement=.04*n;
    auto motion=guard.observe(face,p,{car},1.30);
    ASSERT_TRUE(motion);
    EXPECT_NEAR(motion->v.dot(n),.295,1.e-8);
    EXPECT_NEAR(motion->p.dot(n),.059,1.e-8);
    EXPECT_FALSE(guard.observe(face,-p,{car},1.31));
    EXPECT_TRUE(guard.observe({},p,{},1.54));
    EXPECT_FALSE(guard.observe({},p,{},1.84));
    // Once the prediction has expired the original face may only veto an
    // inward step. No re-observation, no new motion, bounded release.
    for(double s:{-1.,1.}){
      const V2 q=.97*n+s*.56*normal(n);
      auto blind=guard;
      EXPECT_FALSE(blind.observe({},q,{},2.43));
      EXPECT_TRUE(blind.withdrawalSide(q,2.43).isApprox(s*normal(n)));
      EXPECT_TRUE(blind.withdrawalSide(q,2.66).isZero());
      EXPECT_TRUE(blind.withdrawalSide(q,1.19).isZero());
      EXPECT_TRUE(blind.withdrawalSide(q+s*normal(n),2.43).isZero());
      EXPECT_TRUE(blind.withdrawalSide(q-1.5*n,2.43).isZero());
      EXPECT_TRUE(blind.withdrawalSide(.97*n,2.43).isZero());
    }
  }
}

TEST(Settle, ARejectedDockPlanKeepsTheLastFaceInViewOnlyForTheNextExposures){
  for(double s:{-1.,1.}){
    ParkingDeparture guard;
    const V2 p(.43*s,.94);
    const ParkedApproach face{2,1,1,p};
    Track car{2,14,V2::Zero(),V2::Zero(),.46,4.,1.};
    car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},9};
    const Motion facing=stationary(p,kPi);
    EXPECT_FALSE(guard.watchRate(facing,4.11));
    EXPECT_FALSE(guard.observe(face,p,{car},4.11));
    car.stamp=4.1;car.departing=1;
    EXPECT_FALSE(guard.observe({},p,{car},4.19));
    const auto rate=guard.watchRate(facing,4.19);
    ASSERT_TRUE(rate);
    EXPECT_GT(s*(*rate),0.);
    EXPECT_FALSE(guard.watchRate(stationary(p,0.),4.19));
    EXPECT_FALSE(guard.watchRate(facing,4.55));
    car.stamp=4.65;
    EXPECT_FALSE(guard.observe({},p,{car},4.71));
    EXPECT_TRUE(guard.watchRate(facing,4.71));
    EXPECT_FALSE(guard.watchRate(facing,4.73));
  }
}

TEST(Settle, SuccessorActionCanLeaveALateralParkingSlotDiagonally){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    ParkingDeparture guard;
    const V2 axis=sign*V2::Unit(k),lateral=side*normal(axis);
    const V2 p=.73*axis+.32*lateral,goal=p+1.70*lateral;
    const ParkedApproach face{2,k,sign,p};
    Track car{2,32,V2::Zero(),V2::Zero(),.46,4.,1.};
    car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},9};
    EXPECT_FALSE(guard.observe(face,p,{car},4.10,true));
    EXPECT_FALSE(guard.exit(p,goal,{car},4.10));
    guard.resume(4.10);
    auto direction=guard.exit(p,goal,{car},4.10);
    ASSERT_TRUE(direction);
    EXPECT_TRUE(direction->handoff);
    EXPECT_FALSE(direction->closing);
    EXPECT_TRUE(direction->accepts(lateral+axis));
    EXPECT_FALSE(direction->accepts(lateral));
    EXPECT_FALSE(direction->accepts(axis));
    EXPECT_FALSE(direction->accepts(lateral-axis));
    EXPECT_FALSE(guard.exit(p,goal,{car},4.25));
    EXPECT_FALSE(guard.exit(p,goal,{car},4.25,lateral));
    EXPECT_TRUE(guard.exit(p,goal,{car},4.25,.65*lateral+.65*axis));
    EXPECT_FALSE(guard.exit(p,goal,{car},4.46,.65*lateral+.65*axis));
    EXPECT_FALSE(guard.exit(p,p-1.7*lateral,{car},4.10));
    EXPECT_FALSE(guard.exit(p,p+1.7*axis,{car},4.10));
    EXPECT_FALSE(guard.exit(p,goal,{car,car},4.10));
    car.brake_hint=.20*axis;
    EXPECT_FALSE(guard.exit(p,goal,{car},4.10));
    car.brake_hint.setZero();car.unseen=true;
    EXPECT_FALSE(guard.exit(p,goal,{car},4.10));
    car.unseen=false;car.id++;
    EXPECT_FALSE(guard.exit(p,goal,{car},4.10));
  }
}

TEST(Settle, KeepTheExitSideWhileTheParkedSilhouetteIsClipped){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    ParkingDeparture guard;
    const V2 axis=sign*V2::Unit(k),lateral=side*normal(axis);
    const V2 p=.73*axis+.32*lateral;
    const ParkedApproach face{2,k,sign,p};
    Track car{2,14,V2::Zero(),V2::Zero(),.46,4.,1.};
    car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},9};
    EXPECT_FALSE(guard.exit(p,p,{car},4.1));
    EXPECT_FALSE(guard.observe(face,p,{car},4.1));
    car.stamp=4.1;car.departing=1;car.p=.12*lateral;
    car.last_measurement=car.last_step=car.p;
    EXPECT_FALSE(guard.observe({},p,{car},4.15));
    const auto side_only=guard.exit(p,p,{car},4.15);
    ASSERT_TRUE(side_only);
    EXPECT_FALSE(side_only->closing);
    EXPECT_TRUE(side_only->accepts(lateral));
    EXPECT_FALSE(side_only->accepts(-lateral));
    car.stamp=4.2;car.last_step=.03*axis;car.last_measurement+=car.last_step;
    EXPECT_FALSE(guard.observe({},p,{car},4.27));
    const auto diagonal=guard.exit(p,p,{car},4.27);
    ASSERT_TRUE(diagonal);
    EXPECT_TRUE(diagonal->closing);
    EXPECT_TRUE(diagonal->accepts(axis+lateral));
    EXPECT_FALSE(diagonal->accepts(lateral));
    EXPECT_FALSE(diagonal->accepts(axis-lateral));
    EXPECT_FALSE(guard.exit(p,p,{car},4.40));
    EXPECT_FALSE(guard.exit(p,p,{car,car},4.27));
    EXPECT_FALSE(guard.exit(p,p-.65*lateral,{car},4.27));
    car.unseen=true;EXPECT_FALSE(guard.exit(p,p,{car},4.27));
    car.unseen=false;car.id=3;EXPECT_FALSE(guard.exit(p,p,{car},4.27));
  }
}

TEST(Settle, RejectedParkingMovesOnlyToTheObservedSideOfAFreshSingleNeighbour){
  for(int k:{0,1}) for(int sign:{-1,1}) for(int side:{-1,1}){
    ParkingDeparture guard;
    const V2 axis=sign*V2::Unit(k),lateral=side*normal(axis);
    const V2 p=axis+.58*lateral;
    const ParkedApproach face{2,k,sign,p};
    Track car{2,14,V2::Zero(),V2::Zero(),.46,4.,1.};
    car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},9};
    EXPECT_TRUE(guard.waitingStep(p,{car},4.1).isZero());
    EXPECT_FALSE(guard.observe(face,p,{car},4.1));
    auto step=guard.waitingStep(p,{car},4.1);
    EXPECT_GT(step.dot(lateral),.50);
    EXPECT_LE(step.norm(),.62);
    EXPECT_DOUBLE_EQ(step.dot(axis),0.);
    EXPECT_TRUE(guard.waitingStep(p,{car,car},4.1).isZero());
    EXPECT_TRUE(guard.waitingStep(p,{car},4.23).isZero());
    EXPECT_TRUE(guard.waitingStep(p+.38*lateral,{car},4.1).isZero());
    EXPECT_TRUE(guard.waitingStep(axis,{car},4.1).isZero());
    car.unseen=true;EXPECT_TRUE(guard.waitingStep(p,{car},4.1).isZero());
    car.unseen=false;car.departing=1;
    EXPECT_TRUE(guard.waitingStep(p,{car},4.1).isZero());
    car.departing=0;car.stamp=4.4;
    EXPECT_FALSE(guard.observe({},p,{car},4.50));
    car.stamp=4.8;
    EXPECT_FALSE(guard.observe({},p,{car},4.90));
    EXPECT_GT(guard.waitingStep(p,{car},4.9).dot(lateral),.5);
    car.stamp=5.2;
    EXPECT_FALSE(guard.observe({},p,{car},5.30));
    car.stamp=5.6;
    EXPECT_FALSE(guard.observe({},p,{car},5.69));
    EXPECT_TRUE(guard.waitingStep(p,{car},5.69).isZero());
  }
}

TEST(Settle, PartialDepartureCanGuardOneSideButNeverCreateAPredictedTrack){
  ParkingDeparture guard;
  const V2 p(-.43,.94);
  const ParkedApproach face{2,1,1,p};
  Track car{2,14,V2::Zero(),V2::Zero(),.46,4.,1.};
  car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},9};
  EXPECT_FALSE(guard.observe(face,p,{car},4.11));
  car.stamp=4.1;car.p={-.08,.046};car.v={-.34,.14};car.quiet=0;
  auto jump=guard;
  EXPECT_FALSE(jump.observe({},p,{car},4.22));
  EXPECT_TRUE(jump.withdrawalSide(p,4.22).isZero());
  car.brake_hint={0.,.24};
  EXPECT_FALSE(guard.observe({},p,{car},4.22));
  EXPECT_TRUE(guard.withdrawalSide(p,4.22).isApprox(-V2::UnitX()));
  EXPECT_FALSE(guard.observe({},p,{},4.83));
  EXPECT_TRUE(guard.withdrawalSide(p,4.83).isApprox(-V2::UnitX()));
  EXPECT_TRUE(guard.withdrawalSide(p,4.91).isZero());
  EXPECT_FALSE(guard.observe({},p,{},4.0));
  EXPECT_TRUE(guard.withdrawalSide(p,4.22).isZero());
}

TEST(Settle, CroppedVelocityCannotCancelAnOngoingWithdrawalOrRenewItIndefinitely){
  ParkingDeparture guard;
  const V2 p(-.29,.86);
  const ParkedApproach face{2,1,1,p};
  Track car{2,12,V2::Zero(),V2::Zero(),.46,4.,2.};
  car.quiet=6;car.box=car.measured={{-.31,-.25},{.31,.25},8};
  EXPECT_FALSE(guard.observe(face,p,{car},4.11));
  car.stamp=4.1;car.p.y()=.085;car.v.y()=.55;car.quiet=0;
  ASSERT_TRUE(guard.observe(face,p,{car},4.22));
  car.v.setZero();car.radius=.29;
  for(int i=2;i<=6;++i){
    car.stamp=4.+.1*i;
    const auto reserved=guard.observe({},p,{car},car.stamp+.10);
    ASSERT_TRUE(reserved);
    EXPECT_NEAR(reserved->v.y(),.55,1.e-8);
    EXPECT_DOUBLE_EQ(reserved->stamp,4.1);
  }
  EXPECT_FALSE(guard.observe({},p,{car},4.74));
}

TEST(Settle, EndAnObservedApproachWithAZeroCommandInsideTheRequestedStopBand){
  EXPECT_TRUE(ParkingView::coastToStop({0.,.029},{0.,.06}));
  EXPECT_TRUE(ParkingView::coastToStop({.025,.005},{0.,.010}));
  EXPECT_FALSE(ParkingView::coastToStop({0.,.029},{0.,-.06}));
  EXPECT_FALSE(ParkingView::coastToStop({0.,.032},{0.,.078}));
  EXPECT_FALSE(ParkingView::coastToStop({0.,.029},{.045,.0}));
  EXPECT_FALSE(ParkingView::coastToStop({0.,.029},{0.,.09}));
}

TEST(Settle, CounterRotationUsesMeasuredYawRateAndOnlyTheIncomingSector){
  for(double goal:{-kPi,-kPi/2,0.,kPi/2,kPi}){
    const double incoming=wrap(goal+1.2);
    EXPECT_TRUE(ParkingView::releaseTurn(goal,incoming,1.5));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,incoming,0.));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,incoming,-1.5));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,incoming,2.5));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,wrap(goal-1.2),1.5));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,wrap(goal+.3),1.5));
    EXPECT_FALSE(ParkingView::releaseTurn(goal,wrap(goal+1.7),1.5));
    const double hold=ParkingView::counterTurn(incoming,1.5);
    EXPECT_NEAR(wrap(hold-incoming),-.85,1.e-8);
  }
}

TEST(Settle, RotatePastTheParkedFaceBeforeTakingTheFinalHiddenBearing){
  for(double sign:{-1.,1.}){
    const double bearing=-2.8*sign,arrival=2.7*sign;
    const auto aim=ParkingView::pivotLook(arrival,0.,bearing);
    ASSERT_TRUE(aim);
    EXPECT_GT(sign*wrap(*aim-arrival),.0);
    EXPECT_GT(sign*wrap(*aim-bearing),.18);
    EXPECT_FALSE(ParkingView::pivotLook(*aim,0.,bearing));
    EXPECT_FALSE(ParkingView::pivotLook(arrival,bearing+.3,bearing));
    EXPECT_FALSE(ParkingView::pivotLook(arrival,wrap(bearing+kPi),bearing));
  }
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

TEST(Passage, AllowForLiftDriftAtAnAlreadyOpenLevelExit){
  for(double sign:{-1.,1.}){
    auto w=hall(true);
    for(int i=0;i<w.w*w.h;++i){
      const V2 x=w.center(i);
      if(x.x()>.27 && sign*x.y()<-.39) w.terrain[i].blocked=1.;
    }
    w.distances();
    PlannerConfig cfg;cfg.field_grade=true;
    Planner planner(w,cfg);
    ASSERT_EQ(planner.links().size(),2u);
    const auto& edge=planner.links().front();
    const V2 side(0.,sign),nominal=edge.exit+.024*side;
    ASSERT_TRUE(planner.pivotClear(nominal));
    ASSERT_FALSE(planner.tightPivot(nominal,.032));
    const auto q=planner.exitPivot(nominal,nominal,side,0.,0.);
    ASSERT_TRUE(q);
    EXPECT_TRUE(planner.tightPivot(*q,.032));
    EXPECT_TRUE(planner.spinClear(*q-.020*side));
    EXPECT_LE((*q-nominal).norm(),.055);
    EXPECT_GT((*q-nominal).dot(side),0.);
    EXPECT_TRUE(planner.fixedHeading(nominal,*q,0.));
  }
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

TEST(Passage, LiftDuringLossRequiresOnTimeAcknowledgementAndUnbrokenFreshAngles){
  Gimbal g;
  g.connected=g.want_upright=g.ack_up=true;g.ack_t=1.1;
  g.joints.roll=kPi/2;
  for(int failure:{0,1,2,3,4,5}){
    LiftReceipt proof;
    for(int k=0;k<640;++k){
      g.joints.t=1.2+.01*k;
      g.ack_t=failure==1?.85:failure==2?7.01:1.1;
      g.joints.roll=failure==3 && k==606?.01:kPi/2;
      if(failure==4 && k>=607 && k<612) continue;
      proof.observe(g,1.,g.joints.t+.01);
    }
    EXPECT_EQ(proof.current(g,1.,g.joints.t+(failure==5?.1:.012)), failure==0);
  }
}

TEST(Passage, RecoveredLiftOnNarrowShoulderIsVerifiedAtRest){
  auto arena=hall(true);
  for(int i=0;i<arena.w*arena.h;++i){
    const V2 p=arena.center(i);
    if(p.x()>.21 && p.x()<1.86 && std::abs(p.y())>.38) arena.terrain[i].blocked=1.;
  }
  arena.distances();
  const Planner plan(arena,{});
  ASSERT_EQ(plan.links().size(),2u);
  const auto& link=plan.links().front();
  ASSERT_FALSE(plan.spinClear(link.exit));
  ASSERT_TRUE(plan.fixedHeading(link.exit,link.exit,0.));
  Navigator controller(arena,{});
  Perception scene(arena);
  auto m=stationary(link.entry);
  Gimbal g;g.connected=g.want_upright=true;g.joints.roll=kPi/2;
  double t=10.;
  auto tick=[&](){
    g.joints.t=m.t=t+=.02;
    Cloud points;
    for(double y:{-.377,.377}) for(double x=-.12;x<.13;x+=.02)
      for(double z:{.09,.15,.19})
        points.push_back((m.sensor.inverse()*V3(x,y,z)).cast<float>());
    scene.observe(points,m);
    return controller.update(m,scene,g,t);
  };
  ASSERT_TRUE(controller.accept({{2.6,0.},0.},t));
  for(int k=0;k<24;++k) tick();
  ASSERT_EQ(controller.phase(),Phase::fold);
  g.want_upright=false;g.joints.roll=0.;g.ack_up=false;g.ack_t=t;
  for(int k=0;k<12;++k) tick();
  ASSERT_EQ(controller.phase(),Phase::cross);
  m=stationary(link.exit);
  for(int k=0;k<14;++k) tick();
  ASSERT_EQ(controller.phase(),Phase::raise);
  controller.hold();
  g.ack_up=g.want_upright=true;g.ack_t=t+.1;g.joints.roll=kPi/2;
  for(int k=1;k<=650;++k){
    g.joints.t=t+k*.01;
    controller.observeLift(g,g.joints.t);
  }
  {
    auto held=controller;
    auto arm=g;
    auto pose=stationary(link.exit+V2(.085,0.));
    Perception recovered(arena);
    arm.joints.t=pose.t=t+6.52;
    held.observeLift(arm,pose.t);
    recovered.observe({},pose);
    const auto cmd=held.update(pose,recovered,arm,pose.t);
    EXPECT_FALSE(cmd.abort);
    EXPECT_EQ(held.phase(),Phase::raise);
    EXPECT_EQ(held.detail(),"VERIFY_EXIT_CHORD");
    EXPECT_NEAR(cmd.world.x(),-.085,1.e-8);
    EXPECT_NEAR(cmd.world.y(),0.,1.e-8);
    EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
    EXPECT_FALSE(plan.liftChord(link.exit,link.exit+V2(0.,.09),0.,0.,V2::Zero()));
    EXPECT_FALSE(plan.liftChord(link.exit,link.exit+V2(.13,0.),0.,0.,V2::Zero()));
    EXPECT_FALSE(plan.liftChord(link.exit,link.exit+V2(.05,0.),0.,.12,V2::Zero()));
    EXPECT_FALSE(plan.liftChord(link.exit,link.exit+V2(.05,0.),0.,0.,V2(.15,0.)));
  }
  for(double shift:{.015,.090}){
    auto held=controller;
    auto arm=g;
    auto pose=stationary(link.exit+V2(0.,shift));
    Perception recovered(arena);
    for(int k=0;k<15;++k){
      pose.velocity.x()=k<5?.082:0.;
      arm.joints.t=pose.t=t+6.52+.02*k;
      held.observeLift(arm,pose.t);
      recovered.observe({},pose);
      const auto cmd=held.update(pose,recovered,arm,pose.t);
      EXPECT_TRUE(cmd.world.isZero());
      EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
      if(shift>.06){
        EXPECT_TRUE(cmd.abort);
        EXPECT_EQ(held.interlock(),"EXIT_CLEARANCE");
        break;
      }
      ASSERT_FALSE(cmd.abort);
      if(k<9){EXPECT_EQ(held.phase(),Phase::raise);}
      if(held.phase()==Phase::plan) break;
    }
    if(shift<.06){EXPECT_EQ(held.phase(),Phase::plan);}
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
  // Simulate a localization hold extending beyond the lift deadline.
  // Require a timely acknowledgement, uninterrupted encoder coverage
  // and a newly observed safe exit before ending the lift.
  for(int scenario:{0,1,2,3}){
    auto held=controller;
    auto pose=m;
    auto arm=g;
    Perception recovered(arena);
    arm.ack_up=arm.want_upright=true;
    arm.ack_t=t+(scenario==2?6.05:.1);
    arm.joints.roll=kPi/2;
    if(scenario!=3) held.hold();
    for(int k=1;k<=650;++k){
      arm.joints.t=t+k*.01;
      if(scenario!=1) held.observeLift(arm,arm.joints.t);
    }
    for(int k=0;k<8;++k){
      pose.t=t+6.52+k*.02;
      arm.joints.t=pose.t;
      if(scenario!=1) held.observeLift(arm,pose.t);
      recovered.observe({},pose);
      const auto cmd=held.update(pose,recovered,arm,pose.t);
      EXPECT_DOUBLE_EQ(cmd.yaw_rate,0.);
      EXPECT_TRUE(cmd.world.isZero());
      if(scenario!=0){
        EXPECT_TRUE(cmd.abort);
        EXPECT_EQ(held.detail(),"RAISE_TIMEOUT");
        break;
      }
      ASSERT_FALSE(cmd.abort);
      if(k<4){EXPECT_EQ(held.phase(),Phase::raise);}
      if(held.phase()==Phase::plan) break;
    }
    if(scenario==0){EXPECT_EQ(held.phase(),Phase::plan);}
  }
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

TEST(FixedFold, TranslateOnlyWithCurrentLock){
  auto w=hall();
  PlannerConfig cfg;cfg.fixed_fold=true;
  Navigator nav(w,cfg);
  Perception scene(w);
  ASSERT_TRUE(nav.accept({{1.,0.},0.},1.));
  Gimbal g;g.connected=true;
  auto step=[&](double t,double stamp){
    auto m=stationary({-1.,0.});
    m.t=scene.stamp=t;
    g.joints.t=stamp;
    const auto cmd=nav.update(m,scene,g,t);
    EXPECT_FALSE(cmd.request_up.has_value());
    EXPECT_EQ(cmd.yaw_rate,0.);
    return cmd.world.norm();
  };
  EXPECT_GT(step(1.,1.),0.);
  g.want_upright=true;
  EXPECT_EQ(step(1.02,1.02),0.);
  g.want_upright=false;
  EXPECT_EQ(step(1.10,1.02),0.);
  g.spinning=true;
  EXPECT_EQ(step(1.12,1.12),0.);
  g.spinning=false;
  EXPECT_GT(step(1.14,1.14),0.);
  g.joints.roll=.04;
  EXPECT_EQ(step(1.16,1.16),0.);
}

TEST(FixedFold, AbortWhenPushedOffHeading){
  auto w=hall();
  PlannerConfig cfg;cfg.fixed_fold=true;
  Navigator nav(w,cfg);
  Perception scene(w);
  ASSERT_TRUE(nav.accept({{1.,0.},0.},1.));
  Gimbal g;g.connected=true;
  auto m=stationary({-1.,0.},-.28);
  m.t=scene.stamp=g.joints.t=1.;
  const auto cmd=nav.update(m,scene,g,1.);
  EXPECT_TRUE(cmd.abort);
  EXPECT_TRUE(cmd.world.isZero());
  EXPECT_EQ(cmd.yaw_rate,0.);
  EXPECT_FALSE(cmd.request_up);
  EXPECT_EQ(nav.detail(),"FIXED_YAW_DRIFT");
}

TEST(FixedFold, RejectDiagonalBodyAtNarrowGate){
  auto w=hall(true);
  PlannerConfig cfg;cfg.fixed_fold=true;
  Planner planner(w,cfg);
  const auto plan=planner.plan({-2.,0.},{2.,0.},{},1.,-1,kPi/4,kPi/4);
  EXPECT_FALSE(plan.valid());
}

TEST(FixedFold, CrossInEitherAxisWithoutLift){
  for(double yaw:{0.,kPi/2}){
    auto w=hall(true);
    PlannerConfig cfg;cfg.fixed_fold=true;
    Navigator nav(w,cfg);
    Perception scene(w);
    Gimbal g;g.connected=true;
    ASSERT_TRUE(nav.accept({{2.,0.},yaw},1.));
    auto step=[&](V2 p,double t){
      auto m=stationary(p,yaw);
      m.t=scene.stamp=g.joints.t=t;
      const auto cmd=nav.update(m,scene,g,t);
      EXPECT_FALSE(cmd.request_up.has_value());
      EXPECT_EQ(cmd.yaw_rate,0.);
      return cmd.world.x();
    };
    step({-2.,0.},1.);
    ASSERT_TRUE(nav.plan().crossing);
    const auto link=*nav.plan().crossing;
    EXPECT_GT(step(link.entry,2.),0.);
    ASSERT_EQ(nav.phase(),Phase::cross);
    g.spinning=true;
    EXPECT_EQ(step({0.,0.},2.5),0.);
    g.spinning=false;
    EXPECT_GT(step({0.,0.},2.6),0.);
    step(link.exit,3.);
    EXPECT_EQ(nav.phase(),Phase::plan);
    EXPECT_EQ(nav.detail(),"FOLDED_EXIT");
  }
}

} // namespace
} // namespace sentry
