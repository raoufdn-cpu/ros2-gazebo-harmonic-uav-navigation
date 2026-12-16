// SPDX-License-Identifier: Apache-2.0
#include "tfluna_guided_nav/core.hpp"
#include <cstdlib>
#include <iostream>
#include <set>
using namespace tfluna_nav;
int checks=0;
void check(bool ok,const std::string& why){++checks;if(!ok){std::cerr<<"FAIL: "<<why<<"\n";std::exit(1);}}
void near(double a,double b,double eps,const std::string& why){check(std::abs(a-b)<=eps,why);}
struct Box{double xmin,xmax,ymin,ymax;};
double box_distance(Vec p,const Box& b) {
  return std::hypot(std::max({b.xmin-p.x,0.0,p.x-b.xmax}),std::max({b.ymin-p.y,0.0,p.y-b.ymax}));
}
double raycast(Vec origin,Vec dir,const std::vector<Box>& boxes,double max_range) {
  double best=std::numeric_limits<double>::infinity();
  for(auto b:boxes) {
    double low=0,high=max_range;
    for(int axis=0;axis<2;++axis) {
      double p=axis?origin.y:origin.x,d=axis?dir.y:dir.x,min=axis?b.ymin:b.xmin,max=axis?b.ymax:b.xmax;
      if(std::abs(d)<1e-9){if(p<min||p>max){high=-1;break;}continue;}
      double t0=(min-p)/d,t1=(max-p)/d;if(t0>t1)std::swap(t0,t1);
      low=std::max(low,t0);high=std::min(high,t1);
    }
    if(high>=low&&low<=max_range)best=std::min(best,low);
  }return best;
}
Reading measure(const Config& c,const State& s,double time,const std::vector<Box>& boxes) {
  auto origin=s.p+s.q.rotate(c.sensor_offset);auto dir=s.q.rotate(c.beam_body());
  return decode_range(raycast(origin,dir,boxes,c.range_max),c.range_min,c.range_max,true,c,{time,s.p,s.q},time);
}
void primitives() {
  Config c;c.validate();
  near(wrap(179*rad-(-179*rad)),-2*rad,1e-10,"yaw wrap");
  near(Quat::from_yaw(pi/2).rotate({1,0,0}).y,1,1e-9,"body X to ENU north");
  near(c.stopping_range(1),1.0+0.4+1/(2*0.6),1e-9,"braking envelope");
  near(c.allowed_speed(c.stopping_range(0.5)),0.5,1e-9,"inverse speed envelope");
  Pose p{1,{0,0,3},{}};
  check(decode_range(NAN,.2,8,true,c,p,1).kind==RangeKind::Unknown,"NaN unknown");
  check(decode_range(INFINITY,.2,8,false,c,p,1).kind==RangeKind::Unknown,"real no return unknown");
  check(decode_range(INFINITY,.2,8,true,c,p,1).kind==RangeKind::Clear,"trusted Gazebo no hit");
  check(decode_range(-INFINITY,.2,8,true,c,p,1).kind==RangeKind::TooClose,"negative inf too close");
  check(decode_range(.1,.2,8,true,c,p,1).kind==RangeKind::TooClose,"blind zone stops");
  near(decode_range(40,.05,60,true,c,p,1).distance,8,1e-9,"old 60 m model clamped to 8");
  near(decode_range(INFINITY,.2,2.5,true,c,p,1).distance,2.5,1e-9,"source range limit preserved");
  check(decode_range(20,.2,8,true,c,p,1).kind==RangeKind::Unknown,"impossible finite reading rejected");
  PoseHistory h;check(h.push({1,{0,0,0},Quat::from_yaw(179*rad)}),"pose insert");
  check(h.push({1.1,{1,0,0},Quat::from_yaw(-179*rad)}),"pose insert2");
  check(!h.push({1.05,{},{}}),"out of order pose rejected");
  auto mid=h.at(1.05,.1);check(mid.has_value(),"timestamp interpolation");
  near(mid->p.x,.5,1e-8,"interpolated position");near(std::abs(mid->q.yaw()),pi,1e-8,"short quaternion arc");
  check(!h.at(2,.1),"stale pose cannot pair");
  bool threw=false;try{Config bad=c;bad.range_max=60;bad.validate();}catch(const std::exception&){threw=true;}
  check(threw,"unbounded sensor config rejected");
}
void planner_tests() {
  Config c;c.simulation_relaxed_planner=false;PolarScan scan(c);scan.reset({0,0,3},1);
  std::vector<Box> wall{{2.5,3.0,-1,1}};
  for(int i=0;i<720;++i){double a=i*.5*rad;State s{{0,0,3},{},Quat::from_yaw(a)};scan.add(measure(c,s,2+i*.01,wall));}
  near(scan.coverage(),1,0,"all bins covered");
  check(!scan.corridor(0,2,12),"forward capsule collides with wall");
  check(scan.corridor(pi/2,2,12),"side corridor clear");
  auto plan=scan.choose({8,0,3},0,0,{},12);check(plan.valid,"detour found");
  check(box_distance(plan.end,wall.front())>c.body_radius+c.margin,"chosen endpoint clears the wall");
  check(!scan.corridor(pi/2,2,100),"expired map not treated clear");
  scan.bins[10].known=false;check(!scan.choose({8,0,3},0,0,{},12).valid,"unknown sector blocks unverified corridor");
  PolarScan narrow(c);narrow.reset({0,0,3},1);
  std::vector<Box> slit{{2,2.4,-8,-.25},{2,2.4,.25,8}};
  for(int i=0;i<720;++i){State s{{0,0,3},{},Quat::from_yaw(i*.5*rad)};narrow.add(measure(c,s,2+i*.01,slit));}
  check(!narrow.corridor(0,2,12),"center ray through slit is insufficient for drone width");
}
void sector_tests() {
  Config c;PolarScan fan(c);fan.reset({0,0,3},1,true,179*rad);
  for(int i=-180;i<=180;++i) {
    State s{{0,0,3},{},Quat::from_yaw((179+i*.25)*rad)};
    fan.add(measure(c,s,2+i*.001,{}));
  }
  near(fan.coverage(),1,0,"fan coverage across yaw wrap");
  check(fan.corridor(179*rad,3,3),"measured forward fan permits 3m");
  check(!fan.corridor(-1*rad,3,3),"fan cannot plan behind vehicle");
  check(!fan.corridor(179*rad,3,100),"expired fan rejected");
  for(std::size_t i=0;i<fan.bins.size();++i)if(fan.in_sector(i)){fan.bins[i].known=false;break;}
  check(fan.corridor(179*rad,3,3),"missing edge outside chosen route does not veto motion");
  for(std::size_t i=0;i<fan.bins.size();++i)
    if(std::abs(wrap(fan.angle(i)-179*rad))<8*rad)fan.bins[i].known=false;
  check(!fan.corridor(179*rad,3,3),"large unobserved gap on route rejected");
  Controller ctrl(c);State s{{0,0,3},{},{}};double t=10,dt=.05;
  ctrl.start(s,{7,0,3},t);
  int full=0,sweeps=0;Phase previous=Phase::Idle;
  double low=0,high=0;bool finished=false;
  for(int i=0;i<4000;++i) {
    t+=dt;ctrl.observe(measure(c,s,t,{}));auto cmd=ctrl.step(s,t,dt);
    if(cmd.phase!=previous) {
      if(cmd.phase==Phase::Scan)++full;
      if(cmd.phase==Phase::Sweep) {
        ++sweeps;
        if(sweeps==1)check(s.p.x>2.8&&s.p.x<3.15,"first periodic scan after 3m, not 1m");
      }
      previous=cmd.phase;
    }
    if(cmd.phase==Phase::Sweep) {low=std::min(low,s.q.yaw());high=std::max(high,s.q.yaw());}
    if(ctrl.terminal()){finished=true;break;}
    Vec dv=limit_xy((cmd.velocity-s.v)*(dt/.25),.8*dt);s.v=s.v+dv;s.p=s.p+s.v*dt;
    s.q=Quat::from_yaw(s.q.yaw()+clamp(wrap(cmd.yaw-s.q.yaw())*dt/.15,-25*rad*dt,25*rad*dt));
  }
  check(finished&&ctrl.phase()==Phase::Reached,"periodic fan reaches manual target");
  check(full==1&&sweeps==2,"7m route uses one full scan and two sector scans");
  check(low<-44*rad&&high>44*rad&&low>-46*rad&&high<46*rad,"measured sweep reaches right/left 45 without spinning");
}
void sparse_planner_tests() {
  Config c;PolarScan map(c);map.reset({0,0,0.5},1);
  for(std::size_t i=0;i<map.bins.size();++i) {
    State s{{0,0,.5},{},Quat::from_yaw(map.angle(i))};
    map.add(decode_range(4,.05,60,true,c,{2,s.p,s.q},2));
  }
  for(std::size_t i=0;i<map.bins.size();++i)if(i%5>=3)map.bins[i].known=false;
  map.bins[0].known=false;
  near(map.coverage(),107.0/180,1e-9,"regression: measured coverage 59.44 percent");
  auto plan=map.choose({10,0,.5},0,0,{},3);
  check(plan.valid&&plan.length>2,"4m front clearance and 59% coverage allow forward movement");
  check(std::abs(plan.yaw)<10*rad,"sparse scan selects goal direction");
  near(map.coverage(),107.0/180,1e-9,"inferred small gaps do not falsify measured coverage");
  check(!map.corridor(plan.yaw,plan.length,100),"sparse route cannot use stale data");
  for(std::size_t i=0;i<map.bins.size();++i)
    if(std::abs(wrap(map.angle(i)))<20*rad)map.bins[i].known=false;
  check(!map.corridor(0,2,3),"large front gap remains unknown");
  PolarScan close(c);close.reset({0,0,.5},1);
  for(std::size_t i=0;i<close.bins.size();++i){
    State s{{0,0,.5},{},Quat::from_yaw(close.angle(i))};
    close.add(decode_range(.9,.05,60,true,c,{2,s.p,s.q},2));
  }
  check(!close.choose({10,0,.5},0,0,{},3).valid,"surrounded by sub-meter readings does not force forward movement");
  close.bins[0].known=true;close.bins[0].hit=true;close.bins[0].time=3;close.bins[0].point={0,.9,.5};
  check(close.near_known_obstacle({0,0,.5},{1,0,0},3),"measured side obstacle within one meter trips guard");
  check(!close.near_known_obstacle({0,0,.5},{1,0,0},100),"old side measurements expire");
  State s{{0,0,.5},{},{}};Controller ctrl(c);ctrl.start(s,{10,0,.5},10);
  for(int i=1;i<4000;++i){
    double t=10+i*.05;
    if(i%5==0||i==1)ctrl.observe(measure(c,s,t,{})); // 4 Hz, not the previous ideal 20 Hz
    auto cmd=ctrl.step(s,t,.05);
    if(ctrl.phase()==Phase::Move){
      check(ctrl.scan.coverage()<.9,"low-rate scan really has missing bins");
      check(ctrl.rotation()<365*rad,"incomplete coverage no longer causes 380-degree spin");
      std::cout<<"sparse 4Hz startup: MOVE, measured coverage="<<100*ctrl.scan.coverage()<<"% turn="<<ctrl.rotation()/rad<<" deg\n";
      return;
    }
    check(!ctrl.terminal(),"low-rate data proceeds to MOVE rather than BLOCKED");
    s.v=cmd.velocity;s.p=s.p+s.v*.05;
    s.q=Quat::from_yaw(s.q.yaw()+clamp(wrap(cmd.yaw-s.q.yaw())*.05/.15,-25*rad*.05,25*rad*.05));
  }
  check(false,"low-rate scan must leave scan phase");
}
struct Result{Phase phase;int scans;double time,min_clearance;std::set<Phase> visited;};
Result scenario(const std::string& label,std::vector<Box> boxes,Vec goal,double start_yaw=0,
                bool drop=false,bool moving_obstacle=false,double lag=.25,Vec wind={},int stride=1) {
  Config c;Controller ctrl(c);State s{{0,0,3},{},Quat::from_yaw(start_yaw)};
  State measured=s;
  double t=10,dt=.05,min_clearance=1e9;ctrl.start(s,goal,t);std::set<Phase> states;
  bool dropped=false,injected=false;
  for(int step=0;step<23000;++step) {
    t+=dt;
    if(drop&&ctrl.phase()==Phase::Move&&!dropped){dropped=true;}
    if(moving_obstacle&&ctrl.phase()==Phase::Move&&!injected) {
      boxes.push_back({s.p.x+1.6,s.p.x+2.0,s.p.y-.6,s.p.y+.6});injected=true;
    }
    if(step%stride==0){measured=s;if(!dropped)ctrl.observe(measure(c,s,t,boxes));}
    auto cmd=ctrl.step(measured,t,dt);states.insert(cmd.phase);
    check(cmd.velocity.finite()&&std::isfinite(cmd.yaw),label+" finite command");
    check(cmd.velocity.xy()<=c.speed+1e-8,label+" command bounded");
    if(ctrl.terminal()) {
      std::cout<<label<<": "<<name(ctrl.phase())<<" scans="<<ctrl.scans()<<" time="<<t-10
        <<" clearance="<<min_clearance<<" reason="<<ctrl.reason()<<"\n";
      return {ctrl.phase(),ctrl.scans(),t-10,min_clearance,states};
    }
    Vec desired=cmd.velocity+wind,dv=(desired-s.v)*(dt/lag);dv=limit_xy(dv,0.8*dt);
    s.v=s.v+dv;s.p=s.p+s.v*dt;
    double yaw=s.q.yaw()+clamp(wrap(cmd.yaw-s.q.yaw())*dt/.15,-25*rad*dt,25*rad*dt);
    s.q=Quat::from_yaw(yaw);
    for(auto box:boxes){min_clearance=std::min(min_clearance,box_distance(s.p,box));check(box_distance(s.p,box)>c.body_radius,label+" no physical footprint collision");}
  }
  std::cerr<<label<<" timeout state="<<name(ctrl.phase())<<" reason="<<ctrl.reason()<<"\n";
  return {ctrl.phase(),ctrl.scans(),t-10,min_clearance,states};
}
void abort_tests() {
  Config c;State s{{0,0,3},{},{}};
  for(int test=0;test<5;++test) {
    Controller ctrl(c);ctrl.start(s,{8,0,3},10);ctrl.observe(measure(c,s,10,{}));
    State broken=s;double dt=.05,now=10.05;
    if(test==0){now=11;}
    if(test==1){dt=.5;}
    if(test==2){broken.p.x=2;}
    if(test==3){broken.v.x=2;}
    if(test==4){broken.q.w=NAN;}
    auto cmd=ctrl.step(broken,now,dt);
    check(ctrl.phase()==Phase::Aborted,"watchdog abort "+std::to_string(test));
    near(cmd.velocity.norm(),0,0,"abort zero velocity");
  }
}
int main() {
  primitives();planner_tests();abort_tests();sector_tests();sparse_planner_tests();
  auto open=scenario("open east",{}, {5,0,3});check(open.phase==Phase::Reached,"open goal reached");
  auto north=scenario("yaw wrap goal",{}, {-4,-1,3},179*rad);check(north.phase==Phase::Reached,"wrapped yaw goal reached");
  auto wall=scenario("single box",{{2.5,3.5,-1,1}},{7,0,3});check(wall.phase==Phase::Reached,"box detour reached");
  check(wall.visited.count(Phase::Scan)&&wall.visited.count(Phase::Align)&&wall.visited.count(Phase::Move),"detour exercises measured scan, alignment, movement");
  auto stagger=scenario("staggered boxes",{{2.5,3.3,-.8,.8},{4.5,5.2,.4,2.6}},{8,0,3});check(stagger.phase==Phase::Reached,"staggered goal reached");
  auto dropout=scenario("sensor dropout",{}, {5,0,3},0,true);check(dropout.phase==Phase::Aborted,"dropout stops");
  auto dynamic=scenario("obstacle appears",{}, {5,0,3},0,false,true);check(dynamic.scans>=2,"live obstacle causes rescan");
  check(dynamic.phase==Phase::Reached,"appearing obstacle detour preserves destination");
  auto ring=scenario("enclosed",{{1.2,1.5,-2,2},{-1.5,-1.2,-2,2},{-2,2,1.2,1.5},{-2,2,-1.5,-1.2}},{5,0,3});
  check(ring.phase==Phase::Blocked,"enclosed reports blocked");
  auto wind=scenario("lag and drift",{}, {4,0,3},0,false,false,.5,{0,.015,0});check(wind.phase==Phase::Reached,"lag/wind goal reached");
  auto lowrate=scenario("4Hz pose and lidar",{}, {7,0,3},0,false,false,.25,{},5);
  check(lowrate.phase==Phase::Reached,"sparse periodic sweeps continue to goal");
  auto lowrate_box=scenario("4Hz box detour",{{3.5,4.5,-1,1}}, {8,0,3},0,false,false,.25,{},5);
  check(lowrate_box.phase==Phase::Reached,"sparse route detours around measured box");
  std::cout<<"PASS "<<checks<<" assertions (includes repeated per-step checks).\n";
}
