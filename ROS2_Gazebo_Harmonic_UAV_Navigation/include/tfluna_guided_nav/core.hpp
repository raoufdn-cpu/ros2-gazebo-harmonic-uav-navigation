// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace tfluna_nav {
constexpr double pi=3.14159265358979323846;
constexpr double rad=pi/180.0;
inline double clamp(double x,double lo,double hi) {return std::clamp(x,lo,hi);}
inline double wrap(double a) {return std::remainder(a,2*pi);}
struct Vec {
  double x=0,y=0,z=0;
  Vec operator+(Vec b) const {return {x+b.x,y+b.y,z+b.z};}
  Vec operator-(Vec b) const {return {x-b.x,y-b.y,z-b.z};}
  Vec operator*(double a) const {return {x*a,y*a,z*a};}
  double xy() const {return std::hypot(x,y);}
  double norm() const {return std::hypot(xy(),z);}
  bool finite() const {return std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z);}
};
inline double dot(Vec a,Vec b) {return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec heading(double a) {return {std::cos(a),std::sin(a),0};}
inline Vec limit_xy(Vec v,double max) {
  if(v.xy()>max) {double s=max/v.xy();v.x*=s;v.y*=s;} return v;
}
struct Quat {
  double x=0,y=0,z=0,w=1;
  bool valid()const {double n=x*x+y*y+z*z+w*w;return std::isfinite(n)&&std::abs(n-1)<0.01;}
  bool normalize() {
    double n=std::sqrt(x*x+y*y+z*z+w*w);
    if(!std::isfinite(n)||n<0.5||n>1.5)return false;
    x/=n;y/=n;z/=n;w/=n;return true;
  }
  Vec rotate(Vec v) const {
    Vec t{2*(y*v.z-z*v.y),2*(z*v.x-x*v.z),2*(x*v.y-y*v.x)};
    return v+t*w+Vec{y*t.z-z*t.y,z*t.x-x*t.z,x*t.y-y*t.x};
  }
  double yaw() const {return std::atan2(2*(w*z+x*y),1-2*(y*y+z*z));}
  double tilt() const {return std::acos(clamp(rotate({0,0,1}).z,-1,1));}
  static Quat from_yaw(double a) {return {0,0,std::sin(a/2),std::cos(a/2)};}
};
inline Quat interpolate(Quat a,Quat b,double u) {
  double d=a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w;
  if(d<0){b.x=-b.x;b.y=-b.y;b.z=-b.z;b.w=-b.w;}
  Quat q{a.x+(b.x-a.x)*u,a.y+(b.y-a.y)*u,a.z+(b.z-a.z)*u,a.w+(b.w-a.w)*u};
  if(!q.normalize())throw std::runtime_error("invalid orientation interpolation");
  return q;
}
struct Pose {double t=0;Vec p;Quat q;};
class PoseHistory {
  std::deque<Pose> data_;
public:
  void clear(){data_.clear();}
  bool push(Pose p) {
    if(!std::isfinite(p.t)||!p.p.finite()||!p.q.normalize())return false;
    if(!data_.empty()&&p.t<=data_.back().t)return false;
    data_.push_back(p);
    while(data_.size()>2&&p.t-data_.front().t>3.0)data_.pop_front();
    return true;
  }
  std::optional<Pose> at(double t,double tolerance) const {
    if(data_.empty()||!std::isfinite(t))return {};
    if(t<data_.front().t) {if(data_.front().t-t<=tolerance)return data_.front();return {};}
    if(t>=data_.back().t) {if(t-data_.back().t<=tolerance)return data_.back();return {};}
    for(std::size_t i=1;i<data_.size();++i) {
      if(data_[i].t<t)continue;
      const auto &a=data_[i-1],&b=data_[i];
      if(b.t-a.t>2*tolerance)return {};
      double u=(t-a.t)/(b.t-a.t);
      return Pose{t,a.p+(b.p-a.p)*u,interpolate(a.q,b.q,u)};
    }
    return {};
  }
};

struct Config {
  // Explicit simulation profile: missing bins away from the proposed route do
  // not veto movement. Small bounded angular gaps use the shorter neighbour.
  bool simulation_relaxed_planner=true;
  double max_scan_gap=8*rad;
  double range_min=0.2,range_max=8.0;
  Vec sensor_offset{0.32,0,0}; // existing front link + sensor pose, in body FLU
  double sensor_pitch=0,sensor_yaw=0;
  double speed=0.5,accel=0.35,brake_accel=0.6,reaction=0.4;
  double stop_distance=1.0,emergency_distance=0.45;
  double body_radius=0.45,margin=0.25,range_uncertainty=0.10;
  double yaw_rate=15*rad,bin_angle=2*rad,angle_uncertainty=2*rad;
  double segment_length=3.0,min_segment=0.65,goal_tolerance=0.35;
  double settle_speed=0.09,settle_s=0.8,scan_drift=0.25;
  double scan_tilt=5*rad,move_tilt=12*rad,max_tilt=22*rad;
  double scan_timeout=70,map_max_age=45,align_timeout=35;
  double range_timeout=0.5,mission_timeout=1200;
  double position_kp=0.7,position_kd=0.5,hold_speed=0.20;
  double altitude_kp=0.8,vertical_speed=0.35,altitude_tolerance=0.6;
  double max_observed_speed=1.5,maximum_radius=100;
  int max_scans=60,max_stagnant_segments=10;
  void validate() const {
    const double vals[]={range_min,range_max,speed,accel,brake_accel,reaction,
      stop_distance,body_radius,margin,range_uncertainty,
      yaw_rate,bin_angle,angle_uncertainty,segment_length,min_segment,goal_tolerance,
      settle_speed,settle_s,scan_drift,scan_tilt,move_tilt,max_tilt,scan_timeout,
      map_max_age,align_timeout,range_timeout,mission_timeout,position_kp,position_kd,
      hold_speed,altitude_kp,vertical_speed,altitude_tolerance,max_observed_speed,maximum_radius,max_scan_gap};
    for(double v:vals)if(!std::isfinite(v)||v<=0)throw std::invalid_argument("all control limits must be finite and positive");
    if(!std::isfinite(emergency_distance)||emergency_distance<0)
      throw std::invalid_argument("emergency_distance_m must be finite and >= 0 (0 disables hard abort)");
    if(!sensor_offset.finite()||!std::isfinite(sensor_pitch)||!std::isfinite(sensor_yaw)||
       std::abs(sensor_pitch)>1e-6||std::abs(sensor_yaw)>1e-6||
       range_min>=range_max||range_max>8.0||(emergency_distance>0&&emergency_distance>=stop_distance)||
       min_segment>segment_length||segment_length+body_radius+margin>=range_max||
       bin_angle>5*rad||bin_angle<0.5*rad||max_scan_gap<bin_angle||max_scan_gap>15*rad||yaw_rate>30*rad||speed>2||
       scan_timeout<2*pi/yaw_rate+5||map_max_age<2*pi/yaw_rate+3||
       max_scans<1||max_stagnant_segments<1||max_observed_speed<=speed||
       stop_distance<body_radius+margin-sensor_offset.x+range_uncertainty)
      throw std::invalid_argument("inconsistent range, scan, braking, or geometry configuration");
  }
  Vec beam_body() const {
    return {std::cos(sensor_pitch)*std::cos(sensor_yaw),
            std::cos(sensor_pitch)*std::sin(sensor_yaw),-std::sin(sensor_pitch)};
  }
  double stopping_range(double closing_speed) const {
    double v=std::max(0.0,closing_speed);
    return stop_distance+reaction*v+v*v/(2*brake_accel);
  }
  double allowed_speed(double range) const {
    double d=std::max(0.0,range-stop_distance);
    return std::max(0.0,-brake_accel*reaction+
      std::sqrt(brake_accel*brake_accel*reaction*reaction+2*brake_accel*d));
  }
};
enum class RangeKind {Unknown,Hit,Clear,TooClose};
struct Reading {
  RangeKind kind=RangeKind::Unknown;
  double distance=0,received=0;
  Pose pose;
  bool usable() const {return kind==RangeKind::Hit||kind==RangeKind::Clear;}
};
inline Reading decode_range(double value,double msg_min,double msg_max,bool trusted_no_return,
                            const Config& c,Pose p,double receipt) {
  Reading r;r.pose=p;r.received=receipt;
  if(!std::isfinite(msg_min)||!std::isfinite(msg_max)||msg_min<0||msg_max<=msg_min)return r;
  // A short-range sensor must not silently be interpreted as the configured 8 m sensor.
  double max=std::min(msg_max,c.range_max),min=std::max(msg_min,c.range_min);
  if(max<=min)return r;
  if(value==-std::numeric_limits<double>::infinity()) {r.kind=RangeKind::TooClose;return r;}
  if(value==std::numeric_limits<double>::infinity()) {
    if(trusted_no_return){r.kind=RangeKind::Clear;r.distance=max;}return r;
  }
  if(!std::isfinite(value))return r;
  if(value<min){r.kind=RangeKind::TooClose;r.distance=std::max(0.0,value);return r;}
  if(value>msg_max+0.001)return r;
  r.distance=std::min(value,max);
  r.kind=value>=max?RangeKind::Clear:RangeKind::Hit;
  return r;
}
struct RayBin {bool known=false,hit=false;double free=0,time=0;Vec point;};
struct Plan {bool valid=false;Vec end;double yaw=0,length=0,score=-1e30;};
class PolarScan {
  Config c_;
public:
  Vec anchor;
  double started=0;
  bool partial=false;
  double center=0,half_angle=45*rad;
  int accepted=0,rejected_tilt=0,rejected_drift=0,rejected_invalid=0;
  bool in_sector(std::size_t i)const {return !partial||std::abs(wrap(angle(i)-center))<=half_angle-c_.bin_angle/2;}
  std::vector<RayBin> bins;
  explicit PolarScan(Config c):c_(c),bins(static_cast<std::size_t>(std::lround(2*pi/c.bin_angle))){}
  void reset(Vec p,double now,bool sector=false,double yaw=0) {
    anchor=p;started=now;partial=sector;center=yaw;
    accepted=rejected_tilt=rejected_drift=rejected_invalid=0;
    std::fill(bins.begin(),bins.end(),RayBin{});
  }
  double angle(std::size_t i)const{return (static_cast<double>(i)+0.5)*2*pi/bins.size();}
  double coverage()const {
    std::size_t known=0,total=0;
    for(std::size_t i=0;i<bins.size();++i)if(in_sector(i)){++total;if(bins[i].known)++known;}
    return total?static_cast<double>(known)/total:0;
  }
  bool add(const Reading& r) {
    if(!r.usable()||r.received<started){++rejected_invalid;return false;}
    if((r.pose.p-anchor).xy()>c_.scan_drift){++rejected_drift;return false;}
    if(r.pose.q.tilt()>c_.scan_tilt){++rejected_tilt;return false;}
    Vec dir=r.pose.q.rotate(c_.beam_body());
    if(dir.xy()<std::cos(c_.scan_tilt)||std::abs(dir.z)>std::sin(c_.scan_tilt)){++rejected_tilt;return false;}
    Vec origin=r.pose.p+r.pose.q.rotate(c_.sensor_offset);
    Vec rel=origin-anchor,unit=dir*(1/dir.xy());unit.z=0;
    double a=std::atan2(unit.y,unit.x);if(a<0)a+=2*pi;
    auto i=std::min(bins.size()-1,static_cast<std::size_t>(a/(2*pi)*bins.size()));
    const double sideways=std::abs(rel.x*unit.y-rel.y*unit.x);
    const double extent=dot(rel,unit)+r.distance*dir.xy()-sideways-c_.range_uncertainty;
    RayBin& b=bins[i];
    if(!b.known||extent<b.free) {
      b.free=std::max(0.0,extent);b.point=origin+dir*r.distance;b.hit=r.kind==RangeKind::Hit;
    }
    b.known=true;b.time=r.received;++accepted;return true;
  }
  bool fresh_bin(std::size_t i,double now)const {
    return bins[i].known&&now>=bins[i].time&&now-bins[i].time<=c_.map_max_age;
  }
  // Does not change known/coverage. No extrapolation across large gaps or a
  // sector edge. This engineering approximation can miss a thin obstacle.
  std::optional<double> extent_at(std::size_t i,double now)const {
    if(!in_sector(i))return {};
    if(fresh_bin(i,now))return bins[i].free;
    const double step=2*pi/bins.size();
    const auto max_steps=static_cast<std::size_t>(std::floor(c_.max_scan_gap/step+1e-6));
    std::size_t left=0,right=0;
    for(std::size_t k=1;k<=max_steps;++k){auto j=(i+bins.size()-k)%bins.size();
      if(!in_sector(j))break;
      if(fresh_bin(j,now)){left=k;break;}}
    for(std::size_t k=1;k<=max_steps;++k){auto j=(i+k)%bins.size();
      if(!in_sector(j))break;
      if(fresh_bin(j,now)){right=k;break;}}
    if(!left||!right||left+right>max_steps)return {};
    return std::min(bins[(i+bins.size()-left)%bins.size()].free,
                    bins[(i+right)%bins.size()].free);
  }
  bool relaxed_corridor(double yaw,double length,double now)const {
    // Check just the forward route fan, not every bin around the vehicle.
    const double width=c_.body_radius+c_.margin;
    const double reserve=c_.sensor_offset.x+c_.stop_distance+0.05;
    const double check_length=length+reserve;
    const double fan=std::atan2(width,check_length)+c_.angle_uncertainty+c_.bin_angle;
    if(partial&&std::abs(wrap(yaw-center))+fan>half_angle-c_.bin_angle)return false;
    int checked=0;
    for(std::size_t i=0;i<bins.size();++i) {
      const double theta=wrap(angle(i)-yaw);
      if(std::abs(theta)>fan)continue;
      const auto free=extent_at(i,now);
      if(!free)return false;
      const double need=std::min(check_length/std::max(0.01,std::cos(theta)),
          width/std::max(1e-9,std::abs(std::sin(theta))));
      if(*free<need)return false;
      ++checked;
    }
    if(checked==0)return false;
    // Nearby returns to either side/rear also constrain the swept segment,
    // even though missing rear bins do not veto a forward movement.
    const Vec dir=heading(yaw);
    const double clearance=std::max(c_.stop_distance,width)+c_.range_uncertainty;
    for(std::size_t i=0;i<bins.size();++i) {
      const auto& b=bins[i];if(!fresh_bin(i,now)||!b.hit)continue;
      const Vec rel=b.point-anchor;
      const double along=clamp(dot(rel,dir),0.0,length);
      const double separation=(rel-dir*along).xy();
      if(separation<clearance) {
        // After braking/scanning, permit a route directly away from an already
        // close return; never deliberately move closer to it.
        if(rel.xy()>=clearance||dot(rel,dir)>-0.05)return false;
      }
    }
    return true;
  }
  static double capsule_extent(double length,double radius,double theta) {
    const double co=std::cos(theta),si=std::abs(std::sin(theta));

    // We are planning a FORWARD swept corridor from the vehicle's current pose.
    // A ray that points behind the commanded direction must not invalidate the
    // whole path. The current vehicle footprint is already occupied by the UAV
    // itself, so rear/self returns are not evidence that the forward corridor
    // is blocked.
    if(co<=0)return 0.0;

    if(si>1e-9&&radius*co/si<=length)return radius/si;
    return length*co+std::sqrt(std::max(0.0,radius*radius-length*length*si*si));
  }
  bool corridor(double yaw,double length,double now)const {
    if(c_.simulation_relaxed_planner)return relaxed_corridor(yaw,length,now);
    // Reserve braking space so a selected segment does not immediately trigger
    // another stop/scan at its endpoint.
    const double required_extra=std::max(0.0,
      c_.sensor_offset.x+c_.stopping_range(c_.speed)+0.15-
      (c_.body_radius+c_.margin));
    const double extra=required_extra;
    const double checked_length=length+extra;
    const double r=c_.body_radius+c_.margin+
      (checked_length+c_.body_radius+c_.margin)*
      std::sin(c_.angle_uncertainty+c_.bin_angle/2);

    // Sector scans certify only the measured forward fan, not blind side space.
    // Keep the lookahead endpoint footprint inside the fan; never turn into unknown bearings.
    // Near-body side wedges remain unobserved: this is NOT a full capsule certificate.
    if(partial&&(checked_length<=r||std::abs(wrap(yaw-center))+std::asin(std::min(1.0,r/checked_length))>
                 half_angle-c_.bin_angle-c_.angle_uncertainty))return false;
    for(std::size_t i=0;i<bins.size();++i) {
      if(!in_sector(i))continue;
      const double theta=wrap(angle(i)-yaw);
      const double need=capsule_extent(checked_length,r,theta);

      // The 360 scan must still have measured every angular sector.
      if(!bins[i].known||now-bins[i].time>c_.map_max_age)
        return false;

      // This measured ray does not intersect the forward swept corridor. In
      // particular, rear/self returns must not block every candidate path.
      if(need<=1e-6)continue;

      if(bins[i].free<need)return false;
    }
    return true;
  }
  Plan choose(Vec goal,double current_yaw,double previous_yaw,
              const std::deque<Vec>& visits,double now)const {
    Plan best;
    const double goal_distance=(goal-anchor).xy();
    const double goal_yaw=std::atan2(goal.y-anchor.y,goal.x-anchor.x);
    for(std::size_t j=0;j<=bins.size();++j) {
      double yaw=j==bins.size()?goal_yaw:angle(j);
      double max_len=std::min(c_.segment_length,goal_distance);
      for(double len=max_len;len>=std::min(c_.min_segment,max_len)-1e-6;len-=0.25) {
        if(!corridor(yaw,len,now))continue;
        Vec end=anchor+heading(yaw)*len;end.z=goal.z;
        double progress=goal_distance-(goal-end).xy();
        if(partial&&progress<0.20)continue;
        double score=4*progress-0.15*std::abs(wrap(yaw-current_yaw))-
          0.35*std::abs(wrap(yaw-previous_yaw))+0.05*len;
        for(const auto& v:visits) {
          double distance=(end-v).xy();score-=1.5*std::exp(-distance*distance/0.5);
        }
        if(score>best.score)best={true,end,wrap(yaw),len,score};
        break;
      }
    }
    return best;
  }
  bool near_known_obstacle(Vec p,Vec direction,double now)const {
    for(std::size_t i=0;i<bins.size();++i) {
      const auto& b=bins[i];if(!fresh_bin(i,now)||!b.hit)continue;
      Vec rel=b.point-p;
      if(rel.xy()<=c_.stop_distance&&dot(rel,direction)>=-0.05)return true;
    }
    return false;
  }
};

enum class Phase {Idle,Brake,Scan,Sweep,Align,Move,Reached,Blocked,Aborted};
inline std::string name(Phase p) {
  switch(p) {
    case Phase::Idle:return "IDLE";case Phase::Brake:return "BRAKE";
    case Phase::Scan:return "SCAN_360";case Phase::Sweep:return "SCAN_45";case Phase::Align:return "ALIGN";
    case Phase::Move:return "MOVE";case Phase::Reached:return "REACHED";
    case Phase::Blocked:return "BLOCKED";case Phase::Aborted:return "ABORTED";
  }return "UNKNOWN";
}
struct State {Vec p,v;Quat q;};
struct Command {Vec velocity;double yaw=0;Phase phase=Phase::Idle;};
class Controller {
  Config c_;
  Phase phase_=Phase::Idle;
  Vec start_,goal_,hold_,move_start_,last_position_;
  double started_=0,entered_=0,stable_since_=-1,last_yaw_=0,yaw_cmd_=0;
  double scan_rotation_=0,previous_heading_=0,best_goal_distance_=1e30;
  int scans_=0,stagnant_=0;
  bool full_next_=true;
  int sweep_leg_=0;
  double sweep_center_=0;
  Reading reading_;
  Vec previous_velocity_;
  std::deque<Vec> visits_;
  Plan plan_;
  std::string reason_="not started";
  void transition(Phase p,const State& s,double now,const std::string& why) {
    phase_=p;entered_=now;stable_since_=-1;reason_=why;
    if(p==Phase::Brake){hold_=s.p;hold_.z=goal_.z;yaw_cmd_=s.q.yaw();}
  }
  Vec hold_velocity(const State& s)const {
    Vec v=(hold_-s.p)*c_.position_kp-s.v*c_.position_kd;
    v=limit_xy(v,c_.hold_speed);
    v.z=clamp(c_.altitude_kp*(goal_.z-s.p.z)-0.3*s.v.z,-c_.vertical_speed,c_.vertical_speed);
    return v;
  }
  bool stable(bool condition,double now,double duration) {
    if(!condition){stable_since_=-1;return false;}
    if(stable_since_<0)stable_since_=now;
    return now-stable_since_>=duration;
  }
  void select_plan(const State& s,double now) {
    plan_=scan.choose(goal_,s.q.yaw(),previous_heading_,visits_,now);
    if(!plan_.valid) {
      if(scan.partial){full_next_=true;transition(Phase::Brake,s,now,"front fan has no route; expanding to 360");}
      else transition(Phase::Blocked,s,now,"no measured corridor wide enough for footprint");
    } else {
      previous_heading_=plan_.yaw;move_start_=scan.anchor;
      transition(Phase::Align,s,now,"corridor selected; rechecking its forward range");
    }
  }
  void aim(double desired,double dt) {
    yaw_cmd_=wrap(yaw_cmd_+clamp(wrap(desired-yaw_cmd_),-c_.yaw_rate*dt,c_.yaw_rate*dt));
  }
public:
  PolarScan scan;
  explicit Controller(Config c):c_(c),scan(c){c_.validate();}
  Phase phase()const{return phase_;}
  const std::string& reason()const{return reason_;}
  const Plan& plan()const{return plan_;}
  Vec goal()const{return goal_;}
  double rotation()const{return scan_rotation_;}
  int scans()const{return scans_;}
  bool terminal()const{return phase_==Phase::Reached||phase_==Phase::Blocked||phase_==Phase::Aborted;}
  void start(const State& s,Vec goal,double now) {
    if(!s.p.finite()||!s.v.finite()||!s.q.valid()||!goal.finite()||(goal-s.p).xy()>c_.maximum_radius)
      throw std::invalid_argument("invalid state or goal");
    start_=last_position_=s.p;goal_=goal;started_=now;previous_velocity_={};visits_.clear();
    full_next_=true;sweep_leg_=0;scans_=stagnant_=0;best_goal_distance_=(goal-s.p).xy();
    previous_heading_=yaw_cmd_=last_yaw_=s.q.yaw();reading_={};
    transition(Phase::Brake,s,now,"initial stationary scan");
  }
  void abort(const std::string& why) {phase_=Phase::Aborted;reason_=why;previous_velocity_={};}
  void observe(Reading r) {
    reading_=r;
    if(phase_==Phase::Scan||phase_==Phase::Sweep)scan.add(r);
  }
  Command step(const State& s,double now,double dt) {
    Command out;out.phase=phase_;out.yaw=yaw_cmd_;
    if(phase_==Phase::Idle||terminal())return out;
    if(!s.p.finite()||!s.v.finite()||!s.q.valid()||!std::isfinite(now)||!std::isfinite(dt)||dt<=0||dt>0.3)abort("invalid state or control timer stalled");
    else if((s.p-last_position_).norm()>std::max(0.5,3*s.v.norm()*dt))abort("local position jump");
    else if(s.q.tilt()>c_.max_tilt||s.v.xy()>c_.max_observed_speed)abort("measured tilt or speed exceeds limit");
    else if(std::abs(s.p.z-goal_.z)>c_.altitude_tolerance)abort("altitude tracking lost");
    else if((s.p-start_).xy()>c_.maximum_radius||now-started_>c_.mission_timeout)abort("mission distance/time limit");
    else if(now-reading_.received>c_.range_timeout||!reading_.usable())abort("range unknown, invalid, or stale");
    else if(!c_.simulation_relaxed_planner&&c_.emergency_distance>0&&reading_.distance<c_.emergency_distance)
      abort("emergency obstacle clearance");
    last_position_=s.p;
    if(terminal()){out.phase=phase_;return out;}
    Vec v=hold_velocity(s);
    if(phase_==Phase::Brake) {
      if(now-entered_>15)abort("unable to settle after braking");
      if(stable(s.v.xy()<c_.settle_speed&&std::abs(s.v.z)<0.12&&s.q.tilt()<c_.scan_tilt,
                now,c_.settle_s)) {
        if((goal_-s.p).xy()<c_.goal_tolerance)transition(Phase::Reached,s,now,"goal reached");
        else if(++scans_>c_.max_scans)transition(Phase::Blocked,s,now,"scan budget exhausted");
        else {
          hold_=s.p;hold_.z=goal_.z;scan_rotation_=0;last_yaw_=s.q.yaw();
          yaw_cmd_=last_yaw_;sweep_center_=last_yaw_;sweep_leg_=0;
          scan.reset(s.p,now,!full_next_,sweep_center_);
          if(full_next_)transition(Phase::Scan,s,now,"initial/recovery full 360 scan");
          else transition(Phase::Sweep,s,now,"right 45, left 45, return to center");
          full_next_=false;
        }
      }
    } else if(phase_==Phase::Scan) {
      const double delta=wrap(s.q.yaw()-last_yaw_);last_yaw_=s.q.yaw();
      if(std::abs(delta)>std::max(0.12,3*c_.yaw_rate*dt))abort("yaw discontinuity while scanning");
      scan_rotation_+=delta;
      if((s.p-hold_).xy()>c_.scan_drift)abort("scan position drift");
      if(now-entered_>c_.scan_timeout)transition(Phase::Blocked,s,now,"scan incomplete/timeout");
      if(std::abs(wrap(yaw_cmd_-s.q.yaw()))<5*rad&&s.q.tilt()<c_.scan_tilt)
        yaw_cmd_=wrap(yaw_cmd_+c_.yaw_rate*dt);
      if(phase_==Phase::Scan&&scan_rotation_>=2*pi-0.005&&
         (c_.simulation_relaxed_planner||scan.coverage()==1.0)) {
        select_plan(s,now);
      } else if(phase_==Phase::Scan&&scan_rotation_>2*pi+20*rad)transition(Phase::Blocked,s,now,"scan has unobserved angular bins");
    } else if(phase_==Phase::Sweep) {
      const double delta=wrap(s.q.yaw()-last_yaw_);last_yaw_=s.q.yaw();
      scan_rotation_+=std::abs(delta);
      if(std::abs(delta)>std::max(0.12,3*c_.yaw_rate*dt))abort("yaw discontinuity while sweeping");
      if((s.p-hold_).xy()>c_.scan_drift)abort("scan position drift");
      if(now-entered_>c_.scan_timeout)transition(Phase::Blocked,s,now,"sector scan timeout");
      const double offsets[]={-45*rad,45*rad,0};
      const double target=wrap(sweep_center_+offsets[sweep_leg_]);
      if(std::abs(wrap(yaw_cmd_-s.q.yaw()))<5*rad&&s.q.tilt()<c_.scan_tilt)aim(target,dt);
      if(phase_==Phase::Sweep&&stable(std::abs(wrap(target-s.q.yaw()))<0.5*rad&&
          s.q.tilt()<c_.scan_tilt,now,0.2)) {
        if(sweep_leg_<2){++sweep_leg_;stable_since_=-1;}
        else if(c_.simulation_relaxed_planner||scan.coverage()==1.0)select_plan(s,now);
        else {full_next_=true;transition(Phase::Brake,s,now,"missing fan samples; expanding scan");}
      }
    } else if(phase_==Phase::Align) {
      aim(plan_.yaw,dt);
      if(now-entered_>c_.align_timeout){full_next_=true;transition(Phase::Brake,s,now,"alignment/front clearance changed; replan");}
      if(phase_==Phase::Align&&!scan.corridor(plan_.yaw,plan_.length,now))transition(Phase::Brake,s,now,"map expired: refresh scan");
      else if(phase_==Phase::Align&&stable(std::abs(wrap(plan_.yaw-s.q.yaw()))<3*rad&&s.v.xy()<0.12&&
             reading_.distance>c_.stopping_range(c_.speed)+0.15,now,0.6))
        transition(Phase::Move,s,now,"forward segment with live range guard");
    } else if(phase_==Phase::Move) {
      Vec dir=heading(plan_.yaw),normal{-dir.y,dir.x,0};
      const double along=dot(plan_.end-s.p,dir),cross=dot(s.p-move_start_,normal);
      const double closing=std::max(0.0,dot(s.v,dir));
      if(reading_.distance<=c_.stopping_range(closing))transition(Phase::Brake,s,now,"front obstacle entered braking envelope");
      else if(c_.simulation_relaxed_planner&&scan.near_known_obstacle(s.p,dir,now))
        transition(Phase::Brake,s,now,"known side/forward obstacle within stop distance");
      else if(s.q.tilt()>c_.move_tilt||std::abs(wrap(s.q.yaw()-plan_.yaw))>8*rad||std::abs(cross)>0.25)
        transition(Phase::Brake,s,now,"heading/tilt/cross-track requires a fresh scan");
      else if(now-scan.started>c_.map_max_age)transition(Phase::Brake,s,now,"map age limit");
      else if(along<0.12||(goal_-s.p).xy()<c_.goal_tolerance) {
        const double distance=(goal_-s.p).xy();
        if(distance<best_goal_distance_-0.15){best_goal_distance_=distance;stagnant_=0;}else ++stagnant_;
        visits_.push_back(s.p);if(visits_.size()>60)visits_.pop_front();
        if(stagnant_>=c_.max_stagnant_segments)transition(Phase::Blocked,s,now,"repeated segments without goal progress");
        else transition(Phase::Brake,s,now,"segment complete; update surrounding clearance");
      } else {
        const double speed=std::min({c_.speed,c_.allowed_speed(reading_.distance),
          std::sqrt(2*c_.accel*std::max(0.0,along-0.06)),0.8*along});
        v=dir*speed+normal*clamp(-0.6*cross,-0.12,0.12);
        v.z=clamp(c_.altitude_kp*(goal_.z-s.p.z)-0.3*s.v.z,-c_.vertical_speed,c_.vertical_speed);
        yaw_cmd_=plan_.yaw;
      }
      if(phase_!=Phase::Move)v=hold_velocity(s);
    }
    if(terminal())v={};
    // Emergency/normal braking is deliberately not delayed by the acceleration-up ramp.
    if(phase_==Phase::Move) {
      Vec change=v-previous_velocity_;change.z=0;change=limit_xy(change,c_.accel*dt);
      v.x=previous_velocity_.x+change.x;v.y=previous_velocity_.y+change.y;
    }
    v=limit_xy(v,phase_==Phase::Move?c_.speed:c_.hold_speed);
    previous_velocity_=v;out.velocity=v;out.yaw=yaw_cmd_;out.phase=phase_;return out;
  }
};
} // namespace tfluna_nav
