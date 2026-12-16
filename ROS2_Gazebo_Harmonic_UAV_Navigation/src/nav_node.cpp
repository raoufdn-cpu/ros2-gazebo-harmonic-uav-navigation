// SPDX-License-Identifier: Apache-2.0
// ROS 2 Humble / MAVROS 2 / ArduCopter. Flight commands are ROS ENU/FLU.
#include "tfluna_guided_nav/core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_tol.hpp>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <memory>
#include <sstream>
#include <thread>

namespace tn=tfluna_nav;
namespace {
double steady_time(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
volatile std::sig_atomic_t interrupted=0;
void signal_handler(int){interrupted=1;}
enum class Run {Idle,Guided,Arm,Takeoff,Climb,Active,Finished};
}
class Navigator final:public rclcpp::Node {
public:
  Navigator():Node("tfluna_nav") {
    rcl_interfaces::msg::ParameterDescriptor ro;ro.read_only=true;
    auto d=[&](const char* n,double v){return declare_parameter<double>(n,v,ro);};
    auto b=[&](const char* n,bool v){return declare_parameter<bool>(n,v,ro);};
    auto s=[&](const char* n,const std::string& v){return declare_parameter<std::string>(n,v,ro);};
    auto integer=[&](const char* n,int v){return declare_parameter<int>(n,v,ro);};
    prefix_=s("mavros_namespace","/mavros");
    while(!prefix_.empty()&&prefix_.back()=='/')prefix_.pop_back();
    input_=s("input_type","scan");range_topic_=s("range_topic","/lidar/front/scan");
    stamp_mode_=s("timestamp_mode","receipt");
    sensor_delay_=d("sensor_delay_s",0);pose_tolerance_=d("pose_pair_tolerance_s",0.20);
    state_timeout_=d("mavros_state_timeout_s",5.0);
    pose_timeout_=d("pose_timeout_s",2.0);
    vel_timeout_=d("velocity_timeout_s",2.0);
    alt_timeout_=d("altitude_timeout_s",2.5);
    telemetry_grace_=d("telemetry_grace_s",1.0);
    receipt_pose_max_age_=d("receipt_pose_max_age_s",1.0);
    range_abort_timeout_=d("range_abort_timeout_s",6.0);
    allow_inf_=b("gazebo_inf_is_clear",true);
    auto_takeoff_=b("auto_takeoff",true);auto_start_=b("auto_start",false);
    altitude_=d("flight_alt_m",3);goal_frame_=s("goal_frame","body_start");
    goal_x_=d("goal_x_m",10);goal_y_=d("goal_y_m",0);
    goal_lat_=d("goal_lat",0);goal_lon_=d("goal_lon",0);
    c_.simulation_relaxed_planner=b("simulation_relaxed_planner",true);
    c_.max_scan_gap=d("max_scan_gap_deg",8)*tn::rad;
    c_.range_min=d("range_min_m",c_.range_min);c_.range_max=d("range_max_m",c_.range_max);
    c_.sensor_offset={d("sensor_x_m",0.32),d("sensor_y_m",0),d("sensor_z_m",0)};
    c_.sensor_pitch=d("sensor_pitch_deg",0)*tn::rad;c_.sensor_yaw=d("sensor_yaw_deg",0)*tn::rad;
    c_.speed=d("cruise_speed_mps",c_.speed);c_.accel=d("acceleration_mps2",c_.accel);
    c_.brake_accel=d("assumed_braking_mps2",c_.brake_accel);c_.reaction=d("reaction_time_s",c_.reaction);
    c_.stop_distance=d("stop_distance_m",c_.stop_distance);c_.emergency_distance=d("emergency_distance_m",c_.emergency_distance);
    c_.body_radius=d("body_radius_m",c_.body_radius);c_.margin=d("clearance_margin_m",c_.margin);
    c_.range_uncertainty=d("range_uncertainty_m",c_.range_uncertainty);
    c_.yaw_rate=d("scan_yaw_rate_deg_s",15)*tn::rad;c_.bin_angle=d("scan_bin_deg",2)*tn::rad;
    c_.angle_uncertainty=d("angular_uncertainty_deg",2)*tn::rad;
    c_.segment_length=d("segment_length_m",c_.segment_length);c_.min_segment=d("minimum_segment_m",c_.min_segment);
    c_.goal_tolerance=d("goal_tolerance_m",c_.goal_tolerance);c_.scan_drift=d("scan_drift_m",c_.scan_drift);
    c_.scan_timeout=d("scan_timeout_s",c_.scan_timeout);c_.map_max_age=d("map_max_age_s",c_.map_max_age);
    c_.range_timeout=d("range_timeout_s",c_.range_timeout);c_.mission_timeout=d("mission_timeout_s",c_.mission_timeout);
    c_.maximum_radius=d("maximum_radius_m",c_.maximum_radius);
    c_.max_scans=integer("max_scans",c_.max_scans);c_.max_stagnant_segments=integer("max_stagnant_segments",c_.max_stagnant_segments);
    c_.validate();
    if(input_!="scan"&&input_!="range")throw std::invalid_argument("input_type must be scan or range");
    if(input_=="range"&&c_.simulation_relaxed_planner)
      throw std::invalid_argument("simulation_relaxed_planner is for Gazebo scan input; set false for hardware Range input");
    if(input_=="range"&&allow_inf_)throw std::invalid_argument("gazebo_inf_is_clear must be false for hardware Range input");
    if(stamp_mode_!="receipt"&&stamp_mode_!="header")throw std::invalid_argument("timestamp_mode must be receipt or header");
    if((goal_frame_!="body_start"&&goal_frame_!="local_enu"&&goal_frame_!="gps")||
       !std::isfinite(goal_x_)||!std::isfinite(goal_y_)||!std::isfinite(altitude_)||altitude_<0.3||altitude_>30||
       !std::isfinite(sensor_delay_)||sensor_delay_<0||sensor_delay_>0.3||
       !std::isfinite(pose_tolerance_)||pose_tolerance_<=0||pose_tolerance_>0.2||
       !std::isfinite(state_timeout_)||state_timeout_<1.0||state_timeout_>30.0||
       !std::isfinite(pose_timeout_)||pose_timeout_<0.5||pose_timeout_>10.0||
       !std::isfinite(vel_timeout_)||vel_timeout_<0.5||vel_timeout_>10.0||
       !std::isfinite(alt_timeout_)||alt_timeout_<0.5||alt_timeout_>10.0||
       !std::isfinite(telemetry_grace_)||telemetry_grace_<0||telemetry_grace_>5.0||
       !std::isfinite(receipt_pose_max_age_)||receipt_pose_max_age_<0.2||receipt_pose_max_age_>2.0||
       !std::isfinite(range_abort_timeout_)||range_abort_timeout_<=c_.range_timeout||range_abort_timeout_>30.0)
      throw std::invalid_argument("invalid goal, altitude (0.3..30 m), time alignment, telemetry timeout, or range grace parameters");
    if(goal_frame_=="gps"&&(!std::isfinite(goal_lat_)||!std::isfinite(goal_lon_)||
       std::abs(goal_lat_)>89.9||std::abs(goal_lon_)>180||(goal_lat_==0&&goal_lon_==0)))
      throw std::invalid_argument("set a valid GPS goal");
    auto telemetry=rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    auto commands=rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    state_sub_=create_subscription<mavros_msgs::msg::State>(prefix_+"/state",telemetry,
      [this](mavros_msgs::msg::State::ConstSharedPtr m){fcu_=*m;state_t_=steady_time();});
    landed_sub_=create_subscription<mavros_msgs::msg::ExtendedState>(prefix_+"/extended_state",telemetry,
      [this](mavros_msgs::msg::ExtendedState::ConstSharedPtr m){landed_=m->landed_state;landed_t_=steady_time();});
    pose_sub_=create_subscription<geometry_msgs::msg::PoseStamped>(prefix_+"/local_position/pose",telemetry,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
        const auto &p=m->pose.position;const auto &q=m->pose.orientation;
        tn::Pose pose;pose.p={p.x,p.y,p.z};pose.q={q.x,q.y,q.z,q.w};
        if(!pose.p.finite()||!pose.q.normalize())return;
        double receipt=steady_time();pose.t=stamp_mode_=="header"?rclcpp::Time(m->header.stamp).seconds():receipt;
        if(pose.t<=0)return;
        if(pose_t_>0&&(pose.p-state_.p).norm()>std::max(0.75,3*state_.v.norm()*(receipt-pose_t_))) {
          stop("local position reset/jump");history_.clear();
        }
        if(!history_.push(pose))return;
        state_.p=pose.p;state_.q=pose.q;pose_t_=receipt;
        if(!m->header.frame_id.empty())world_frame_=m->header.frame_id;
      });
    vel_sub_=create_subscription<geometry_msgs::msg::TwistStamped>(prefix_+"/local_position/velocity_local",telemetry,
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m){const auto& v=m->twist.linear;
        tn::Vec value{v.x,v.y,v.z};if(value.finite()){state_.v=value;vel_t_=steady_time();}});
    alt_sub_=create_subscription<std_msgs::msg::Float64>(prefix_+"/global_position/rel_alt",telemetry,
      [this](std_msgs::msg::Float64::ConstSharedPtr m){if(std::isfinite(m->data)){rel_alt_=m->data;alt_t_=steady_time();}});
    gps_sub_=create_subscription<sensor_msgs::msg::NavSatFix>(prefix_+"/global_position/global",telemetry,
      [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m){
        if(m->status.status>=0&&std::isfinite(m->latitude)&&std::isfinite(m->longitude)&&std::abs(m->latitude)<89.9) {
          latitude_=m->latitude;longitude_=m->longitude;gps_t_=steady_time();}
      });
    if(input_=="scan")scan_sub_=create_subscription<sensor_msgs::msg::LaserScan>(range_topic_,telemetry,
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m){
        if(m->ranges.empty()||m->ranges.size()>9||!std::isfinite(m->angle_min)||!std::isfinite(m->angle_max)||
           std::abs(m->angle_min)>1.1*tn::rad||std::abs(m->angle_max)>1.1*tn::rad){bad_range("expected a narrow forward scan, at most 9 samples");return;}
        // Collapse the narrow multi-ray scan to one conservative forward range.
        // Gazebo can occasionally produce NaN on one edge ray while the other
        // rays are valid.  Do not let one NaN poison the whole 3-ray scan.
        // We still take the minimum of every non-NaN ray, so a real close hit
        // remains conservative.  The sample is invalid only when ALL rays are NaN.
        double value=std::numeric_limits<double>::infinity();
        bool have_non_nan=false;
        for(float v:m->ranges){
          if(std::isnan(v))continue;
          have_non_nan=true;
          value=std::min(value,static_cast<double>(v));
        }
        if(!have_non_nan){
          range_error_="all LaserScan rays are NaN; waiting for next scan";
          return;
        }
        receive_range(value,m->range_min,m->range_max,m->header.stamp,m->header.frame_id);
      });
    else range_sub_=create_subscription<sensor_msgs::msg::Range>(range_topic_,telemetry,
      [this](sensor_msgs::msg::Range::ConstSharedPtr m){
        receive_range(m->range,m->min_range,m->max_range,m->header.stamp,m->header.frame_id);});
    target_pub_=create_publisher<mavros_msgs::msg::PositionTarget>(prefix_+"/setpoint_raw/local",commands);
    status_pub_=create_publisher<std_msgs::msg::String>("~/status",10);
    scalar_pub_=create_publisher<sensor_msgs::msg::Range>("~/range",telemetry);
    markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("~/markers",10);
    mode_=create_client<mavros_msgs::srv::SetMode>(prefix_+"/set_mode");
    arm_=create_client<mavros_msgs::srv::CommandBool>(prefix_+"/cmd/arming");
    takeoff_=create_client<mavros_msgs::srv::CommandTOL>(prefix_+"/cmd/takeoff");
    start_srv_=create_service<std_srvs::srv::Trigger>("~/start",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> r){
        r->success=begin();r->message=r->success?"Start accepted; observe /tfluna_nav/status":reason_;});
    abort_srv_=create_service<std_srvs::srv::Trigger>("~/abort",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> r){
        stop("operator abort");r->success=true;r->message="Stopped; holding position/altitude while GUIDED";});
    last_tick_=steady_time();timer_=create_wall_timer(std::chrono::milliseconds(50),[this](){tick();});
    RCLCPP_INFO(get_logger(),"TF-Luna navigation ready. Call /tfluna_nav/start. Goal frame=%s, altitude=%.1f m above HOME",goal_frame_.c_str(),altitude_);
    if(stamp_mode_=="receipt")RCLCPP_WARN(get_logger(),"Receipt-time pose pairing selected: supports mixed Gazebo/MAVROS clocks, but does NOT synchronize capture timestamps. Use header mode only after clock alignment.");
    if(allow_inf_)RCLCPP_WARN(get_logger(),"Gazebo profile: +inf means no hit up to the simulated range limit. Do not use this interpretation for TF-Luna hardware.");
    if(c_.simulation_relaxed_planner)RCLCPP_WARN(get_logger(),
      "Simulation route planner: scan coverage is diagnostic; bounded gap %.1f deg, stop distance %.2f m, segments %.1f m",
      c_.max_scan_gap/tn::rad,c_.stop_distance,c_.segment_length);
    RCLCPP_WARN(get_logger(),
      "Effective sensor handling: receipt_pose_max_age=%.2fs, range motion-pause=%.2fs, hard range abort=%.2fs, emergency hard-abort=%s",
      receipt_pose_max_age_,c_.range_timeout,range_abort_timeout_,
      (c_.simulation_relaxed_planner||c_.emergency_distance<=0)?"OFF":"ON");
  }
  void stop(const std::string& why) {
    reason_=why;if(controller_)controller_->abort(why);
    bool owned=run_!=Run::Idle&&run_!=Run::Finished;
    run_=Run::Finished;auto_start_=false;
    if(owned){finish_at_=steady_time();RCLCPP_ERROR(get_logger(),"STOP: %s",why.c_str());}
  }
private:
  bool fresh(double t,double timeout,double now)const{return t>0&&now-t>=0&&now-t<timeout;}
  bool telemetry_ok(double t)const {
    return fcu_.connected&&fresh(state_t_,state_timeout_,t)&&fresh(pose_t_,pose_timeout_,t)&&
      fresh(vel_t_,vel_timeout_,t)&&fresh(alt_t_,alt_timeout_,t);
  }
  std::string telemetry_status(double t)const {
    std::ostringstream s;s<<std::fixed<<std::setprecision(2);
    if(!fcu_.connected)return "FCU disconnected";
    if(!fresh(state_t_,state_timeout_,t)){s<<"state age="<<(state_t_>0?t-state_t_:-1)<<"s";return s.str();}
    if(!fresh(pose_t_,pose_timeout_,t)){s<<"pose age="<<(pose_t_>0?t-pose_t_:-1)<<"s";return s.str();}
    if(!fresh(vel_t_,vel_timeout_,t)){s<<"velocity age="<<(vel_t_>0?t-vel_t_:-1)<<"s";return s.str();}
    if(!fresh(alt_t_,alt_timeout_,t)){s<<"altitude age="<<(alt_t_>0?t-alt_t_:-1)<<"s";return s.str();}
    return "ok";
  }
  void bad_range(const std::string& why) {
    last_reading_={};last_reading_.received=steady_time();range_error_=why;
    if(controller_)controller_->observe(last_reading_);
  }
  void receive_range(double value,double min,double max,const builtin_interfaces::msg::Time& stamp,const std::string& frame) {
    const double receipt=steady_time(),header=rclcpp::Time(stamp).seconds();
    if(header<=0||header<=last_range_header_) {
      if(header<last_range_header_-0.1)stop("range clock went backwards; restart simulation and node");
      return;
    }
    last_range_header_=header;
    const double pair_time=stamp_mode_=="header"?header:receipt-sensor_delay_;
    // Header mode needs tight timestamp matching. Receipt mode is deliberately
    // approximate because Gazebo and MAVROS may use different clocks; use a
    // wider bounded host-arrival window so two low-rate topics do not have to
    // land within the same 200 ms slice to produce a valid scan sample.
    const double pair_tolerance=stamp_mode_=="header"?pose_tolerance_:receipt_pose_max_age_;
    auto p=history_.at(pair_time,pair_tolerance);
    if(!p) {
      range_error_="temporary pose/range timing mismatch; waiting for a recent pose";
      return;
    }
    auto decoded=tn::decode_range(value,min,max,allow_inf_,c_,*p,receipt);
    if(decoded.kind==tn::RangeKind::TooClose) {
      // Treat a below-minimum return as a very close obstacle, not as sensor loss.
      // This lets the scan/planner mark the direction blocked without aborting.
      decoded.kind=tn::RangeKind::Hit;
      decoded.distance=c_.range_min;
    } else if(!decoded.usable()) {
      // Ignore isolated NaN/invalid samples. Keep the last VALID reading.
      // A real prolonged sensor loss is still caught by range_timeout_s.
      range_error_="invalid range sample ignored; waiting for next valid sample";
      return;
    }
    last_reading_=decoded;
    range_error_="ok";
    if(controller_)controller_->observe(last_reading_);
    sensor_msgs::msg::Range r;r.header.stamp=stamp;r.header.frame_id=frame;
    r.radiation_type=sensor_msgs::msg::Range::INFRARED;r.field_of_view=2*tn::rad;
    r.min_range=c_.range_min;r.max_range=std::min(max,c_.range_max);
    r.range=last_reading_.usable()?static_cast<float>(last_reading_.distance):std::numeric_limits<float>::quiet_NaN();
    scalar_pub_->publish(r);
  }
  bool competing_controller() {
    for(const std::string topic:{"/setpoint_raw/local","/setpoint_raw/global","/setpoint_raw/attitude",
        "/setpoint_velocity/cmd_vel","/setpoint_velocity/cmd_vel_unstamped","/setpoint_position/local",
        "/setpoint_position/global","/rc/override"}) {
      auto infos=get_publishers_info_by_topic(prefix_+topic);
      for(const auto& info:infos)if(info.node_name()!=get_name()||info.node_namespace()!=get_namespace()) {
        reason_="another command publisher: "+prefix_+topic+" ("+info.node_name()+")";return true;}
      if(topic=="/setpoint_raw/local"&&infos.size()>1){reason_="duplicate controller node";return true;}
    }return false;
  }
  bool begin() {
    const double t=steady_time();
    if(run_!=Run::Idle){reason_="mission already requested/finished; restart node for another mission";return false;}
    if(!telemetry_ok(t)){reason_="telemetry not ready: "+telemetry_status(t);return false;}
    if(!fresh(last_reading_.received,c_.range_timeout,t)||!last_reading_.usable()) {
      reason_="range not ready: "+range_error_;return false;}
    if(target_pub_->get_subscription_count()==0){reason_="MAVROS setpoint_raw subscriber missing";return false;}
    if(competing_controller())return false;
    if(state_.v.xy()>0.15||std::abs(state_.v.z)>0.15){reason_="start requires stationary ground/hover";return false;}
    if(auto_takeoff_) {
      if(fcu_.armed||!fresh(landed_t_,3,t)||landed_!=mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) {
        reason_="auto_takeoff requires disarmed, confirmed on-ground vehicle; use auto_takeoff=false for existing hover";return false;}
    } else if(!fcu_.armed||fcu_.mode!="GUIDED"||std::abs(rel_alt_-altitude_)>0.4) {
      reason_="manual start requires armed GUIDED hover at flight_alt_m";return false;
    }
    const double home_z=state_.p.z-rel_alt_;goal_={goal_x_,goal_y_,home_z+altitude_};
    if(goal_frame_=="body_start") {
      auto forward=tn::heading(state_.q.yaw()),left=tn::Vec{-forward.y,forward.x,0};
      goal_=state_.p+forward*goal_x_+left*goal_y_;goal_.z=home_z+altitude_;
    } else if(goal_frame_=="gps") {
      if(!fresh(gps_t_,1,t)){reason_="GPS fix missing/stale";return false;}
      constexpr double earth=6378137.0;
      goal_.x=state_.p.x+earth*tn::wrap((goal_lon_-longitude_)*tn::rad)*std::cos(latitude_*tn::rad);
      goal_.y=state_.p.y+earth*(goal_lat_-latitude_)*tn::rad;
    }
    if((goal_-state_.p).xy()>c_.maximum_radius){reason_="goal exceeds maximum_radius_m";return false;}
    goal_latched_=true;
    initial_position_=state_.p;stage_t_=t;last_request_=0;
    run_=auto_takeoff_?Run::Guided:Run::Active;reason_="mission requested";
    if(!auto_takeoff_)start_controller(t);
    RCLCPP_INFO(get_logger(),"START goal ENU=(%.2f,%.2f,%.2f), requested height %.1f m HOME",goal_.x,goal_.y,goal_.z,altitude_);
    return true;
  }
  void start_controller(double t) {
    controller_=std::make_unique<tn::Controller>(c_);controller_->start(state_,goal_,t);
    controller_->observe(last_reading_);run_=Run::Active;
  }
  void request_mode(const std::string& name) {
    const double t=steady_time();if(mode_pending_||!mode_->service_is_ready()||t-last_mode_request_<1)return;
    auto req=std::make_shared<mavros_msgs::srv::SetMode::Request>();req->custom_mode=name;
    mode_pending_=true;mode_request_t_=last_mode_request_=t;
    auto f=mode_->async_send_request(req,[this,name](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture result){
      mode_pending_=false;
      if(!result.get()->mode_sent)RCLCPP_WARN(get_logger(),"FCU did not accept mode request %s",name.c_str());
    });mode_request_id_=f.request_id;
  }
  void request_arm() {
    double t=steady_time();if(arm_pending_||!arm_->service_is_ready()||t-last_request_<2)return;
    auto req=std::make_shared<mavros_msgs::srv::CommandBool::Request>();req->value=true;
    arm_pending_=true;arm_request_t_=last_request_=t;
    auto f=arm_->async_send_request(req,[this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture result){
      arm_pending_=false;if(!result.get()->success)stop("arming rejected; inspect ArduPilot pre-arm messages");
    });arm_request_id_=f.request_id;
  }
  void request_takeoff() {
    if(takeoff_sent_||!takeoff_->service_is_ready())return;
    auto req=std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    req->altitude=altitude_;req->latitude=0;req->longitude=0;
    req->yaw=std::numeric_limits<float>::quiet_NaN();req->min_pitch=0;
    takeoff_sent_=takeoff_pending_=true;takeoff_request_t_=steady_time();
    auto f=takeoff_->async_send_request(req,[this](rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture result){
      takeoff_pending_=false;if(!result.get()->success)stop("takeoff rejected by ArduPilot");
    });takeoff_request_id_=f.request_id;
  }
  void clear_expired_requests(double t) {
    if(mode_pending_&&t-mode_request_t_>2){mode_->remove_pending_request(mode_request_id_);mode_pending_=false;}
    if(arm_pending_&&t-arm_request_t_>3){arm_->remove_pending_request(arm_request_id_);arm_pending_=false;stop("arming acknowledgment timeout");}
    if(takeoff_pending_&&t-takeoff_request_t_>5){takeoff_->remove_pending_request(takeoff_request_id_);takeoff_pending_=false;stop("takeoff acknowledgment timeout");}
  }
  void publish_command(tn::Vec velocity,double yaw) {
    mavros_msgs::msg::PositionTarget m;m.header.stamp=now();m.header.frame_id=world_frame_;
    m.coordinate_frame=mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
    // Despite FRAME_LOCAL_NED, MAVROS ROS-side fields MUST be ENU. Its plugin transforms once.
    m.type_mask=mavros_msgs::msg::PositionTarget::IGNORE_PX|mavros_msgs::msg::PositionTarget::IGNORE_PY|
      mavros_msgs::msg::PositionTarget::IGNORE_PZ|mavros_msgs::msg::PositionTarget::IGNORE_AFX|
      mavros_msgs::msg::PositionTarget::IGNORE_AFY|mavros_msgs::msg::PositionTarget::IGNORE_AFZ|
      mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
    m.velocity.x=velocity.x;m.velocity.y=velocity.y;m.velocity.z=velocity.z;m.yaw=yaw;
    target_pub_->publish(m);
  }
  void report(double t) {
    if(t-last_report_<1)return;
    last_report_=t;
    std::ostringstream s;s<<std::fixed<<std::setprecision(2);
    s<<(controller_?tn::name(controller_->phase()):run_name())<<" | range=";
    if(last_reading_.usable())s<<last_reading_.distance;else s<<"UNKNOWN";
    s<<" m | alt="<<rel_alt_<<" | v="<<state_.v.xy();
    if(goal_latched_)s<<" | goal="<<(goal_-state_.p).xy();
    else s<<" | target=("<<goal_x_<<","<<goal_y_<<") "<<goal_frame_<<" pending START";
    if(last_reading_.received>0)s<<" | range_age="<<t-last_reading_.received;
    s<<" | range_status="<<range_error_;
    if(controller_){const auto& scan=controller_->scan;
      s<<" | turn="<<controller_->rotation()/tn::rad<<" deg | scan="<<100*scan.coverage()
       <<"% | accepted="<<scan.accepted<<" rejected_tilt="<<scan.rejected_tilt
       <<" rejected_drift="<<scan.rejected_drift<<" | "<<controller_->reason();}
    else s<<" | "<<reason_;
    std_msgs::msg::String m;m.data=s.str();status_pub_->publish(m);RCLCPP_INFO(get_logger(),"%s",m.data.c_str());
    publish_markers();
  }
  std::string run_name()const {
    switch(run_){case Run::Idle:return "READY";case Run::Guided:return "REQUEST_GUIDED";case Run::Arm:return "ARMING";
      case Run::Takeoff:return "TAKEOFF_REQUEST";case Run::Climb:return "CLIMB";case Run::Active:return "ACTIVE";case Run::Finished:return "FINISHED";}return "UNKNOWN";
  }
  void publish_markers() {
    if(!controller_)return;
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker hits;hits.header.frame_id=world_frame_;hits.header.stamp=now();
    hits.ns="tfluna";hits.id=0;hits.type=visualization_msgs::msg::Marker::SPHERE_LIST;
    hits.action=visualization_msgs::msg::Marker::ADD;hits.pose.orientation.w=1;
    hits.scale.x=hits.scale.y=hits.scale.z=0.10;hits.color.r=1;hits.color.a=1;
    for(const auto& bin:controller_->scan.bins)if(bin.known&&bin.hit){geometry_msgs::msg::Point p;p.x=bin.point.x;p.y=bin.point.y;p.z=bin.point.z;hits.points.push_back(p);}
    array.markers.push_back(hits);
    auto line=hits;line.id=1;line.type=visualization_msgs::msg::Marker::LINE_STRIP;line.scale.x=0.04;
    line.color.r=0;line.color.g=1;line.points.clear();
    if(controller_->plan().valid)for(auto v:{controller_->scan.anchor,controller_->plan().end}) {
      geometry_msgs::msg::Point p;p.x=v.x;p.y=v.y;p.z=goal_.z;line.points.push_back(p);}
    array.markers.push_back(line);markers_pub_->publish(array);
  }
  void tick() {
    double t=steady_time(),dt=t-last_tick_;last_tick_=t;clear_expired_requests(t);
    if(auto_start_&&run_==Run::Idle&&begin())auto_start_=false;
    if(run_==Run::Finished) {
      // Gazebo/debug behaviour: if we still own GUIDED, actively hold altitude
      // and zero horizontal velocity.  This is more robust than sending vz=0
      // at very low hover altitudes.  If the operator/FCU changes mode externally,
      // we stop publishing immediately and do not fight that mode.
      if(goal_latched_&&fcu_.armed&&fcu_.mode=="GUIDED"&&telemetry_ok(t)) {
        tn::Vec hold{};
        hold.z=tn::clamp(1.0*(goal_.z-state_.p.z)-0.3*state_.v.z,-0.25,0.25);
        publish_command(hold,state_.q.yaw());
      }
      report(t);return;
    }
    if(run_==Run::Idle){report(t);return;}
    if(!telemetry_ok(t)) {
      if(telemetry_bad_since_<0)telemetry_bad_since_=t;
      reason_="temporary MAVROS telemetry gap: "+telemetry_status(t);
      if(t-telemetry_bad_since_<telemetry_grace_) {
        // In Gazebo, brief MAVROS scheduling gaps should pause motion rather than
        // destroy the mission.  Command zero velocity only when we already own
        // an armed GUIDED hover; never interfere with NAV_TAKEOFF.
        if(run_==Run::Active&&fcu_.armed&&fcu_.mode=="GUIDED")publish_command({},state_.q.yaw());
        report(t);return;
      }
      stop("MAVROS telemetry stale/disconnected: "+telemetry_status(t));return;
    }
    telemetry_bad_since_=-1;
    if(dt>0.3){stop("control loop stalled");return;}
    if(!fresh(last_reading_.received,c_.range_timeout,t)) {
      const double age=last_reading_.received>0?t-last_reading_.received:1e9;
      if(range_bad_since_<0)range_bad_since_=t;
      reason_="waiting for fresh LiDAR; motion paused: "+range_error_;
      // Do not keep flying on stale obstacle data. In active GUIDED flight,
      // freeze horizontal motion/yaw and hold altitude while the sensor/pose
      // pairing catches up. Only abort if the outage is genuinely persistent.
      if(age<range_abort_timeout_) {
        if(run_==Run::Active&&fcu_.armed&&fcu_.mode=="GUIDED") {
          tn::Vec hold{};
          hold.z=tn::clamp(1.0*(goal_.z-state_.p.z)-0.3*state_.v.z,-0.25,0.25);
          publish_command(hold,state_.q.yaw());
        }
        report(t);return;
      }
      stop("range unavailable for "+std::to_string(age)+" s: "+range_error_);return;
    }
    range_bad_since_=-1;
    if(t-last_conflict_check_>1){last_conflict_check_=t;if(competing_controller()){stop(reason_);return;}}
    if(run_!=Run::Guided&&fcu_.mode!="GUIDED"){stop("flight mode changed externally; relinquishing control");return;}
    if(run_==Run::Guided) {
      if(fcu_.mode=="GUIDED"){run_=Run::Arm;stage_t_=t;}
      else {request_mode("GUIDED");if(t-stage_t_>10)stop("GUIDED mode timeout");}
    } else if(run_==Run::Arm) {
      if(fcu_.armed){run_=Run::Takeoff;stage_t_=t;}
      else {request_arm();if(t-stage_t_>15)stop("arming timeout");}
    } else if(run_==Run::Takeoff) {
      request_takeoff();if(takeoff_sent_){run_=Run::Climb;stage_t_=t;}
      else if(t-stage_t_>5)stop("takeoff service unavailable");
    } else if(run_==Run::Climb) {
      if(!fcu_.armed){stop("disarmed during takeoff");return;}
      if((state_.p-initial_position_).xy()>0.8){stop("lateral drift during takeoff");return;}
      if(t-stage_t_>65){stop("takeoff altitude timeout");return;}
      if(std::abs(rel_alt_-altitude_)<0.25&&state_.v.xy()<0.15&&std::abs(state_.v.z)<0.15) {
        if(hover_since_<0)hover_since_=t;
        if(t-hover_since_>1.0&&last_reading_.usable()&&fresh(last_reading_.received,c_.range_timeout,t))start_controller(t);
      } else hover_since_=-1;
      // Do not stream setpoints during NAV_TAKEOFF: that would change the GUIDED submode.
    } else if(run_==Run::Active) {
      if(!fcu_.armed){stop("vehicle disarmed");return;}
      auto cmd=controller_->step(state_,t,dt);
      publish_command(cmd.velocity,cmd.yaw);
      if(controller_->terminal()){
        reason_=controller_->reason();run_=Run::Finished;finish_at_=t;
        RCLCPP_WARN(get_logger(),"%s: %s",tn::name(controller_->phase()).c_str(),reason_.c_str());
      }
    }
    report(t);
  }
  tn::Config c_;tn::State state_;tn::PoseHistory history_;tn::Reading last_reading_;
  std::unique_ptr<tn::Controller> controller_;
  mavros_msgs::msg::State fcu_;uint8_t landed_=0;
  Run run_=Run::Idle;tn::Vec goal_,initial_position_;
  std::string prefix_,input_,range_topic_,stamp_mode_,goal_frame_,world_frame_="map",reason_="waiting for start",range_error_="no data";
  double altitude_=3,goal_x_=10,goal_y_=0,goal_lat_=0,goal_lon_=0,sensor_delay_=0,pose_tolerance_=0.12;
  double state_timeout_=5.0,pose_timeout_=2.0,vel_timeout_=2.0,alt_timeout_=2.5,telemetry_grace_=1.0;
  double receipt_pose_max_age_=1.0,range_abort_timeout_=6.0;
  bool allow_inf_=true,auto_takeoff_=true,auto_start_=false,goal_latched_=false;
  double pose_t_=0,vel_t_=0,state_t_=0,alt_t_=0,gps_t_=0,landed_t_=0,rel_alt_=0,latitude_=0,longitude_=0;
  double last_range_header_=0,last_tick_=0,last_report_=0,last_conflict_check_=0,stage_t_=0,hover_since_=-1,finish_at_=0;
  double telemetry_bad_since_=-1,range_bad_since_=-1;
  double last_request_=0,last_mode_request_=0,mode_request_t_=0,arm_request_t_=0,takeoff_request_t_=0;
  bool mode_pending_=false,arm_pending_=false,takeoff_pending_=false,takeoff_sent_=false;
  int64_t mode_request_id_=0,arm_request_id_=0,takeoff_request_id_=0;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr landed_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr alt_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr scalar_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_;
  rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr takeoff_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_,abort_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions{},rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,signal_handler);std::signal(SIGTERM,signal_handler);
  try {
    auto node=std::make_shared<Navigator>();rclcpp::executors::SingleThreadedExecutor exec;exec.add_node(node);
    while(rclcpp::ok()&&!interrupted){exec.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    node->stop("process shutdown");const auto end=steady_time()+2;
    while(rclcpp::ok()&&steady_time()<end){exec.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  } catch(const std::exception& e){RCLCPP_ERROR(rclcpp::get_logger("tfluna_nav"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
