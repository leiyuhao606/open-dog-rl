#pragma once
#include "pads.hpp"
#include "motor_session.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <cmath>
#include <cstdio>
#include <limits>

inline void session_report(const d1::MotorSession& motors, bool confirmed, const d1::CanOutput& tx) {
  std::fprintf(stderr,"enable_frames=%u motion_frames=%llu disable_frames=%u disabled_mask=0x%03x confirmed=%d\n",
    motors.enables,(unsigned long long)tx.sent(),motors.disables,motors.disabled(),int(confirmed));
}

struct NavCommand {
  static constexpr auto timeout=500ms;
  std::array<float,3> vel{0,0,0};
  Clock::time_point last_valid{};
  bool active=false,enabled=false,invalid_logged=false;
  static bool finite_float(double v){
    return std::isfinite(v)&&std::abs(v)<=double(std::numeric_limits<float>::max());
  }
  void reset(){
    vel={0,0,0};last_valid={};active=false;invalid_logged=false;
  }
  template <typename Sub>
  V update(Sub& nav,bool want_nav,Clock::time_point now){
    const bool accept=enabled&&want_nav;
    enabled=want_nav;
    rclcpp::MessageInfo info;
    geometry_msgs::msg::Twist latest{},sample_msg{};
    bool got=false;
    for(int i=0;i<16&&nav.take(sample_msg,info);++i){latest=sample_msg;got=true;}
    if(!accept){reset();return {0,0,0};}
    if(got){
      if(finite_float(latest.linear.x)&&finite_float(latest.linear.y)&&finite_float(latest.angular.z)){
        vel={float(latest.linear.x),float(latest.linear.y),float(latest.angular.z)};
        last_valid=now;active=true;invalid_logged=false;
      }else{
        vel={0,0,0};last_valid={};active=false;
        if(!invalid_logged){std::fprintf(stderr,"cmd_vel=invalid zeroing\n");invalid_logged=true;}
      }
    }
    if(active&&now-last_valid>=timeout){
      vel={0,0,0};last_valid={};active=false;
      std::fprintf(stderr,"cmd_vel=timeout zeroing\n");
    }
    return {vel[0],vel[1],vel[2]};
  }
};

// One real D1 session. No scripted events, test trajectory or time-based transitions.
inline void live_session(D1& ctl, rclcpp::Subscription<geometry_msgs::msg::Twist>& nav){
  auto board=connect_board();
  auto& s=ctl.sample;
  require(board->watchdog_checked(),"motor watchdog mismatch");
  board->bind_output(ctl.tx);
  ctl.managed=true;
  d1::MotorSession motors(ctl.tx,s,d1::MotorSession::Use::Ground);
  auto until=Clock::now()+2s;
  while(!board->sample(s)){
    require(Clock::now()<until,"IMU not ready");
    std::this_thread::sleep_for(2ms);
  }
  motors.preflight();
  pads::List list;
  pads::scan(list);
  std::fprintf(stderr,"WAIT_A disabled=12/12 imu=ok pads=%zu\n",list.size());
  std::unique_ptr<pads::Pad> pad;
  auto scan=Clock::now();
  while(rclcpp::ok()&&!pad){
    if(Clock::now()>=scan){
      pads::scan(list);scan=Clock::now()+500ms;
    }
    for(auto& candidate:list){
      if(!candidate||!candidate->connected())continue;
      G key;
      try{key=candidate->read_key();}
      catch(const std::runtime_error&){candidate.reset();scan=Clock::now();break;}
      if(key==G::A&&ioctl(candidate->fd,EVIOCGRAB,1)==0){pad=std::move(candidate);break;}
    }
    list.erase(std::remove(list.begin(),list.end(),nullptr),list.end());
    board->refresh_imu(s);
    if(!pad)std::this_thread::sleep_for(8ms);
  }
  if(!pad||!rclcpp::ok())return;
  list.clear();
  require(board->sample(s),"lost IMU");
  motors.preflight();
  auto online=[&](){return rclcpp::ok()&&pad->connected();};
  NavCommand nav_cmd;
  auto previous=ctl.mode();
  try{
    motors.start(online);
    std::fprintf(stderr,"ENABLED mask=0x%03x owner=%s\n",motors.enabled(),pad->path.c_str());
    auto next=Clock::now();
    double peak_batch_ms=0;
    unsigned long long late_batches=0;
    for(int tick=0;;tick++){
      if(tick)std::this_thread::sleep_until(next);
      next+=5ms;
      if(next<Clock::now())next=Clock::now()+5ms;
      require(online(),"operator device gone or shutdown");
      require(board->refresh_imu(s),"lost IMU");
      auto key=tick?pad->read_key():G::A;
      if(key==G::LB_X)ctl.fsm.RequestStateChange("RLFSMStatePassive");
      auto cmd=pad->commands();
      const bool want_nav=ctl.control.navigation_mode!=(key==G::X);
      const bool nav_changed=nav_cmd.enabled!=want_nav;
      const auto nav_vel=nav_cmd.update(nav,want_nav,Clock::now());
      if(want_nav)cmd=nav_vel;
      if(nav_changed)std::fprintf(stderr,"navigation=%d\n",int(want_nav));
      ctl.step(tick,key,cmd,false);
      motors.exchange(ctl.commanded,online);
      peak_batch_ms=std::max(peak_batch_ms,s.motor_age_ms);
      if(s.motor_age_ms>5.0)++late_batches;
      const auto state=ctl.mode();
      if(state!=previous||tick%200==0){
        std::fprintf(stderr,"state=%s key=%d steps=%zu x=%.3f y=%.3f yaw=%.3f motor_ms=%.3f peak_batch_ms=%.3f late_batches=%llu\n",
          state.c_str(),int(key),ctl.times.size(),ctl.obs.commands[0],ctl.obs.commands[1],ctl.obs.commands[2],
          s.motor_age_ms,peak_batch_ms,late_batches);
      }
      if(previous!="RLFSMStatePassive"&&state=="RLFSMStatePassive")break;
      if(key==G::LB_X)break;
      previous=state;
    }
  }catch(...){
    const bool off=motors.stop();session_report(motors,off,ctl.tx);
    throw;
  }
  const bool off=motors.stop();session_report(motors,off,ctl.tx);
  require(off,"disable unconfirmed");
}
inline int live_control(){
  auto node=rclcpp::Node::make_shared("d1_live_pad");
  auto nav=node->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel",rclcpp::QoS(1),[](geometry_msgs::msg::Twist::ConstSharedPtr){});
  while(rclcpp::ok()){
    D1 ctl;
    live_session(ctl,*nav);
  }
  return 0;
}
