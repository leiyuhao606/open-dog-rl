// S100 adapter for the NavBotHub D1 RL-SAR controller. Outputs require a per-cycle grant.
#include "hardware.hpp"
#include "can_tx.hpp"
#include "rl_sdk.hpp"
#include "fsm_d1.hpp"
#include "command_shaping.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <set>
#include <thread>
#include <sstream>
#include "joystick.hh"
#include "buttons.inc"
#include "pads.hpp"
#include <sys/ioctl.h>
#include <fcntl.h>
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
using G=Input::Gamepad;
using V=std::vector<float>;
static void require(bool ok,const std::string& what) {
  if(!ok) throw std::runtime_error(what);
}
static void check(const V& data,size_t count) {
  require(data.size()==count && std::all_of(data.begin(),data.end(),[](auto x){return std::isfinite(x);}),"tensor shape or nonfinite value");
}

// This wrapper uses the upstream RL class, FSM factory, inference, smoothing, history,
// quaternion projection and joint-target computation. All hardware is on one thread.
class D1 final:public RL {
  std::unique_ptr<Joystick> sys_js;
  JoystickEvent sys_js_event;
  Button sys_js_button[20];
  int sys_js_axis[10]={0};
  bool sys_js_active=false;
  float axis_deadzone=0.05f;
  int sys_js_max_value=32768;
  std::string command_input_source_="control";
  V raw_command_inputs_{0,0,0};
  bool DogUsbShouldBlockFallback() const {return false;}
  void ApplyDogUsbControl(bool) {}
  void RunModel();
  void GetSysJoystick();
  V smoothed_commands_{0,0,0};
  bool command_smoothing_initialized_=false,command_smoothing_reset_requested_=true;
  V SmoothCommands(const V&,float);
public:
  pads::List input_devices;
  void open_pad(){
    pads::scan(input_devices);
    require(!input_devices.empty(),"joystick not found");
  }
  d1::CanOutput tx;
  bool managed=false;
  d1::Cycle commanded{};
  size_t encoded=0;
  uint32_t digest=0;
  Sample sample{};
  RobotCommand<float> output;
  std::vector<double> times;
  void ResetCommandSmoothing() override;
  V Forward() override;
  D1() {
    robot_name="d1";
    ang_vel_axis="body";
    ReadYaml(robot_name,"base.yaml");
    require(params.Get<int>("num_of_dofs")==12 && std::abs(params.Get<float>("dt")-.005)<1e-7 &&
            params.Get<int>("decimation")==4,"unexpected base configuration");
    const auto joints=params.Get<std::vector<std::string>>("joint_names");
    const std::string legs[]={"FL","FR","RL","RR"},axes[]={"hip","thigh","calf"};
    for(int i=0;i<12;i++)
      require(joints.at(i)==legs[i/3]+"_"+axes[i%3]+"_joint","D1 joint order changed");
    // Load once before taking ownership of CAN or starting the control clock.
    InitRL("d1/robot_lab");
    require(bool(model),"D1 session preload");
    InitJointNum(12);
    InitOutputs();
    InitControl();
    auto f=FSMManager::GetInstance().CreateFSM(robot_name,this);
    require(bool(f),"D1 FSM not registered");
    fsm=*f;
  }
  std::string mode() const {return fsm.current_state_->GetStateName();}
  void GetState(RobotState<float>* s) override {
    s->motor_state.q.assign(sample.q.begin(),sample.q.end());
    s->motor_state.dq.assign(sample.dq.begin(),sample.dq.end());
    s->motor_state.tau_est.assign(sample.tau.begin(),sample.tau.end());
    s->imu.quaternion.assign(sample.quat.begin(),sample.quat.end());
    s->imu.gyroscope.assign(sample.gyro.begin(),sample.gyro.end());
  }
  void SetCommand(const RobotCommand<float>* c) override {
    const auto &m=c->motor_command;
    check(m.q,12);check(m.dq,12);check(m.kp,12);check(m.kd,12);check(m.tau,12);
    d1::Cycle frames{};
    for(int i=0;i<12;++i){
      frames[i]=d1::make_packet(i,m.kp[i],m.kd[i],m.q[i],m.dq[i],m.tau[i]);
      for(int k=0;k<8;++k)digest=(digest*16777619u)^frames[i].frame.data[k];
      ++encoded;
    }
    if(managed){commanded=frames;output=*c;return;}
    // Test grants are scoped to verified vcan sockets. No live supervisor
    // is installed in the sensor, stand_check, replay or gamepad modes.
    if(tx.virtual_only()){
      const d1::TxPermit test{encoded/12,0xfff,Clock::now()+5ms};
      tx.submit(frames,&test);
    }else{
      tx.submit(frames);
    }
    output=*c;
  }
  void step(int tick,G key,const V& target,bool pad) {
    GetState(&robot_state);
    if(pad){
      auto& input=*input_devices.front();
      auto k=input.read_key();
      auto axes=input.commands();
      control.SetGamepad(k);control.x=axes[0];control.y=axes[1];control.yaw=axes[2];
    }
    else{control.SetGamepad(key);control.x=target[0];control.y=target[1];control.yaw=target[2];}
    StateController(&robot_state,&robot_command);
    control.ClearInput();
    SetCommand(&robot_command);
    if(!rl_init_done){
      V stale;
      while(output_dof_pos_queue.try_pop(stale)){}
      while(output_dof_vel_queue.try_pop(stale)){}
      while(output_dof_tau_queue.try_pop(stale)){}
    }else if(fsm.mode_==FSM::Mode::NORMAL && tick%4==0) {
      const auto t=Clock::now();
      RunModel();
      check(history_obs,270);check(obs.actions,12);
      check(output_dof_pos,12);check(output_dof_vel,12);check(output_dof_tau,12);
      V used;output_dof_tau_queue.try_pop(used);
      times.push_back(std::chrono::duration<double,std::milli>(Clock::now()-t).count());
    }
  }
};
#include "inference.inc"
#include "live.hpp"

static int run(const std::string& mode,const std::string& log) {
  if(mode=="live")return live_control();
  const bool virtual_test=mode=="output_check";
  const bool direct=mode!="replay"&&!virtual_test;
  const bool exercise=mode!="pad";
  const bool stand_check=mode=="stand_check"; // sensors + target timing only
  Clock::time_point reached{},down{};
  bool completed=false;
  D1 rl;
  std::unique_ptr<Board> board;
  if(direct) {
    board=connect_board();
    board->bind_output(rl.tx);
    if(!exercise)rl.open_pad();
    auto deadline=Clock::now()+5s;
    while(!board->sample(rl.sample)||rl.sample.verified!=12){
      require(Clock::now()<deadline,"12 joints, disabled state, IMU or register validation timed out");
      std::this_thread::sleep_for(2ms);
    }
  } else {
    if(virtual_test)rl.tx.attach_virtual();
    rl.sample.quat[0]=1;
    auto pose=rl.params.Get<V>("default_dof_pos");
    std::copy(pose.begin(),pose.end(),rl.sample.q.begin());
  }
  std::ofstream out(log);require(out.good(),"cannot open trace");
  out<<std::setprecision(9)<<"tick,t_ms,state,verified,motor_age_ms,imu_age_ms,steps,infer_ms";
  for(auto k:{"qw","qx","qy","qz","wx","wy","wz","vx","vy","wz_cmd"})out<<","<<k;
  for(auto k:{"q","dq","a","target","kp","kd","tau_pd"})for(const auto& name:Board::names)out<<","<<name<<"_"<<k;
  out<<"\n";
  std::set<std::string> seen;
  auto start=Clock::now(),next=start;
  double maxAge=0,maxImu=0,maxPd=0;
  auto d1limits=rl.params.Get<V>("torque_limits");
  check(d1limits,12);
  int misses=0,ticks=0,overD1=0;
  const V stand_target=rl.params.Get<V>("default_dof_pos");
  for(int i=0;i<(stand_check?2400:exercise?1680:12000)&&rclcpp::ok();i++){
    if(virtual_test){std::this_thread::sleep_until(next);next+=5ms;}
    if(direct){
      std::this_thread::sleep_until(next);
      const auto now=Clock::now();
      if(now-next>5ms){misses++;next=now;}
      next+=5ms;
      require(board->sample(rl.sample)&&rl.sample.verified==12,"sensor freshness or preflight dropout");
      maxAge=std::max(maxAge,rl.sample.motor_age_ms);
      maxImu=std::max(maxImu,rl.sample.imu_age_ms);
    }
    V cmd(3,0);G key=G::None;
    if(stand_check){
      if(i==30)key=G::A;
      if(reached!=Clock::time_point{}&&down==Clock::time_point{}&&Clock::now()-reached>=5s){
        key=G::B;down=Clock::now();
      }
    }else if(exercise){
      key=G::None;cmd={0,0,0};
      if(i==30)key=G::A;
      if(i==680)key=G::RB_DPadUp;
      if(i>=800&&i<980)cmd[0]=.18f;
      if(i==1200)key=G::B;
    }
    auto prev=rl.times.size();
    rl.step(i,key,cmd,!exercise);
    auto name=rl.mode();
    seen.insert(name);
    auto &m=rl.output.motor_command;
    if(stand_check){
      require(!rl.rl_init_done&&name!="RLFSMStateRLLocomotion","unexpected locomotion");
      if(name=="RLFSMStateGetUp"){
        bool matched=true;
        for(int k=0;k<12;k++)matched &= std::abs(m.q[k]-stand_target[k])<1e-6f;
        if(matched&&reached==Clock::time_point{})reached=Clock::now();
        if(reached!=Clock::time_point{}&&down==Clock::time_point{})require(matched,"stand reference changed");
      }
      if(down!=Clock::time_point{}&&name=="RLFSMStatePassive"&&seen.count("RLFSMStateGetDown"))completed=true;
    }
    auto &s=rl.sample;
    out<<i<<','<<std::chrono::duration<double,std::milli>(Clock::now()-start).count()<<','<<name<<','
       <<s.verified<<','<<s.motor_age_ms<<','<<s.imu_age_ms<<','<<rl.times.size()<<','<<(prev!=rl.times.size()?rl.times.back():0);
    for(float x:s.quat)out<<','<<x;
    for(float x:s.gyro)out<<','<<x;
    for(int j=0;j<3;j++)out<<','<<(rl.rl_init_done?rl.obs.commands.at(j):0);
    for(float x:s.q)out<<','<<x;
    for(float x:s.dq)out<<','<<x;
    for(int j=0;j<12;j++)out<<','<<(rl.rl_init_done?rl.obs.actions.at(j):0);
    for(auto v:{&m.q,&m.kp,&m.kd})for(float x:*v)out<<','<<x;
    for(int j=0;j<12;j++){
      const double pd=m.kp[j]*(m.q[j]-s.q[j])+m.kd[j]*(m.dq[j]-s.dq[j])+m.tau[j];
      maxPd=std::max(maxPd,std::abs(pd));overD1+=std::abs(pd)>d1limits[j];
      out<<','<<pd;
    }
    out<<"\n";ticks++;
    if(completed)break;
  }
  out.close();
  require(!out.fail(),"trace incomplete");
  std::cerr<<"\nmode="<<mode<<" ticks="<<ticks<<" states="<<seen.size()<<" final="<<rl.mode()<<" policy_steps="<<rl.times.size()
           <<" missed_periods="<<misses<<" motor_age_max_ms="<<maxAge<<" imu_age_max_ms="<<maxImu
           <<" read_requests="<<rl.sample.queries<<" motor_commands="<<(rl.tx.virtual_only()?0:rl.tx.sent())
           <<" virtual_sent="<<(rl.tx.virtual_only()?rl.tx.sent():0)<<" disarmed_frames="<<rl.tx.blocked()
           <<" max_virtual_pd_Nm="<<maxPd
           <<" above_D1_config_samples="<<overD1<<" encoded_in_memory="<<rl.encoded<<" digest="<<rl.digest<<"\n";
  require(rl.tx.sent()+rl.tx.blocked()==rl.encoded,"output count mismatch");
  require(virtual_test?rl.tx.sent()==rl.encoded:rl.tx.sent()==0,"unexpected output destination");
  if(!rl.times.empty()){
    auto a=rl.times;std::sort(a.begin(),a.end());
    std::cerr<<"infer_ms p50="<<a[a.size()/2]<<" p95="<<a[a.size()*95/100]<<" max="<<a.back()<<"\n";
  }
  if(stand_check){
    require(completed&&rl.times.empty(),"stand reference sequence incomplete");
    std::cerr<<"reference_hold_s="<<std::chrono::duration<double>(down-reached).count()
             <<" actual_motion=none\n";
  }else if(exercise)require(ticks==1680&&rl.times.size()>=127&&seen.size()==4&&rl.mode()=="RLFSMStatePassive","FSM sequence incomplete");
  return 0;
}
int main(int argc,char**argv){
  if(argc!=3||(std::string(argv[1])!="live"&&std::string(argv[1])!="replay"&&std::string(argv[1])!="sensors"&&std::string(argv[1])!="stand_check"&&std::string(argv[1])!="output_check"&&std::string(argv[1])!="pad"))return 2;
  rclcpp::init(0,nullptr);
  int rc=1;
  try{rc=run(argv[1],argv[2]);}catch(const std::exception& e){std::cerr<<"\nFAIL: "<<e.what()<<"\n";}
  rclcpp::shutdown();
  return rc;
}
