#include <gtest/gtest.h>
#include "dual_arm_hardware/leader_system.hpp"
#include "dual_arm_hardware/device_identity.hpp"
#include <thread>
#include <pluginlib/class_loader.hpp>
#include <limits>
using namespace dual_arm_hardware;
using CB=hardware_interface::CallbackReturn;
TEST(Codec, GoldenZeroAndSaturation){
  EXPECT_EQ(mit(0,0,0,0,0), (Bytes{0x80,0,0x80,0,0,0,8,0}));
  EXPECT_EQ(mit(100,100,1000,10,100), (Bytes{255,255,255,255,255,255,255,255}));
  EXPECT_EQ(special(0xfc)[7],0xfc);EXPECT_THROW(mit(NAN,0,0,0,0),std::invalid_argument);
}
TEST(Codec, Feedback){Bytes b{0x13,0x80,0,0x80,8,0,0xfe,40};auto f=decode(b);EXPECT_EQ(f.motor_id,3);EXPECT_EQ(f.error,1);EXPECT_NEAR(f.q,12.5664/65535,1e-12);EXPECT_NEAR(f.tau,28.0/4095,1e-12);EXPECT_EQ(f.temperature,40);}
TEST(Calibration, PowerInvariant){Calibration c{-1,2,0.4};EXPECT_DOUBLE_EQ(c.position(0.3),-0.2);EXPECT_DOUBLE_EQ(c.velocity(3),-6);EXPECT_DOUBLE_EQ(c.effort(4),-2);EXPECT_DOUBLE_EQ(c.motor_effort(-2),4);EXPECT_DOUBLE_EQ(c.velocity(3)*c.effort(4),12);}
TEST(Serial, GoldenEnvelope){auto b=serial_frame({0x123,special(0xfd)});ASSERT_EQ(b.size(),30u);EXPECT_EQ(b[13],0x23);EXPECT_EQ(b[14],1);auto c=b.back();b.back()=0;EXPECT_EQ(c,crc8(b));}
TEST(Serial, FragmentationAndBoundedNoise){SerialParser p;Frame f;for(int i=0;i<10000;++i)EXPECT_FALSE(p.push(0,f));std::array<uint8_t,16>b{0xaa,0x11,8,0x23,1,0,0,0x13,0x80,0,0x80,8,0,40,41,0x55};for(size_t i=0;i<15;++i)EXPECT_FALSE(p.push(b[i],f));EXPECT_TRUE(p.push(b[15],f));EXPECT_EQ(f.id,0x123u);EXPECT_EQ(f.data[0],0x13);}
TEST(Safety, FreshLegalError){AxisConfig a;a.motor_id=1;Sample s;auto now=std::chrono::steady_clock::now();s={Feedback{0,0,0,20,0,1},now,true};EXPECT_TRUE(healthy(s,a,.2,now));EXPECT_FALSE(healthy(s,a,.2,now,true));s.feedback.error=1;EXPECT_TRUE(healthy(s,a,.2,now,true));s.feedback.error=8;EXPECT_FALSE(healthy(s,a,.2,now));s.feedback.error=1;EXPECT_FALSE(healthy(s,a,.2,now+std::chrono::seconds(1)));s.feedback.q=20;EXPECT_FALSE(healthy(s,a,.2,now));}
TEST(Lock, StableFNV){EXPECT_EQ(lock_path(""),"/tmp/dual_arm_leader_cbf29ce484222325.lock");EXPECT_NE(lock_path("can0"),lock_path("can1"));}
static std::vector<AxisConfig> axes(){std::vector<AxisConfig>a(7);for(size_t i=0;i<7;++i){a[i].name="j"+std::to_string(i);a[i].motor_id=i+1;a[i].feedback_id=0x11+i;}return a;}
TEST(Mock, MotionAndDisable){AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));std::this_thread::sleep_for(std::chrono::milliseconds(25));auto s=io.snapshot();EXPECT_GT(s[0].feedback.q,0);EXPECT_GT(s[0].feedback.dq,0);EXPECT_TRUE(s[0].received);EXPECT_TRUE(io.deactivate());EXPECT_FALSE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));}
TEST(Mock, CommandsTransmitOnceAndInactiveShutdownSilent){
  AsyncTransport inactive("mock","",1000000,axes(),.2);ASSERT_TRUE(inactive.start());EXPECT_EQ(inactive.transmitted_frames(),0u);ASSERT_TRUE(inactive.deactivate());inactive.stop();EXPECT_EQ(inactive.transmitted_frames(),0u);
  AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());EXPECT_EQ(io.transmitted_frames(),21u); // probe + FC + initial zero
  std::this_thread::sleep_for(std::chrono::milliseconds(15));EXPECT_EQ(io.transmitted_frames(),21u);
  ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));std::this_thread::sleep_for(std::chrono::milliseconds(15));EXPECT_EQ(io.transmitted_frames(),28u);
  std::this_thread::sleep_for(std::chrono::milliseconds(15));EXPECT_EQ(io.transmitted_frames(),28u);
  ASSERT_TRUE(io.deactivate());EXPECT_EQ(io.transmitted_frames(),42u);io.stop();EXPECT_EQ(io.transmitted_frames(),42u);
}
static MockTransmitTrace wait_frames(AsyncTransport &io,uint64_t count){
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(150);
  auto trace=io.mock_transmit_trace();
  while(trace.total<count && std::chrono::steady_clock::now()<deadline){
    std::this_thread::sleep_for(std::chrono::microseconds(100));trace=io.mock_transmit_trace();
  }
  return trace;
}
TEST(ReferenceRuntime, ForwardContinuousVectorPreservesCalibratedGains){
  auto a=axes();std::swap(a[0].motor_id,a[5].motor_id);a[2].calibration={-1,2,.4};
  AsyncTransport io("mock","",1000000,a,.2,true);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  std::vector<JointCommand> commands(7);
  for(size_t i=0;i<7;++i)commands[i]={0,0,.5+.1*i,.1+.01*i,.1};
  ASSERT_TRUE(io.submit(commands));auto trace=wait_frames(io,28);ASSERT_EQ(trace.total,28u);
  for(size_t i=0;i<7;++i){const auto &c=a[i].calibration;const auto &cmd=commands[i];EXPECT_EQ(trace.entries[21+i].frame.id,a[i].motor_id);EXPECT_EQ(trace.entries[21+i].frame.data,mit(c.motor_position(cmd.position),c.motor_velocity(cmd.velocity),c.motor_gain(cmd.kp),c.motor_gain(cmd.kd),c.motor_effort(cmd.effort),a[i].limits));}
  // Report host timing, not a flaky upper-bound hard-real-time guarantee.
  std::cout<<"[reference_vector_span_us] "<<std::chrono::duration<double,std::micro>(trace.entries[27].at-trace.entries[21].at).count()<<"\n";
  std::this_thread::sleep_for(std::chrono::milliseconds(10));EXPECT_EQ(io.transmitted_frames(),28u);
}
TEST(ReferenceRuntime, WatchdogsAndIncomingFaultsStillStop){
  AsyncTransport timed("mock","",1000000,axes(),.02,true);ASSERT_TRUE(timed.start());ASSERT_TRUE(timed.activate());ASSERT_TRUE(timed.claim_commands());
  std::this_thread::sleep_for(std::chrono::milliseconds(60));EXPECT_TRUE(timed.failed());EXPECT_EQ(timed.first_fault_snapshot().cause,FaultCause::CommandWatchdog);
  for(const auto frame:std::vector<Frame>{{0x12,Bytes{0x82,0x80,0,0x80,8,0,20,21}},{0x12,Bytes{0x18,0x80,0,0x80,8,0,20,21}},{0x12,Bytes{0x12,0xff,0xff,0x80,8,0,20,21}}}){
    auto a=axes();a[1].upper=1;AsyncTransport io("mock","",1000000,a,.2,true);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());ASSERT_TRUE(io.receive_mock_frame(frame));EXPECT_TRUE(io.failed());io.stop();const auto trace=io.mock_transmit_trace();ASSERT_GE(trace.count,35u);EXPECT_EQ(trace.entries[trace.count-1].frame.data,special(0xfd));
  }
  AsyncTransport invalid("mock","",1000000,axes(),.2,true);ASSERT_TRUE(invalid.start());ASSERT_TRUE(invalid.activate());ASSERT_TRUE(invalid.claim_commands());auto commands=std::vector<JointCommand>(7);commands[0].kp=NAN;EXPECT_FALSE(invalid.submit(commands));EXPECT_TRUE(invalid.failed());
}
TEST(ReferenceRuntime, TwoHundredHzSubmitsCompleteWholeForwardVectors){
  AsyncTransport io("mock","",1000000,axes(),.2,true);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());auto due=std::chrono::steady_clock::now();
  for(int n=0;n<40;++n){ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,.5,.1,.1})));due+=std::chrono::milliseconds(5);std::this_thread::sleep_until(due);}
  auto trace=wait_frames(io,301);EXPECT_EQ(trace.total,301u);ASSERT_EQ(trace.count,301u);for(size_t n=21;n<trace.count;++n)EXPECT_EQ(trace.entries[n].frame.id,(n-21)%7+1);EXPECT_FALSE(io.failed());ASSERT_TRUE(io.deactivate());EXPECT_EQ(io.transmitted_frames(),315u);
}
TEST(Pacing, ActualWorkerSpacesSevenAxesAndDoesNotReplay){
  AsyncTransport io("mock","",1000000,axes(),.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));
  const auto trace=wait_frames(io,28);ASSERT_EQ(trace.total,28u);
  for(size_t i=21;i<28;++i){EXPECT_EQ(trace.entries[i].frame.id,28-i);if(i>21)
    EXPECT_GE(trace.entries[i].at-trace.entries[i-1].at,std::chrono::microseconds(400));}
  std::this_thread::sleep_for(std::chrono::milliseconds(15));EXPECT_EQ(io.transmitted_frames(),28u);
}
TEST(Pacing, ReverseUsesConfiguredIndexAndPreservesAxisPayloadAndSafetyOrder){
  auto a=axes();std::swap(a[0].motor_id,a[5].motor_id);
  a[2].calibration={-1,2,.4};
  AsyncTransport io("mock","",1000000,a,.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  auto commands=std::vector<JointCommand>(7);
  for(size_t i=0;i<7;++i)commands[i].effort=.1*(i+1);
  ASSERT_TRUE(io.submit(commands));const auto trace=wait_frames(io,28);ASSERT_EQ(trace.total,28u);
  for(size_t i=0;i<21;++i){EXPECT_EQ(trace.entries[i].frame.id,a[i%7].motor_id);EXPECT_EQ(trace.entries[i].generation,0u);}
  for(size_t n=0;n<7;++n){const size_t i=6-n;const auto &c=a[i].calibration;
    EXPECT_EQ(trace.entries[21+n].frame.id,a[i].motor_id);
    EXPECT_EQ(trace.entries[21+n].frame.data,mit(c.motor_position(0),0,0,0,c.motor_effort(commands[i].effort),a[i].limits));}
}
TEST(Pacing, FastLatestUpdatesFinishSnapshotsWithoutStarvingTail){
  AsyncTransport io("mock","",1000000,axes(),.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  std::vector<JointCommand> commands(7,JointCommand{0,0,0,0,.1});
  ASSERT_TRUE(io.submit(commands));ASSERT_GE(wait_frames(io,22).total,22u);
  for(int n=0;n<50;++n){for(auto &c:commands)c.effort=.2+.01*n;ASSERT_TRUE(io.submit(commands));std::this_thread::sleep_for(std::chrono::microseconds(100));}
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  auto trace=io.mock_transmit_trace();ASSERT_GT(trace.total,28u);
  size_t tails=0;uint64_t previous_generation=0;
  for(size_t start=21;start+7<=trace.count;start+=7){
    const auto generation=trace.entries[start].generation;EXPECT_GT(generation,previous_generation);previous_generation=generation;
    for(size_t i=0;i<7;++i){const auto &e=trace.entries[start+i];EXPECT_EQ(e.frame.id,7-i);EXPECT_EQ(e.generation,generation);EXPECT_EQ(e.frame.data,trace.entries[start].frame.data);
      if(start+i>21)EXPECT_GE(e.at-trace.entries[start+i-1].at,std::chrono::microseconds(400));}
    ++tails;
  }
  EXPECT_GE(tails,2u);EXPECT_EQ((trace.count-21)%7,0u);
  const auto sent=trace.total;std::this_thread::sleep_for(std::chrono::milliseconds(10));EXPECT_EQ(io.transmitted_frames(),sent);
}
TEST(Pacing, StopCancelsPendingAndZeroFdBypassPacing){
  for(bool fault:{false,true}){
    AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
    ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));
    ASSERT_GE(wait_frames(io,22).total,22u);
    if(fault){io.fault();wait_frames(io,36);}else ASSERT_TRUE(io.deactivate());
    io.stop();auto t=io.mock_transmit_trace();ASSERT_GE(t.count,36u);
    const size_t first_stop=t.count-14;EXPECT_LE(first_stop,28u); // a descheduled caller may miss the in-flight window
    for(size_t i=0;i<14;++i){const auto &e=t.entries[first_stop+i];EXPECT_EQ(e.generation,0u);EXPECT_EQ(e.frame.id,i%7+1);EXPECT_EQ(e.frame.data,i<7?mit(0,0,0,0,0,axes()[i].limits):special(0xfd));}
    std::cout<<"[pacing_stop_measurement] emergency_14_span_us="<<std::chrono::duration<double,std::micro>(t.entries[first_stop+13].at-t.entries[first_stop].at).count()<<"\n"; // scheduler latency is not a hard-RT assertion
  }
}
TEST(Pacing, TwoHundredHzThroughputMeasurement){
  AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  const auto began=std::chrono::steady_clock::now();auto due=began;
  for(int n=0;n<40;++n){ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,.1})));due+=std::chrono::milliseconds(5);std::this_thread::sleep_until(due);}
  std::this_thread::sleep_for(std::chrono::milliseconds(10));const auto trace=io.mock_transmit_trace();
  ASSERT_GT(trace.count,28u);size_t complete=0;double max_span_ms=0;
  for(size_t i=21;i+6<trace.count;i+=7){++complete;max_span_ms=std::max(max_span_ms,std::chrono::duration<double,std::milli>(trace.entries[i+6].at-trace.entries[i].at).count());}
  std::cout<<"[pacing_measurement] submitted=40 completed="<<complete<<" frames="<<trace.total-21<<" max_vector_span_ms="<<max_span_ms<<"\n";
  EXPECT_EQ((trace.count-21)%7,0u);EXPECT_FALSE(io.failed());
}
TEST(Mock, NonfiniteCommandLatches){AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());auto c=std::vector<JointCommand>(7);c[2].effort=NAN;EXPECT_FALSE(io.submit(c));EXPECT_TRUE(io.failed());EXPECT_FALSE(io.activate());}
static hardware_interface::HardwareComponentInterfaceParams params(const hardware_interface::HardwareInfo &h){hardware_interface::HardwareComponentInterfaceParams p;p.hardware_info=h;return p;}
static hardware_interface::HardwareInfo info(){hardware_interface::HardwareInfo h;h.name="leader";h.type="system";for(int i=0;i<6;++i){hardware_interface::ComponentInfo j;j.name="joint_"+std::to_string(i);for(const auto *name:kCommandInterfaceNames){hardware_interface::InterfaceInfo e;e.name=name;j.command_interfaces.push_back(e);}for(const auto&n:{"position","velocity","effort","valid","feedback_age","error_code","temperature"}){hardware_interface::InterfaceInfo s;s.name=n;j.state_interfaces.push_back(s);}h.joints.push_back(j);}return h;}
TEST(System, MockLifecycleAndInterfaces){LeaderSystem s;ASSERT_EQ(s.on_init(params(info())),CB::SUCCESS);auto st=s.export_state_interfaces();auto cmd=s.export_command_interfaces();EXPECT_EQ(st.size(),42u);ASSERT_EQ(cmd.size(),30u);for(size_t i=0;i<6;++i)for(size_t k=0;k<5;++k)EXPECT_EQ(cmd[i*5+k].get_name(),"joint_"+std::to_string(i)+"/"+kCommandInterfaceNames[k]);rclcpp_lifecycle::State state;ASSERT_EQ(s.on_configure(state),CB::SUCCESS);ASSERT_EQ(s.on_activate(state),CB::SUCCESS);EXPECT_DOUBLE_EQ(st[3].get_optional().value(),1);EXPECT_DOUBLE_EQ(st[5].get_optional().value(),1);EXPECT_EQ(s.read(rclcpp::Time(0),rclcpp::Duration(0,1000000)),hardware_interface::return_type::OK);EXPECT_DOUBLE_EQ(st[3].get_optional().value(),1);EXPECT_EQ(s.on_deactivate(state),CB::SUCCESS);EXPECT_EQ(s.on_cleanup(state),CB::SUCCESS);}
TEST(Mock, StaleCommandLatches){AsyncTransport io("mock","",1000000,axes(),.03);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,1})));std::this_thread::sleep_for(std::chrono::milliseconds(60));EXPECT_TRUE(io.failed());EXPECT_FALSE(io.activate());}
TEST(System, PluginDiscoverable){pluginlib::ClassLoader<hardware_interface::SystemInterface> loader("hardware_interface","hardware_interface::SystemInterface");auto instance=loader.createSharedInstance("dual_arm_hardware/LeaderSystem");ASSERT_NE(instance,nullptr);}
TEST(ReferenceRuntime, HealthIgnoresOnlyStaleAndOnlyWhenExplicitlyRequested){
  auto a=axes()[0];const auto now=std::chrono::steady_clock::now();
  Sample old{Feedback{0,0,0,20,1,1},now-std::chrono::seconds(1),true};
  EXPECT_FALSE(healthy(old,a,.2,now,true));EXPECT_TRUE(healthy(old,a,.2,now,true,true));
  auto s=old;s.received=false;EXPECT_FALSE(healthy(s,a,.2,now,true,true));
  s=old;s.stamp=now+std::chrono::seconds(1);EXPECT_FALSE(healthy(s,a,.2,now,true,true));
  s=old;s.feedback.error=8;EXPECT_FALSE(healthy(s,a,.2,now,true,true));
  s=old;s.feedback.motor_id=2;EXPECT_FALSE(healthy(s,a,.2,now,true,true));
  s=old;s.feedback.q=13;EXPECT_FALSE(healthy(s,a,.2,now,true,true));
  s=old;s.feedback.dq=NAN;EXPECT_FALSE(healthy(s,a,.2,now,true,true));
}
TEST(Safety, QuantizationAtHardZero){auto a=axes()[0];a.upper=0;auto now=std::chrono::steady_clock::now();for(auto pos:{32767,32768}){Bytes b{1,uint8_t(pos>>8),uint8_t(pos),0x80,8,0,20,20};Sample s{decode(b),now,true};EXPECT_TRUE(healthy(s,a,.2,now));}Sample out{Feedback{4*a.limits.p/65535,0,0,20,0,1},now,true};EXPECT_FALSE(healthy(out,a,.2,now));}
TEST(Identity, KernelStableAndStrictUsb){EXPECT_EQ(serial_identity(166,0),"serial:166:0");EXPECT_NE(serial_identity(166,0),serial_identity(166,1));EXPECT_EQ(can_identity(2,4,5),"socketcan:4:5:2");EXPECT_TRUE(damiao_usb_identity("2e88","4603"));EXPECT_FALSE(damiao_usb_identity("2e88","0001"));EXPECT_FALSE(damiao_usb_identity("0483","4603"));}
TEST(System, ClaimMustBeCompleteAndStopLatches){LeaderSystem s;ASSERT_EQ(s.on_init(params(info())),CB::SUCCESS);rclcpp_lifecycle::State state;ASSERT_EQ(s.on_configure(state),CB::SUCCESS);ASSERT_EQ(s.on_activate(state),CB::SUCCESS);std::vector<std::string> keys;for(int i=0;i<6;++i)for(const auto *name:kCommandInterfaceNames)keys.push_back("joint_"+std::to_string(i)+"/"+name);EXPECT_EQ(s.prepare_command_mode_switch({keys[0]},{}),hardware_interface::return_type::ERROR);ASSERT_EQ(s.perform_command_mode_switch(keys,{}),hardware_interface::return_type::OK);EXPECT_EQ(s.perform_command_mode_switch({},{keys[0]}),hardware_interface::return_type::OK);EXPECT_EQ(s.write(rclcpp::Time(0),rclcpp::Duration(0,1000000)),hardware_interface::return_type::ERROR);}
TEST(Mock, MissingClaimExpires){AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());EXPECT_FALSE(io.submit(std::vector<JointCommand>(7)));std::this_thread::sleep_for(std::chrono::milliseconds(2050));EXPECT_TRUE(io.failed());EXPECT_FALSE(io.claim_commands());}
TEST(System, ReferenceRuntimeConfigurationIsStrictAndPcanOnly){
  for(const auto value:{"yes","1","TRUE"}){auto h=info();h.hardware_parameters["reference_runtime"]=value;LeaderSystem hw;EXPECT_EQ(hw.on_init(params(h)),CB::ERROR);}
  auto h=info();h.hardware_parameters["reference_runtime"]="true";h.hardware_parameters["transport"]="damiao";LeaderSystem serial;EXPECT_EQ(serial.on_init(params(h)),CB::ERROR);
  h.hardware_parameters["transport"]="mock";LeaderSystem mock;EXPECT_EQ(mock.on_init(params(h)),CB::SUCCESS);
  h.hardware_parameters["transport"]="socketcan";LeaderSystem can;EXPECT_EQ(can.on_init(params(h)),CB::SUCCESS);
}
TEST(System, RejectBadParsing){auto h=info();h.joints[1].parameters["scale"]="0";LeaderSystem s;EXPECT_EQ(s.on_init(params(h)),CB::ERROR);h=info();h.joints[1].parameters["motor_id"]="1garbage";LeaderSystem t;EXPECT_EQ(t.on_init(params(h)),CB::ERROR);h=info();h.joints[1].parameters["offset"]="nan";LeaderSystem u;EXPECT_EQ(u.on_init(params(h)),CB::ERROR);}
TEST(System, CommissioningGateNoDeviceOpen){auto h=info();h.hardware_parameters["transport"]="damiao";h.hardware_parameters["device"]="/not/a/device";LeaderSystem s;ASSERT_EQ(s.on_init(params(h)),CB::SUCCESS);EXPECT_EQ(s.on_configure(rclcpp_lifecycle::State()),CB::ERROR);}

TEST(Calibration, MitGainsAndTargets){
  Calibration c{-1,2,.4};
  EXPECT_DOUBLE_EQ(c.motor_position(-.2),.3);
  EXPECT_DOUBLE_EQ(c.motor_velocity(-6),3);
  EXPECT_DOUBLE_EQ(c.motor_gain(12),48);
  const JointCommand cmd{-.2,-6,12,1,-2};
  const double qm=.1,vm=.5;
  const double joint=cmd.effort+cmd.kp*(cmd.position-c.position(qm))+cmd.kd*(cmd.velocity-c.velocity(vm));
  const double motor=c.motor_effort(cmd.effort)+c.motor_gain(cmd.kp)*(c.motor_position(cmd.position)-qm)+c.motor_gain(cmd.kd)*(c.motor_velocity(cmd.velocity)-vm);
  EXPECT_NEAR(c.effort(motor),joint,1e-12);
  EXPECT_DOUBLE_EQ(kMotorKpMax,500);EXPECT_DOUBLE_EQ(kMotorKdMax,5);
}
TEST(Mock, RejectInvalidMitCommands){
  std::vector<JointCommand> invalid{
    {NAN,0,0,0,0},{0,INFINITY,0,0,0},{0,0,NAN,0,0},{0,0,0,INFINITY,0},
    {0,0,-.001,0,0},{0,0,0,-.001,0},{0,0,500.01,0,0},{0,0,0,5.01,0},
    {13,0,0,0,0},{0,11,0,0,0},{0,0,0,0,5.01},
    {1,0,6,0,0},{0,2,0,3,0},{1,0,4,0,2}};
  for(const auto &bad:invalid){
    AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
    std::vector<JointCommand> commands(7);commands[0]=bad;
    EXPECT_FALSE(io.submit(commands));EXPECT_TRUE(io.failed());EXPECT_FALSE(io.activate());
  }
}
TEST(Mock, ConvertedProtocolBoundsAndOffset){
  for(const auto &bad:std::vector<JointCommand>{{.4,0,125.01,0,0},{.4,0,0,1.251,0},{.4,20.01,0,0,0},{30,0,0,0,0}}){
    auto a=axes();a[0].calibration={-1,2,.4};a[0].lower=-40;a[0].upper=40;
    AsyncTransport io("mock","",1000000,a,.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
    auto commands=std::vector<JointCommand>(7);commands[0]=bad;EXPECT_FALSE(io.submit(commands));EXPECT_TRUE(io.failed());
  }
  auto a=axes();a[0].calibration={-1,2,.4};AsyncTransport io("mock","",1000000,a,.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  auto commands=std::vector<JointCommand>(7);commands[0]={0,0,125,1.25,0};EXPECT_TRUE(io.submit(commands));
}
TEST(Mock, HardTargetBoundsAndWrongSizeLatch){
  auto a=axes();a[0].upper=.1;AsyncTransport io("mock","",1000000,a,.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  auto commands=std::vector<JointCommand>(7);commands[0].position=.2;EXPECT_FALSE(io.submit(commands));EXPECT_TRUE(io.failed());
  AsyncTransport other("mock","",1000000,axes(),.2);ASSERT_TRUE(other.start());ASSERT_TRUE(other.activate());ASSERT_TRUE(other.claim_commands());
  EXPECT_FALSE(other.submit(std::vector<JointCommand>(6)));EXPECT_TRUE(other.failed());
}
TEST(Mock, MitPdPlusFeedforward){
  AsyncTransport io("mock","",1000000,axes(),.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  auto commands=std::vector<JointCommand>(7,JointCommand{.2,0,10,1,1});ASSERT_TRUE(io.submit(commands));
  std::this_thread::sleep_for(std::chrono::milliseconds(25));auto s=io.snapshot();
  EXPECT_GT(s[0].feedback.q,0);EXPECT_GT(s[0].feedback.dq,0);EXPECT_GT(s[0].feedback.tau,2);
  EXPECT_NEAR(s[0].feedback.tau,1+10*(.2-s[0].feedback.q)-s[0].feedback.dq,.1);
}
TEST(System, RejectLegacyAndReorderedInterfaces){
  auto h=info();h.joints[0].command_interfaces.resize(1);h.joints[0].command_interfaces[0].name="effort";
  LeaderSystem legacy;EXPECT_EQ(legacy.on_init(params(h)),CB::ERROR);
  h=info();std::swap(h.joints[0].command_interfaces[0],h.joints[0].command_interfaces[1]);
  LeaderSystem reordered;EXPECT_EQ(reordered.on_init(params(h)),CB::ERROR);
}
TEST(System, EveryPartialClaimRejectedAndEveryStopLatches){
  std::vector<std::string> keys;for(int i=0;i<6;++i)for(const auto *name:kCommandInterfaceNames)keys.push_back("joint_"+std::to_string(i)+"/"+name);
  LeaderSystem s;ASSERT_EQ(s.on_init(params(info())),CB::SUCCESS);rclcpp_lifecycle::State state;
  ASSERT_EQ(s.on_configure(state),CB::SUCCESS);ASSERT_EQ(s.on_activate(state),CB::SUCCESS);
  for(size_t i=0;i<keys.size();++i){auto partial=keys;partial.erase(partial.begin()+i);EXPECT_EQ(s.prepare_command_mode_switch(partial,{}),hardware_interface::return_type::ERROR);}
  auto duplicate=keys;duplicate.push_back(keys[0]);EXPECT_EQ(s.prepare_command_mode_switch(duplicate,{}),hardware_interface::return_type::ERROR);
  for(const auto *name:kCommandInterfaceNames){
    LeaderSystem hw;ASSERT_EQ(hw.on_init(params(info())),CB::SUCCESS);ASSERT_EQ(hw.on_configure(state),CB::SUCCESS);ASSERT_EQ(hw.on_activate(state),CB::SUCCESS);
    ASSERT_EQ(hw.perform_command_mode_switch(keys,{}),hardware_interface::return_type::OK);
    EXPECT_EQ(hw.perform_command_mode_switch({}, {std::string("joint_0/")+name}),hardware_interface::return_type::OK);
    EXPECT_EQ(hw.write(rclcpp::Time(0),rclcpp::Duration(0,0)),hardware_interface::return_type::ERROR);
  }
}
TEST(System, WritesMitAndRejectsEstimatedTorque){
  LeaderSystem hw;ASSERT_EQ(hw.on_init(params(info())),CB::SUCCESS);auto cmd=hw.export_command_interfaces();rclcpp_lifecycle::State state;
  ASSERT_EQ(hw.on_configure(state),CB::SUCCESS);ASSERT_EQ(hw.on_activate(state),CB::SUCCESS);
  std::vector<std::string> keys;for(const auto &c:cmd)keys.push_back(c.get_name());ASSERT_EQ(hw.perform_command_mode_switch(keys,{}),hardware_interface::return_type::OK);
  ASSERT_TRUE(cmd[0].set_value(.1));ASSERT_TRUE(cmd[2].set_value(10.0));ASSERT_TRUE(cmd[3].set_value(.5));ASSERT_TRUE(cmd[4].set_value(1.0));
  EXPECT_EQ(hw.write(rclcpp::Time(0),rclcpp::Duration(0,0)),hardware_interface::return_type::OK);
  ASSERT_TRUE(cmd[0].set_value(1.0));ASSERT_TRUE(cmd[2].set_value(10.0));
  EXPECT_EQ(hw.write(rclcpp::Time(0),rclcpp::Duration(0,0)),hardware_interface::return_type::ERROR);
}

TEST(Diagnostics, FirstIncomingFaultSurvivesReplacementAndStop){
  AsyncTransport io("mock","",1000000,axes(),.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  // A configured feedback CAN ID carrying the wrong embedded motor ID is rejected
  // by accept(), not installed into the ordinary feedback cache.
  Frame wrong{0x13,Bytes{0x18,0x80,0,0x80,8,0,30,31}};
  ASSERT_TRUE(io.receive_mock_frame(wrong));
  auto first=io.first_fault_snapshot();ASSERT_TRUE(first.captured);
  EXPECT_EQ(first.cause,FaultCause::Feedback);EXPECT_EQ(first.count,7u);
  EXPECT_EQ(first.axes[2].sample.feedback.motor_id,8);
  EXPECT_NE(first.axes[2].failures & HealthId,0u);
  EXPECT_EQ(first.axes[0].failures,0u);
  Frame replacement{0x13,Bytes{0x13,0x80,0,0x80,8,0,20,20}};
  ASSERT_TRUE(io.receive_mock_frame(replacement));
  EXPECT_FALSE(io.deactivate());io.stop(); // fault remains latched; mock changes ERR after stop
  const auto after=io.first_fault_snapshot();
  EXPECT_EQ(after.at,first.at);EXPECT_EQ(after.axes[2].sample.feedback.motor_id,8);
  EXPECT_EQ(after.axes[2].sample.feedback.temperature,31);
  EXPECT_EQ(after.axes[0].sample.feedback.error,1);
  EXPECT_EQ(after.axes[2].failures,first.axes[2].failures);
}

TEST(Diagnostics, PredicateReasonsMatchHealthAndQuantizedBounds){
  auto a=axes()[0];const auto now=std::chrono::steady_clock::now();
  const Sample good{Feedback{0,0,0,20,1,1},now,true};
  auto check=[&](Sample s,uint32_t reason,bool enabled=true){EXPECT_EQ(health_failures(s,a,.2,now,enabled),reason);EXPECT_EQ(healthy(s,a,.2,now,enabled),reason==0);};
  check(good,0);auto s=good;s.received=false;check(s,HealthMissing);
  s=good;s.stamp=now-std::chrono::milliseconds(201);check(s,HealthStale);
  s=good;s.stamp=now+std::chrono::milliseconds(1);check(s,HealthFuture);
  s=good;s.feedback.error=0;check(s,HealthError);check(s,0,false);
  s=good;s.feedback.error=8;check(s,HealthError,false);
  s=good;s.feedback.motor_id=2;check(s,HealthId);
  s=good;s.feedback.q=13;check(s,HealthBounds);
  for(int field=0;field<3;++field){s=good;if(field==0)s.feedback.q=NAN;if(field==1)s.feedback.dq=INFINITY;if(field==2)s.feedback.tau=NAN;check(s,HealthNonfinite);}
  s=good;s.feedback.temperature=-100;check(s,0); // temperature has no health threshold
  a.upper=0;s=good;s.feedback.q=a.limits.p/65535.0;check(s,0);
  s.feedback.q=4*a.limits.p/65535.0;check(s,HealthBounds);
  s=good;s.feedback.error=8;s.feedback.motor_id=2;s.stamp=now-std::chrono::seconds(1);check(s,HealthError|HealthId|HealthStale);
}
TEST(Diagnostics, IncomingErrorAndBoundsIdentifyOnlyFailedAxis){
  for(const auto frame:std::vector<Frame>{{0x12,Bytes{0x82,0x80,0,0x80,8,0,20,21}},{0x12,Bytes{0x12,0xff,0xff,0x80,8,0,20,21}}}){
    auto a=axes();a[1].upper=1;
    AsyncTransport io("mock","",1000000,a,.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
    ASSERT_TRUE(io.receive_mock_frame(frame));const auto f=io.first_fault_snapshot();ASSERT_TRUE(f.captured);
    EXPECT_EQ(f.cause,FaultCause::Feedback);EXPECT_FALSE(f.feedback_healthy);
    for(size_t i=0;i<7;++i)EXPECT_EQ(f.axes[i].failures,i==1?(frame.data[0]==0x82?HealthError:HealthBounds):0u);
    io.stop();
  }
}
TEST(Diagnostics, WatchdogSummaryAndRealTransportInjectionGuard){
  AsyncTransport real("damiao","/not/a/device",1000000,axes(),.2);
  EXPECT_FALSE(real.receive_mock_frame({0x11,Bytes{}}));EXPECT_FALSE(real.first_fault_snapshot().captured);
  AsyncTransport io("mock","",1000000,axes(),.02);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  const auto f=io.first_fault_snapshot();ASSERT_TRUE(f.captured);EXPECT_EQ(f.cause,FaultCause::CommandWatchdog);EXPECT_TRUE(f.feedback_healthy);EXPECT_GT(f.command_age,f.timeout);io.stop();
}

TEST(Diagnostics, TrafficCountsActualFramesAndCacheAdmissionSeparately){
  AsyncTransport io("mock","",1000000,axes(),.2);
  // Exercise real accept without worker/synthetic updates: deterministic actual frames.
  auto t=io.traffic_snapshot();EXPECT_EQ(t.seen_rx_frames,0u);
  EXPECT_EQ(t.axes[0].max_healthy_rx_gap_s,-1);
  ASSERT_TRUE(io.receive_mock_frame({0x77,Bytes{}}));
  ASSERT_TRUE(io.receive_mock_frame({0x11,Bytes{0x01,0x80,0,0x80,8,0,20,20}}));
  t=io.traffic_snapshot();EXPECT_EQ(t.axes[0].healthy_rx_frames,1u);
  EXPECT_EQ(t.axes[0].cache_rx_frames,1u);EXPECT_GE(t.axes[0].healthy_rx_age_s,0);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  ASSERT_TRUE(io.receive_mock_frame({0x11,Bytes{0x81,0x80,0,0x80,8,0,20,20}}));
  ASSERT_TRUE(io.receive_mock_frame({0x11,Bytes{0x12,0x80,0,0x80,8,0,20,20}}));
  t=io.traffic_snapshot();EXPECT_EQ(t.seen_rx_frames,4u);EXPECT_EQ(t.unknown_can_rx_frames,1u);
  const auto a=t.axes[0];EXPECT_EQ(a.matched_rx_frames,3u);EXPECT_EQ(a.cache_rx_frames,2u);
  EXPECT_EQ(a.healthy_rx_frames,1u);EXPECT_EQ(a.rejected_id_rx_frames,1u);EXPECT_EQ(a.unhealthy_rx_frames,2u);
  EXPECT_GE(a.max_healthy_rx_gap_s,.002);EXPECT_EQ(a.max_healthy_rx_gap_s,a.healthy_rx_age_s);
  EXPECT_EQ(io.snapshot()[0].feedback.error,8); // ERR8 cached, never healthy RX.
  ASSERT_TRUE(io.receive_mock_frame({0x11,Bytes{0x11,0x80,0,0x80,8,0,20,20}}));
  t=io.traffic_snapshot();EXPECT_EQ(t.axes[0].healthy_rx_frames,2u);
  EXPECT_GE(t.axes[0].max_healthy_rx_gap_s,a.max_healthy_rx_gap_s);
  EXPECT_EQ(t.axes[1].healthy_rx_age_s,-1);EXPECT_EQ(t.axes[1].max_healthy_rx_gap_s,-1);
}
TEST(Diagnostics, FaultTrafficIncludesOffendingFrameAndFreezesBeforeStop){
  AsyncTransport io("mock","",1000000,axes(),.2);
  ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  ASSERT_TRUE(io.submit(std::vector<JointCommand>(7,JointCommand{0,0,0,0,.1})));
  ASSERT_EQ(wait_frames(io,28).total,28u);
  for(const auto &t:io.traffic_snapshot().axes){EXPECT_EQ(t.normal_host_tx_attempts,1u);EXPECT_EQ(t.healthy_rx_frames,0u);}
  ASSERT_TRUE(io.receive_mock_frame({0x13,Bytes{0x13,0x80,0,0x80,8,0,20,20}}));
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  ASSERT_TRUE(io.receive_mock_frame({0x13,Bytes{0x18,0x80,0,0x80,8,0,20,20}}));
  const auto f=io.first_fault_snapshot();ASSERT_TRUE(f.captured);
  EXPECT_EQ(f.seen_rx_frames,2u);const auto &t=f.axes[2].traffic;
  EXPECT_EQ(t.matched_rx_frames,2u);EXPECT_EQ(t.cache_rx_frames,1u);EXPECT_EQ(t.healthy_rx_frames,1u);
  EXPECT_EQ(t.rejected_id_rx_frames,1u);EXPECT_EQ(t.unhealthy_rx_frames,1u);
  EXPECT_GE(t.max_healthy_rx_gap_s,.002);EXPECT_EQ(t.max_healthy_rx_gap_s,t.healthy_rx_age_s);
  ASSERT_TRUE(io.receive_mock_frame({0x13,Bytes{0x83,0x80,0,0x80,8,0,20,20}}));
  io.stop();const auto after=io.first_fault_snapshot();
  EXPECT_EQ(after.at,f.at);EXPECT_EQ(after.seen_rx_frames,2u);
  EXPECT_EQ(after.axes[2].traffic.matched_rx_frames,2u);
  EXPECT_EQ(after.axes[2].traffic.max_healthy_rx_gap_s,t.max_healthy_rx_gap_s);
  for(const auto &axis:after.axes)EXPECT_EQ(axis.traffic.normal_host_tx_attempts,1u);
}

TEST(Mock, QuantizedWireTorqueAlsoBudgeted){
  auto a=axes();for(auto &axis:a)axis.calibration.scale=.001;
  AsyncTransport io("mock","",1000000,a,.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  // Requested zero torque is safe, but the nearest MIT zero is +t_max/4095;
  // with this small scale the wire command exceeds the joint effort limit.
  EXPECT_FALSE(io.submit(std::vector<JointCommand>(7)));EXPECT_TRUE(io.failed());
}
TEST(Mock, LatchedTargetAllowsOnlyOnePositionCodeAtHardZero){
  auto a=axes();a[0].upper=0;const double lsb=2*a[0].limits.p/65535.0;
  AsyncTransport io("mock","",1000000,a,.2);ASSERT_TRUE(io.start());ASSERT_TRUE(io.activate());ASSERT_TRUE(io.claim_commands());
  auto commands=std::vector<JointCommand>(7);commands[0].position=lsb/2;
  ASSERT_TRUE(io.submit(commands));commands[0].position=lsb*1.01;
  EXPECT_FALSE(io.submit(commands));EXPECT_TRUE(io.failed());
}
