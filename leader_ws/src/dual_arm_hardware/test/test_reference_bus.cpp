#include <gtest/gtest.h>
#include "dual_arm_hardware/reference_bus.hpp"
#include "dual_arm_hardware/leader_system.hpp"
#include <deque>
#include <cstring>
using namespace dual_arm_hardware;
namespace {
uint32_t bits(float f) { uint32_t u; std::memcpy(&u,&f,4); return u; }
struct Fixture {
  std::deque<Frame> rx;
  std::vector<Frame> tx;
  std::vector<int> waits;
  std::chrono::steady_clock::time_point now{};
  ReferenceBus::IO io() {
    ReferenceBus::IO out;
    out.receive=[this](Frame &f){if(rx.empty())return false;f=rx.front();rx.pop_front();return true;};
    out.send=[this](const Frame &f){tx.push_back(f);return false;}; // write errors are deliberately ignored
    out.now=[this]{return now;};
    out.wait=[this](std::chrono::microseconds d){waits.push_back(int(d.count()));now+=d;};
    out.read_register=[](uint8_t mid,uint8_t reg,uint32_t &raw){
      if(reg==7)raw=0x40+mid;
      else if(reg==0x15)raw=bits(10);
      else if(reg==0x16)raw=bits(20);
      else if(reg==0x17)raw=bits(30);
      else if(reg==0x50)raw=bits(1);
      else if(reg==0x51)raw=bits(3);
      else return false;
      return true;
    };
    return out;
  }
};
std::vector<AxisConfig> axes(){std::vector<AxisConfig> a(7);for(size_t i=0;i<a.size();++i){a[i].name="j"+std::to_string(i);a[i].motor_id=i+1;a[i].feedback_id=0x11+i;}return a;}
}
TEST(ReferenceBus, ConfigureReadsRegistersWithoutEnablingAndKeepsProfileLocal) {
  Fixture f;auto a=axes();a[0].calibration={-1,2,.4};
  ReferenceBus bus("unused",a,f.io());ASSERT_TRUE(bus.configure());
  EXPECT_TRUE(f.tx.empty());
  EXPECT_EQ(bus.axes()[0].feedback_id,0x41u);
  EXPECT_DOUBLE_EQ(bus.axes()[0].limits.p,10);
  EXPECT_DOUBLE_EQ(a[0].limits.p,12.5664);
  auto s=bus.snapshot();EXPECT_FALSE(s[0].received);
  EXPECT_NEAR(a[0].calibration.position(s[0].feedback.q),-5.6,1e-12);
}

TEST(ReferenceBus, ExplicitLifecycleMatchesReferenceWithoutFeedbackOrWriteSuccess) {
  Fixture f;ReferenceBus bus("unused",axes(),f.io());ASSERT_TRUE(bus.configure());
  ASSERT_TRUE(bus.activate());ASSERT_EQ(f.tx.size(),14u);
  for(size_t i=0;i<7;++i){EXPECT_EQ(f.tx[i].data,special(0xfb));EXPECT_EQ(f.tx[7+i].data,special(0xfc));}
  EXPECT_EQ(f.waits,(std::vector<int>{50000,50000}));
  f.tx.clear();f.waits.clear();ASSERT_TRUE(bus.deactivate());ASSERT_EQ(f.tx.size(),42u);
  for(size_t i=0;i<35;++i){EXPECT_EQ(f.tx[i].id,i%7+1);EXPECT_EQ(f.tx[i].data,(Bytes{0xa6,0x65,0x7f,0xf0,0,0,7,0xff}));}
  for(size_t i=35;i<42;++i)EXPECT_EQ(f.tx[i].data,special(0xfd));
  EXPECT_EQ(f.waits,(std::vector<int>{5000,5000,5000,5000,5000}));
}
TEST(ReferenceBus, CacheAcceptsMstWithZeroErrorWrongEmbeddedIdAndNoAgeOrBoundsGates) {
  Fixture f;auto a=axes();a[0].calibration={-1,2,.4};a[0].upper=1;
  ReferenceBus bus("unused",a,f.io());ASSERT_TRUE(bus.configure());ASSERT_TRUE(bus.activate());
  f.rx.push_back({0x11,Bytes{0x11,0,0,0,0,0,0,0}}); // old profile id ignored
  f.rx.push_back({0x41,Bytes{0x0f,0xff,0xff,0xff,0xff,0xff,20,21}});
  bus.read();auto s=bus.snapshot();ASSERT_TRUE(s[0].received);EXPECT_EQ(s[0].feedback.error,0);EXPECT_EQ(s[0].feedback.motor_id,15);
  EXPECT_DOUBLE_EQ(s[0].feedback.q,12);EXPECT_DOUBLE_EQ(a[0].calibration.position(s[0].feedback.q),-23.6);
  f.now+=std::chrono::hours(1);bus.read();EXPECT_DOUBLE_EQ(bus.snapshot()[0].feedback.q,12);
  f.tx.clear();std::vector<JointCommand> commands(7,JointCommand{0,0,0,0,0});bus.write(commands);bus.write(commands);
  ASSERT_EQ(f.tx.size(),14u);for(size_t i=0;i<14;++i)EXPECT_EQ(f.tx[i].id,i%7+1);
  // Truncating reference golden zero, unlike the legacy nearbyint codec.
  EXPECT_EQ(f.tx[1].data,(Bytes{0x7f,0xff,0x7f,0xf0,0,0,7,0xff}));
}
TEST(ReferenceBus, WireRegisterProtocolDoubleSendsAndAcceptsReferencePredicate) {
  Fixture f;auto io=f.io();io.read_register={};
  io.send=[&](const Frame &q){f.tx.push_back(q);if(q.id==0x7ff){
    EXPECT_EQ(q.data[1],0);EXPECT_EQ(q.data[2],0x33);
    uint32_t raw=q.data[3]==7?0x70+q.data[0]:bits(q.data[3]==0x50?1:3);
    // Enqueue only after the second query. Arbitrary CAN id, matching low nibble.
    if(f.tx.size()%2==0)f.rx.push_back({0x222,Bytes{uint8_t(0xa0|q.data[0]),0,0x33,q.data[3],uint8_t(raw),uint8_t(raw>>8),uint8_t(raw>>16),uint8_t(raw>>24)}});
  }return false;};
  ReferenceBus bus("unused",axes(),io);ASSERT_TRUE(bus.configure());EXPECT_EQ(f.tx.size(),84u);
  for(size_t i=0;i<f.tx.size();i+=2){EXPECT_EQ(f.tx[i].id,0x7ffu);EXPECT_EQ(f.tx[i].data,f.tx[i+1].data);}
  EXPECT_EQ(f.waits.size(),84u);for(auto w:f.waits)EXPECT_EQ(w,2000);
  EXPECT_EQ(bus.axes()[0].feedback_id,0x71u);
}

TEST(ReferenceSystem, ConfigureNeverEnablesAndActivationDoesNotRequireHealthyFeedback) {
  Fixture f;LeaderSystem hw(f.io());hardware_interface::HardwareInfo h;h.name="leader";h.type="system";
  h.hardware_parameters["reference_runtime"]="true";h.hardware_parameters["transport"]="mock";
  for(int i=0;i<6;++i){hardware_interface::ComponentInfo j;j.name="joint_"+std::to_string(i);
    for(const auto *name:kCommandInterfaceNames){hardware_interface::InterfaceInfo ci;ci.name=name;j.command_interfaces.push_back(ci);}h.joints.push_back(j);}
  using CB=hardware_interface::CallbackReturn;using RT=hardware_interface::return_type;
  hardware_interface::HardwareComponentInterfaceParams pp;pp.hardware_info=h;
  ASSERT_EQ(hw.on_init(pp),CB::SUCCESS);auto si=hw.export_state_interfaces();auto ci=hw.export_command_interfaces();
  ASSERT_EQ(si.size(),42u);ASSERT_EQ(ci.size(),30u);rclcpp_lifecycle::State state;
  ASSERT_EQ(hw.on_configure(state),CB::SUCCESS);EXPECT_TRUE(f.tx.empty());EXPECT_DOUBLE_EQ(si[0].get_optional().value(),3);EXPECT_EQ(si[3].get_optional().value(),0);EXPECT_TRUE(std::isinf(si[4].get_optional().value()));
  ASSERT_EQ(hw.on_activate(state),CB::SUCCESS);EXPECT_EQ(f.tx.size(),12u);
  f.rx.push_back({0x41,Bytes{0x0f,0xff,0xff,0xff,0xff,0xff,20,21}});
  ASSERT_EQ(hw.read(rclcpp::Time(0),rclcpp::Duration(0,0)),RT::OK);EXPECT_DOUBLE_EQ(si[0].get_optional().value(),12);EXPECT_DOUBLE_EQ(si[3].get_optional().value(),0);EXPECT_DOUBLE_EQ(si[5].get_optional().value(),0);
  ASSERT_EQ(hw.write(rclcpp::Time(0),rclcpp::Duration(0,0)),RT::OK);EXPECT_EQ(f.tx.size(),18u);
  f.rx.push_back({0x41,Bytes{0x1f,0x80,0,0x80,8,0,20,21}});
  ASSERT_EQ(hw.read(rclcpp::Time(0),rclcpp::Duration(0,0)),RT::OK);EXPECT_DOUBLE_EQ(si[3].get_optional().value(),1);EXPECT_DOUBLE_EQ(si[4].get_optional().value(),0);
  f.now+=std::chrono::seconds(1);ASSERT_EQ(hw.read(rclcpp::Time(0),rclcpp::Duration(0,0)),RT::OK);EXPECT_DOUBLE_EQ(si[3].get_optional().value(),0);EXPECT_DOUBLE_EQ(si[4].get_optional().value(),1);
  ASSERT_EQ(hw.on_deactivate(state),CB::SUCCESS);EXPECT_EQ(f.tx.size(),54u);
  ASSERT_EQ(hw.on_cleanup(state),CB::SUCCESS);EXPECT_EQ(f.tx.size(),54u);
}

TEST(ReferenceBus, MissingMstFailsWithoutEnableButOptionalRegistersUseConfiguredFallback) {
  Fixture f;auto io=f.io();io.read_register=[](uint8_t,uint8_t,uint32_t &){return false;};
  ReferenceBus missing("unused",axes(),io);EXPECT_FALSE(missing.configure());EXPECT_TRUE(f.tx.empty());EXPECT_FALSE(missing.activate());
  int pm_reads=0,xout_reads=0;
  io.read_register=[&](uint8_t mid,uint8_t reg,uint32_t &raw){if(reg==7){raw=0x40+mid;return true;}if(reg==0x50){++pm_reads;return false;}if(reg==0x51){++xout_reads;raw=bits(4);return true;}return false;};
  ReferenceBus optional("unused",axes(),io);ASSERT_TRUE(optional.configure());EXPECT_EQ(pm_reads,7);EXPECT_EQ(xout_reads,7);EXPECT_DOUBLE_EQ(optional.axes()[0].limits.p,12.5664);EXPECT_DOUBLE_EQ(optional.snapshot()[0].feedback.q,4);
}
TEST(ReferenceBus, WireRegisterTimesOutAfterDoubleQueryAndFiftyMillisecondListen) {
  Fixture f;auto io=f.io();io.read_register={};ReferenceBus bus("unused",axes(),io);
  EXPECT_FALSE(bus.configure());ASSERT_EQ(f.tx.size(),2u);EXPECT_EQ(f.tx[0].id,0x7ffu);
  EXPECT_EQ(f.waits[0],2000);EXPECT_EQ(f.waits[1],2000);
  EXPECT_GE(f.now.time_since_epoch(),std::chrono::milliseconds(54));
  EXPECT_LT(f.now.time_since_epoch(),std::chrono::microseconds(54300));
}

TEST(ReferenceBus, ForwardCalibratedVectorClampsWithoutLegacyAdmission) {
  Fixture f;auto a=axes();std::swap(a[0].motor_id,a[5].motor_id);a[2].calibration={-1,2,.4};
  ReferenceBus bus("unused",a,f.io());ASSERT_TRUE(bus.configure());ASSERT_TRUE(bus.activate());f.tx.clear();
  std::vector<JointCommand> commands(7,JointCommand{0,0,0,0,0});commands[2]={-19.6,-40,125,1.25,-15};
  bus.write(commands);ASSERT_EQ(f.tx.size(),7u);
  for(size_t i=0;i<7;++i)EXPECT_EQ(f.tx[i].id,a[i].motor_id);
  // Joint {-19.6,-40,125,1.25,-15} with a=-2 converts to
  // motor {+10,+20,500,5,+30}: every field reaches full-scale.
  EXPECT_EQ(f.tx[2].data,(Bytes{255,255,255,255,255,255,255,255}));
}
