#include "dual_arm_hardware/reference_bus.hpp"
#include "dual_arm_hardware/device_identity.hpp"
#include <rclcpp/rclcpp.hpp>
#include <cstring>
#include <thread>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

namespace dual_arm_hardware {
namespace {
float as_float(uint32_t raw) {float f;std::memcpy(&f,&raw,sizeof(f));return f;}
// Reference f2u truncates instead of the legacy codec's nearbyint.
Bytes reference_mit(double p,double v,double kp,double kd,double t,Limits l) {
  auto q=[](double x,double lo,double hi,unsigned bits) {
    // Nonfinite commands cannot be converted to an integer. The controller
    // rejects them; this final encoding fallback does not latch a bus fault.
    if(!std::isfinite(x))x=0;
    return uint32_t((std::clamp(x,lo,hi)-lo)*double((1u<<bits)-1)/(hi-lo));
  };
  const auto a=q(p,-l.p,l.p,16),b=q(v,-l.v,l.v,12),c=q(kp,0,500,12),d=q(kd,0,5,12),e=q(t,-l.t,l.t,12);
  return {uint8_t(a>>8),uint8_t(a),uint8_t(b>>4),uint8_t((b<<4)|(c>>8)),uint8_t(c),uint8_t(d>>4),uint8_t((d<<4)|(e>>8)),uint8_t(e)};
}
}
ReferenceBus::ReferenceBus(std::string device,std::vector<AxisConfig> axes,IO io)
:device_(std::move(device)),axes_(std::move(axes)),samples_(axes_.size()),pm_to_xout_(axes_.size()),io_(std::move(io)) {
  injected_=bool(io_.receive)||bool(io_.send)||bool(io_.read_register)||bool(io_.now)||bool(io_.wait);
  if(!io_.now)io_.now=[]{return Clock::now();};
  if(!io_.wait)io_.wait=[](std::chrono::microseconds d){std::this_thread::sleep_for(d);};
}
ReferenceBus::~ReferenceBus() {
  // Destruction never enables or zeroes hardware. Lifecycle deactivation is explicit.
  if(fd_>=0)::close(fd_);
  if(lock_>=0){::flock(lock_,LOCK_UN);::close(lock_);}
}
bool ReferenceBus::open() {
  if(injected_)return bool(io_.receive)&&bool(io_.send);
  if(device_.size()>=IFNAMSIZ)return false;
  fd_=::socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
  if(fd_<0)return false;
  struct ifreq ifr{};std::strncpy(ifr.ifr_name,device_.c_str(),IFNAMSIZ-1);
  if(::ioctl(fd_,SIOCGIFINDEX,&ifr)<0)return false;
  struct stat ns{};if(::stat("/proc/self/ns/net",&ns)<0)return false;
  const auto path=lock_path(can_identity(ifr.ifr_ifindex,ns.st_dev,ns.st_ino));
  lock_=::open(path.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
  if(lock_<0||::flock(lock_,LOCK_EX|LOCK_NB)<0)return false;
  struct sockaddr_can address{};address.can_family=AF_CAN;address.can_ifindex=ifr.ifr_ifindex;
  if(::bind(fd_,reinterpret_cast<struct sockaddr *>(&address),sizeof(address))<0)return false;
  // Deliberately no CAN_RAW_FILTER: register replies and actual MST may differ
  // from the configured profile's feedback IDs.
  io_.receive=[this](Frame &out){struct can_frame f{};if(::read(fd_,&f,sizeof(f))!=sizeof(f))return false;out.id=f.can_id;std::copy_n(f.data,8,out.data.begin());return true;};
  io_.send=[this](const Frame &frame){struct can_frame f{};f.can_id=frame.id;f.can_dlc=8;std::copy(frame.data.begin(),frame.data.end(),f.data);return ::write(fd_,&f,sizeof(f))==sizeof(f);};
  return true;
}
void ReferenceBus::drain(){Frame f;while(io_.receive(f)) {}}
bool ReferenceBus::read_register(uint8_t mid,uint8_t rid,uint32_t &raw) {
  if(io_.read_register)return io_.read_register(mid,rid,raw);
  drain();
  Frame query{0x7ff,{mid,0,0x33,rid,0,0,0,0}};
  for(int rep=0;rep<2;++rep){io_.send(query);io_.wait(std::chrono::milliseconds(2));}
  const auto deadline=io_.now()+std::chrono::milliseconds(50);
  while(io_.now()<deadline){
    Frame f;
    if(io_.receive(f)){
      if((f.id&0x7ff)!=0x7ff&&f.data[2]==0x33&&f.data[3]==rid&&(f.data[0]&15)==(mid&15)){
        raw=uint32_t(f.data[4])|(uint32_t(f.data[5])<<8)|(uint32_t(f.data[6])<<16)|(uint32_t(f.data[7])<<24);return true;
      }
    }else io_.wait(std::chrono::microseconds(300));
  }
  return false;
}
bool ReferenceBus::configure() {
  if(configured_)return true;
  if(!open())return false;
  for(size_t i=0;i<axes_.size();++i){
    auto &a=axes_[i];uint32_t raw=0;
    if(!read_register(uint8_t(a.motor_id),7,raw))return false;
    const auto previous_id=a.feedback_id;const auto previous=a.limits;
    a.feedback_id=raw&255;
    if(read_register(uint8_t(a.motor_id),0x15,raw))a.limits.p=as_float(raw);
    if(read_register(uint8_t(a.motor_id),0x16,raw))a.limits.v=as_float(raw);
    if(read_register(uint8_t(a.motor_id),0x17,raw))a.limits.t=as_float(raw);
    if(previous_id!=a.feedback_id||previous.p!=a.limits.p||previous.v!=a.limits.v||previous.t!=a.limits.t)
      RCLCPP_WARN(rclcpp::get_logger("ReferenceBus"),"%s actual MST=0x%02x P=%.6g V=%.6g T=%.6g differs from profile; using actual values locally (profile not written)",a.name.c_str(),a.feedback_id,a.limits.p,a.limits.v,a.limits.t);
    uint32_t pm=0,xo=0;const bool ok_pm=read_register(uint8_t(a.motor_id),0x50,pm),ok_xo=read_register(uint8_t(a.motor_id),0x51,xo);
    if(ok_pm&&ok_xo)pm_to_xout_[i]=as_float(xo)-as_float(pm);
    else RCLCPP_WARN(rclcpp::get_logger("ReferenceBus"),"%s P_M/XOUT unavailable; compensation remains zero",a.name.c_str());
    samples_[i].feedback.q=ok_xo?as_float(xo):0;
  }
  RCLCPP_WARN(rclcpp::get_logger("ReferenceBus"),"[hardware_reference_runtime] version=reference-bus-sync-v1 worker=none axis_order=configured_forward startup=registers_only activation=explicit_FB_50ms_FC_50ms feedback_gates=none watchdogs=none write_result=ignored profile_write=none");
  configured_=true;return true;
}
void ReferenceBus::send_special(uint8_t code){for(const auto &a:axes_)io_.send({a.motor_id,special(code)});}
bool ReferenceBus::activate(){
  if(!configured_)return false;
  drain();send_special(0xfb);io_.wait(std::chrono::milliseconds(50));
  send_special(0xfc);io_.wait(std::chrono::milliseconds(50));drain();active_=true;return true;
}
bool ReferenceBus::deactivate(){
  if(!configured_||!active_)return true;
  for(int round=0;round<5;++round){
    for(size_t i=0;i<axes_.size();++i)io_.send({axes_[i].motor_id,reference_mit(samples_[i].feedback.q,0,0,0,0,axes_[i].limits)});
    io_.wait(std::chrono::milliseconds(5));
  }
  send_special(0xfd);active_=false;return true;
}
void ReferenceBus::read(){
  Frame f;
  while(io_.receive(f)){
    // Like reference mst_index_, duplicate MSTs resolve to the last axis.
    for(size_t n=axes_.size();n>0;--n){const size_t i=n-1;if((f.id&0x7ff)!=axes_[i].feedback_id)continue;
      auto feedback=decode(f.data,axes_[i].limits);feedback.q+=pm_to_xout_[i];
      samples_[i]={feedback,io_.now(),true};break;
    }
  }
}
void ReferenceBus::write(const std::vector<JointCommand> &commands){
  if(!active_)return;
  for(size_t i=0;i<axes_.size()&&i<commands.size();++i){const auto &a=axes_[i];const auto &c=a.calibration;const auto &cmd=commands[i];
    io_.send({a.motor_id,reference_mit(c.motor_position(cmd.position),c.motor_velocity(cmd.velocity),c.motor_gain(cmd.kp),c.motor_gain(cmd.kd),c.motor_effort(cmd.effort),a.limits)});
  }
}
std::vector<Sample> ReferenceBus::snapshot() const{return samples_;}
} // namespace dual_arm_hardware
