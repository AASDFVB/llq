#include "dual_arm_hardware/leader_system.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <limits>
namespace dual_arm_hardware {
using CB=hardware_interface::CallbackReturn;
namespace {
template<class M> std::string param(const M&m,const std::string&k,const std::string&d){auto i=m.find(k);return i==m.end()?d:i->second;}
double number(const std::string&s){size_t n;double v=std::stod(s,&n);if(n!=s.size()||!std::isfinite(v))throw std::invalid_argument("invalid finite number: "+s);return v;}
uint32_t id(const std::string&s){size_t n;auto v=std::stoul(s,&n,0);if(n!=s.size()||v<1||v>2047)throw std::invalid_argument("invalid standard CAN id");return static_cast<uint32_t>(v);}
}
LeaderSystem::~LeaderSystem()=default;
CB LeaderSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams &params){
  if(SystemInterface::on_init(params)!=CB::SUCCESS)return CB::ERROR;
  const auto &info=params.hardware_info;
  try{
    if(info.joints.size()!=6)throw std::invalid_argument("LeaderSystem requires exactly 6 joints");
    const auto& hp=info.hardware_parameters;
    type_=param(hp,"transport","mock");device_=param(hp,"device","");
    if(type_!="mock"&&type_!="damiao"&&type_!="socketcan")throw std::invalid_argument("invalid transport");
    auto reference=param(hp,"reference_runtime","false");if(reference!="true"&&reference!="false")throw std::invalid_argument("reference_runtime must be true or false");reference_runtime_=reference=="true";
    if(reference_runtime_&&type_!="mock"&&type_!="socketcan")throw std::invalid_argument("reference_runtime requires mock or socketcan");
    auto com=param(hp,"commissioned","false");if(com!="true"&&com!="false")throw std::invalid_argument("commissioned must be true or false");commissioned_=com=="true";
    auto br=number(param(hp,"bitrate","1000000"));if(br!=1000000&&br!=500000&&br!=250000&&br!=125000)throw std::invalid_argument("unsupported bitrate");bitrate_=int(br);
    timeout_=number(param(hp,"feedback_timeout","0.2"));if(timeout_<=0||timeout_>1)throw std::invalid_argument("feedback_timeout must be (0,1]");
    std::set<uint32_t> motors,feedback;std::set<std::string> names;axes_.clear();
    for(size_t i=0;i<info.joints.size();++i){const auto&j=info.joints[i];const auto&p=j.parameters;AxisConfig a;a.name=j.name;
      if(a.name.empty()||!names.insert(a.name).second)throw std::invalid_argument("invalid joint names");
      if(j.command_interfaces.size()!=kCommandInterfaceNames.size())throw std::invalid_argument("requires position velocity kp kd effort commands");
      for(size_t k=0;k<kCommandInterfaceNames.size();++k)if(j.command_interfaces[k].name!=kCommandInterfaceNames[k])throw std::invalid_argument("invalid MIT command interface order");
      a.motor_id=id(param(p,"motor_id",std::to_string(i+1)));a.feedback_id=id(param(p,"feedback_id",std::to_string(0x10+a.motor_id)));
      if(a.motor_id>15||!motors.insert(a.motor_id).second||!feedback.insert(a.feedback_id).second)throw std::invalid_argument("duplicate ids or motor_id >15");
      auto n=[&](const std::string&k,double d){return number(param(p,k,std::to_string(d)));};
      a.limits={n("p_max",12.5664),n("v_max",10),n("t_max",28)};
      a.calibration={n("direction",1),n("scale",1),n("offset",0)};
      a.effort_limit=n("effort_limit",5);a.lower=n("lower",-12.5664);a.upper=n("upper",12.5664);
      if(a.limits.p<=0||a.limits.v<=0||a.limits.t<=0||std::abs(a.calibration.direction)!=1||a.calibration.scale<=0||a.effort_limit<=0||a.lower>=a.upper||a.effort_limit*a.calibration.scale>a.limits.t)throw std::invalid_argument("invalid axis ranges/calibration/effort limit");
      axes_.push_back(a);
    }
    // An outgoing motor ID must not alias a feedback ID on this bus.
    for(auto m:motors)if(feedback.count(m))throw std::invalid_argument("motor and feedback CAN ids overlap");
    states_.assign(6,{});commands_.assign(6,{});for(auto&s:states_)s[4]=std::numeric_limits<double>::infinity();
  }catch(const std::exception&e){RCLCPP_ERROR(rclcpp::get_logger("LeaderSystem"),"configuration rejected: %s",e.what());return CB::ERROR;}
  return CB::SUCCESS;
}
std::vector<hardware_interface::StateInterface> LeaderSystem::export_state_interfaces(){
  static const std::array<std::string,7> names{"position","velocity","effort","valid","feedback_age","error_code","temperature"};
  std::vector<hardware_interface::StateInterface> out;for(size_t i=0;i<axes_.size();++i)for(size_t k=0;k<names.size();++k)out.emplace_back(axes_[i].name,names[k],&states_[i][k]);return out;
}
std::vector<hardware_interface::CommandInterface> LeaderSystem::export_command_interfaces(){
  std::vector<hardware_interface::CommandInterface> out;
  for(size_t i=0;i<axes_.size();++i){
    auto &c=commands_[i];const std::array<double*,5> values{&c.position,&c.velocity,&c.kp,&c.kd,&c.effort};
    for(size_t k=0;k<values.size();++k)out.emplace_back(axes_[i].name,kCommandInterfaceNames[k],values[k]);
  }
  return out;
}
CB LeaderSystem::on_configure(const rclcpp_lifecycle::State&){
  if(faulted_ || (type_!="mock" && device_.empty()))return CB::ERROR;
  if(reference_runtime_){
    if(type_!="socketcan"&&!reference_fixture_){RCLCPP_ERROR(rclcpp::get_logger("LeaderSystem"),"reference runtime production requires socketcan; mock requires injected frame IO");return CB::ERROR;}
    reference_bus_=std::make_unique<ReferenceBus>(device_,axes_,reference_io_);
    if(!reference_bus_->configure()){reference_bus_.reset();return CB::ERROR;}
    return read(rclcpp::Time(0),rclcpp::Duration(0,0))==hardware_interface::return_type::OK?CB::SUCCESS:CB::ERROR;
  }
  io_=std::make_unique<AsyncTransport>(type_,device_,bitrate_,axes_,timeout_,reference_runtime_);if(!io_->start()){faulted_=true;io_.reset();return CB::ERROR;}return CB::SUCCESS;
}
CB LeaderSystem::on_activate(const rclcpp_lifecycle::State&){if(reference_runtime_){if(!reference_bus_||!reference_bus_->activate())return CB::ERROR;active_=true;claimed_=false;for(size_t i=0;i<commands_.size();++i){commands_[i]={};commands_[i].position=states_[i][0];}return CB::SUCCESS;}std::fill(commands_.begin(),commands_.end(),JointCommand{});if(!io_||faulted_||!io_->activate()){faulted_=true;return CB::ERROR;}active_=true;claimed_=false;if(read(rclcpp::Time(0),rclcpp::Duration(0,0))!=hardware_interface::return_type::OK)return CB::ERROR;return CB::SUCCESS;}
CB LeaderSystem::on_deactivate(const rclcpp_lifecycle::State&){if(reference_runtime_){active_=false;claimed_=false;if(reference_bus_)reference_bus_->deactivate();return CB::SUCCESS;}active_=false;std::fill(commands_.begin(),commands_.end(),JointCommand{});if(io_&&!io_->deactivate()){faulted_=true;return CB::ERROR;}return CB::SUCCESS;}
CB LeaderSystem::on_cleanup(const rclcpp_lifecycle::State&){active_=false;reference_bus_.reset();io_.reset();return faulted_?CB::ERROR:CB::SUCCESS;}
CB LeaderSystem::on_shutdown(const rclcpp_lifecycle::State&){active_=false;reference_bus_.reset();io_.reset();return CB::SUCCESS;}
CB LeaderSystem::on_error(const rclcpp_lifecycle::State&){if(reference_runtime_){active_=false;claimed_=false;if(reference_bus_)reference_bus_->deactivate();return CB::SUCCESS;}faulted_=true;active_=false;if(io_)io_->fault();return CB::SUCCESS;}
hardware_interface::return_type LeaderSystem::read(const rclcpp::Time&,const rclcpp::Duration&){
  if(reference_runtime_){
    if(!reference_bus_)return hardware_interface::return_type::ERROR;
    reference_bus_->read();const auto samples=reference_bus_->snapshot();const auto now=reference_io_.now?reference_io_.now():std::chrono::steady_clock::now();
    for(size_t i=0;i<samples.size();++i){const auto &s=samples[i];const auto &f=s.feedback;const auto &c=axes_[i].calibration;auto &v=states_[i];
      v[0]=c.position(f.q);v[1]=c.velocity(f.dq);v[2]=c.effort(f.tau);
      v[4]=s.received?std::max(0.0,std::chrono::duration<double>(now-s.stamp).count()):std::numeric_limits<double>::infinity();
      // Strict observational validity; never gates the reference bus or latches.
      v[3]=s.received&&v[4]<=timeout_&&f.error==1&&std::isfinite(v[0])&&std::isfinite(v[1])&&std::isfinite(v[2])?1:0;
      v[5]=f.error;v[6]=f.temperature;
    }
    return hardware_interface::return_type::OK;
  }
  if(!io_||faulted_){for(auto&v:states_)v[3]=0;return hardware_interface::return_type::ERROR;}
  const auto s=io_->snapshot();const auto now=std::chrono::steady_clock::now();bool good=true;
  for(size_t i=0;i<s.size();++i){auto&v=states_[i];const auto&f=s[i].feedback;const auto&c=axes_[i].calibration;
    v[0]=c.position(f.q);v[1]=c.velocity(f.dq);v[2]=c.effort(f.tau);v[3]=healthy(s[i],axes_[i],timeout_,now,active_,reference_runtime_&&active_)?1:0;v[4]=s[i].received?std::max(0.0,std::chrono::duration<double>(now-s[i].stamp).count()):std::numeric_limits<double>::infinity();v[5]=f.error;v[6]=f.temperature;good=good&&(v[3]==1);
  }
  if(io_->failed()||(active_&&!good)){faulted_=true;for(auto&v:states_)v[3]=0;io_->fault();return hardware_interface::return_type::ERROR;}return hardware_interface::return_type::OK;
}
hardware_interface::return_type LeaderSystem::prepare_command_mode_switch(const std::vector<std::string>&start,const std::vector<std::string>&stop){
  size_t n=0;std::set<std::string> seen;
  for(const auto&key:start)for(const auto&a:axes_)for(const auto *name:kCommandInterfaceNames)if(key==a.name+"/"+name){if(!seen.insert(key).second)return hardware_interface::return_type::ERROR;++n;}
  if(n!=0&&n!=axes_.size()*kCommandInterfaceNames.size())return hardware_interface::return_type::ERROR;
  if(n&&(!active_||faulted_||claimed_))return hardware_interface::return_type::ERROR;
  (void)stop;return hardware_interface::return_type::OK;
}
hardware_interface::return_type LeaderSystem::perform_command_mode_switch(const std::vector<std::string>&start,const std::vector<std::string>&stop){
  bool stopping=false;for(const auto&key:stop)for(const auto&a:axes_)for(const auto *name:kCommandInterfaceNames)if(key==a.name+"/"+name)stopping=true;
  if(reference_runtime_){if(prepare_command_mode_switch(start,stop)!=hardware_interface::return_type::OK)return hardware_interface::return_type::ERROR;if(stopping)claimed_=false;if(!start.empty())claimed_=true;return hardware_interface::return_type::OK;}
  if(stopping&&claimed_){claimed_=false;faulted_=true;std::fill(commands_.begin(),commands_.end(),JointCommand{});if(io_)io_->fault();return hardware_interface::return_type::OK;}
  if(prepare_command_mode_switch(start,stop)!=hardware_interface::return_type::OK)return hardware_interface::return_type::ERROR;
  bool starting=false;for(const auto&key:start)for(const auto&a:axes_)for(const auto *name:kCommandInterfaceNames)if(key==a.name+"/"+name)starting=true;
  if(starting){if(!io_||!io_->claim_commands()){faulted_=true;if(io_)io_->fault();return hardware_interface::return_type::ERROR;}claimed_=true;std::fill(commands_.begin(),commands_.end(),JointCommand{});}
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type LeaderSystem::write(const rclcpp::Time&,const rclcpp::Duration&){if(reference_runtime_){if(!reference_bus_)return hardware_interface::return_type::ERROR;if(active_)reference_bus_->write(commands_);return hardware_interface::return_type::OK;}if(faulted_||!io_)return hardware_interface::return_type::ERROR;if(!active_||!claimed_)return io_->failed()?hardware_interface::return_type::ERROR:hardware_interface::return_type::OK;if(!io_->submit(commands_)){faulted_=true;io_->fault();return hardware_interface::return_type::ERROR;}return hardware_interface::return_type::OK;}
} // namespace dual_arm_hardware
PLUGINLIB_EXPORT_CLASS(dual_arm_hardware::LeaderSystem,hardware_interface::SystemInterface)
