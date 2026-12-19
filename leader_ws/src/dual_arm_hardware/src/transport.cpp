#include "dual_arm_hardware/transport.hpp"
#include "dual_arm_hardware/device_identity.hpp"
#include <filesystem>
#include <fstream>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <termios.h>
#include <cerrno>
#include <cstring>
#include <rclcpp/rclcpp.hpp>

namespace dual_arm_hardware {
using Clock=std::chrono::steady_clock;
uint32_t health_failures(const Sample &s,const AxisConfig &a,double timeout,Clock::time_point now,bool require_enabled) {
  if(!s.received)return HealthMissing;
  const auto &f=s.feedback;const double q=a.calibration.position(f.q);
  uint32_t reason=0;
  if(now<s.stamp)reason|=HealthFuture;
  if(!(std::chrono::duration<double>(now-s.stamp).count()<=timeout))reason|=HealthStale;
  if(!(require_enabled ? f.error==1 : (f.error==0 || f.error==1)))reason|=HealthError;
  if(f.motor_id!=a.motor_id)reason|=HealthId;
  if(!std::isfinite(q)||!std::isfinite(f.dq)||!std::isfinite(f.tau))reason|=HealthNonfinite;
  if(std::isfinite(q) && !(q>=a.lower-std::abs(a.calibration.scale)*2*a.limits.p/65535.0 && q<=a.upper+std::abs(a.calibration.scale)*2*a.limits.p/65535.0))reason|=HealthBounds;
  return reason;
}
bool healthy(const Sample &s,const AxisConfig &a,double timeout,Clock::time_point now,bool require_enabled,bool allow_stale) {
  const auto failures=health_failures(s,a,timeout,now,require_enabled);
  return (failures & ~(allow_stale?uint32_t(HealthStale):0u))==0;
}
struct AsyncTransport::Impl {
  std::string type,device;int bitrate;std::vector<AxisConfig> axes;double timeout;bool reference_runtime;
  mutable std::mutex mutex;std::condition_variable cv;std::thread worker;
  std::vector<Sample> samples;std::vector<JointCommand> latest;
  std::atomic<bool> quit{false},bad{false};
  Clock::time_point command_stamp{}, enabled_deadline{}, claim_deadline{};
  bool claimed=false,runtime_ready=false;
  bool ready=false,opened=false,active=false,command_dirty=false,safety_required=false;
  uint64_t sent_frames=0, generation=0;
  std::unique_ptr<MockTransmitTrace> mock_trace;
  std::vector<JointCommand> pending;
  size_t pending_index=0;
  uint64_t pending_generation=0;
  Clock::time_point next_normal_send{};
  static constexpr auto axis_spacing=std::chrono::microseconds(400);
  TrafficSnapshot traffic{};
  FaultSnapshot first_fault{};bool fault_logged=false;
  AxisTraffic traffic_at(size_t i,Clock::time_point now) const {
    auto out=traffic.axes[i];
    if(out.healthy_rx_frames){
      out.healthy_rx_age_s=std::max(0.0,std::chrono::duration<double>(now-out.last_healthy_rx).count());
      out.max_healthy_rx_gap_s=std::max(out.max_healthy_rx_gap_s,out.healthy_rx_age_s);
    }
    return out;
  }
  void capture(FaultCause cause,Clock::time_point now,size_t incoming_index=7,const Sample *incoming=nullptr){
    if(first_fault.captured)return;
    auto &f=first_fault;f.captured=true;f.cause=cause;f.at=now;f.io=bad.load();
    f.require_enabled=active && now>enabled_deadline;f.command_age=std::chrono::duration<double>(now-command_stamp).count();f.timeout=timeout;
    f.count=std::min(axes.size(),f.axes.size());f.feedback_healthy=true;
    f.seen_rx_frames=traffic.seen_rx_frames;f.unknown_can_rx_frames=traffic.unknown_can_rx_frames;
    for(size_t i=0;i<f.count;++i){auto &a=f.axes[i];a.sample=(i==incoming_index && incoming)?*incoming:samples[i];a.failures=health_failures(a.sample,axes[i],timeout,now,f.require_enabled);a.traffic=traffic_at(i,now);if(a.failures)f.feedback_healthy=false;}
  }
  void log_fault(const FaultSnapshot &f){
    const char *cause="external";
    switch(f.cause){case FaultCause::Feedback:cause="feedback";break;case FaultCause::Io:cause="io_or_latched_fault";break;case FaultCause::CommandWatchdog:cause="command_watchdog";break;case FaultCause::ClaimWatchdog:cause="claim_watchdog";break;case FaultCause::CommandRejected:cause="command_rejected";break;default:break;}
    RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),"[hardware_first_fault] cause=%s bad_latched=%d feedback_healthy=%d command_age=%.6f timeout=%.6f require_enabled=%d axes=%zu",cause,f.io,f.feedback_healthy,f.command_age,f.timeout,f.require_enabled,f.count);
    RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),"[hardware_first_fault_traffic] parser_seen_rx_frames=%llu unknown_can_rx_frames=%llu scope=parser_visible_only host_tx=attempts_not_physical_CAN",
      static_cast<unsigned long long>(f.seen_rx_frames),static_cast<unsigned long long>(f.unknown_can_rx_frames));
    for(size_t i=0;i<f.count;++i){const auto &a=axes[i];const auto &s=f.axes[i].sample;const auto r=f.axes[i].failures;
      const auto &t=f.axes[i].traffic;
      RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),"[hardware_first_fault_axis_traffic] %s normal_host_tx_attempts=%llu matched_rx_frames=%llu cache_rx_frames=%llu healthy_rx_frames=%llu rejected_id_rx_frames=%llu unhealthy_rx_frames=%llu max_healthy_rx_gap_s=%.6f healthy_rx_age_s=%.6f",
        a.name.c_str(),static_cast<unsigned long long>(t.normal_host_tx_attempts),static_cast<unsigned long long>(t.matched_rx_frames),static_cast<unsigned long long>(t.cache_rx_frames),static_cast<unsigned long long>(t.healthy_rx_frames),static_cast<unsigned long long>(t.rejected_id_rx_frames),static_cast<unsigned long long>(t.unhealthy_rx_frames),t.max_healthy_rx_gap_s,t.healthy_rx_age_s);
      const double age=s.received?std::chrono::duration<double>(f.at-s.stamp).count():-1.0;
      RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),"[hardware_first_fault_axis] %s expected_id=%u actual_id=%u received=%d error=%u age=%.6f q_motor=%.9f q_joint=%.9f bounds=[%.9f,%.9f] tolerance=%.9f dq_motor=%.6f tau_motor=%.6f temperature=%.1f failed=%d reason=%s%s%s%s%s%s%s%s",
        a.name.c_str(),unsigned(a.motor_id),unsigned(s.feedback.motor_id),s.received,unsigned(s.feedback.error),age,s.feedback.q,a.calibration.position(s.feedback.q),a.lower,a.upper,std::abs(a.calibration.scale)*2*a.limits.p/65535.0,s.feedback.dq,s.feedback.tau,double(s.feedback.temperature),r!=0,
        r?"":"healthy",r&HealthMissing?"missing|":"",r&HealthStale?"stale|":"",r&HealthError?"error|":"",r&HealthId?"id|":"",r&HealthBounds?"bounds|":"",r&HealthNonfinite?"nonfinite|":"",r&HealthFuture?"future_stamp|":"");
    }
  }
  int request=0; // bounded priority special slot: stop/fault supersedes enable
  uint64_t sequence=0,completed=0; bool result=false;
  int fd=-1,lock=-1;SerialParser parser;
  Impl(std::string t,std::string d,int b,std::vector<AxisConfig> a,double ft,bool reference):type(std::move(t)),device(std::move(d)),bitrate(b),axes(std::move(a)),timeout(ft),reference_runtime(reference),samples(axes.size()),latest(axes.size()),pending(axes.size()),pending_index(axes.size()){if(type=="mock")mock_trace=std::make_unique<MockTransmitTrace>();}
  ~Impl(){if(fd>=0)::close(fd);if(lock>=0){flock(lock,LOCK_UN);::close(lock);}}
  bool acquire_lock(const std::string &identity){
    lock=::open(lock_path(identity).c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
    return lock>=0 && flock(lock,LOCK_EX|LOCK_NB)==0;
  }
  bool open_device(){
    if(type=="mock")return true;
    if(type=="damiao") {
      std::error_code ec;auto canonical=std::filesystem::canonical(device,ec);if(ec)return false;
      struct stat st{};if(::stat(canonical.c_str(),&st)<0 || !S_ISCHR(st.st_mode))return false;
      // Walk the kernel tty device ancestry, never trust only a filename or by-id label.
      auto sys=std::filesystem::canonical("/sys/dev/char/"+std::to_string(major(st.st_rdev))+":"+std::to_string(minor(st.st_rdev))+"/device",ec);
      if(ec)return false;
      bool verified=false;
      for(int depth=0;depth<12 && !sys.empty();++depth){std::ifstream v(sys/"idVendor"),p(sys/"idProduct");std::string vid,pid;if(v>>vid && p>>pid){verified=damiao_usb_identity(vid,pid);break;}auto parent=sys.parent_path();if(parent==sys)break;sys=parent;}
      if(!verified)return false;
      if(!acquire_lock(serial_identity(major(st.st_rdev),minor(st.st_rdev))))return false;
      fd=::open(canonical.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC|O_NOFOLLOW); if(fd<0)return false;
      struct stat actual{};if(fstat(fd,&actual)<0 || !S_ISCHR(actual.st_mode) || actual.st_rdev!=st.st_rdev)return false;
      if(ioctl(fd,TIOCEXCL)<0)return false;
      termios t{};if(tcgetattr(fd,&t))return false;cfmakeraw(&t);cfsetispeed(&t,B2000000);cfsetospeed(&t,B2000000);t.c_cflag|=CLOCAL|CREAD;t.c_cc[VMIN]=0;t.c_cc[VTIME]=0;if(tcsetattr(fd,TCSANOW,&t))return false;
      uint8_t index=bitrate==1000000?0:bitrate==500000?3:bitrate==250000?5:7;
      uint8_t b[]{0x55,5,index,0xaa,0x55};if(::write(fd,b,5)!=5)return false;
      // Match the adapter firmware configuration settle time (IO owner only).
      std::this_thread::sleep_for(std::chrono::milliseconds(200));return true;
    }
    fd=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);if(fd<0)return false;
    if(device.size()>=IFNAMSIZ)return false;
    ifreq ifr{};std::strncpy(ifr.ifr_name,device.c_str(),IFNAMSIZ-1);if(ioctl(fd,SIOCGIFINDEX,&ifr)<0)return false;
    struct stat ns{};if(::stat("/proc/self/ns/net",&ns)<0 || !acquire_lock(can_identity(ifr.ifr_ifindex,ns.st_dev,ns.st_ino)))return false;
    sockaddr_can addr{};addr.can_family=AF_CAN;addr.can_ifindex=ifr.ifr_ifindex;
    std::vector<can_filter> filters;for(const auto&a:axes)filters.push_back({a.feedback_id,CAN_SFF_MASK|CAN_EFF_FLAG|CAN_RTR_FLAG});
    if(setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,filters.data(),filters.size()*sizeof(can_filter))<0)return false;
    return bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0;
  }
  bool send(const Frame &f,uint64_t command_generation=0){
    ++sent_frames;
    if(mock_trace){auto &t=*mock_trace;t.entries[t.total%t.capacity]={f,Clock::now(),command_generation};++t.total;t.count=std::min(t.count+1,t.capacity);}
    if(type=="mock")return true;
    if(type=="damiao"){auto b=serial_frame(f);return ::write(fd,b.data(),b.size())==static_cast<ssize_t>(b.size());}
    can_frame c{};c.can_id=f.id;c.can_dlc=8;std::copy(f.data.begin(),f.data.end(),c.data);return ::write(fd,&c,sizeof(c))==sizeof(c);
  }
  bool all_special(uint8_t code){bool ok=true;for(const auto&a:axes)ok=send({a.motor_id,special(code)})&&ok;return ok;}
  bool zero(){bool ok=true;for(const auto&a:axes)ok=send({a.motor_id,mit(0,0,0,0,0,a.limits)})&&ok;return ok;}
  void safe_stop(){runtime_ready=false;active=false;claimed=false;command_dirty=false;pending_index=axes.size();std::fill(latest.begin(),latest.end(),JointCommand{});if(!safety_required)return;bool z=zero();bool d=all_special(0xfd);if(!z||!d)bad=true;else safety_required=false;}
  void accept(const Frame &f){
    ++traffic.seen_rx_frames;bool matched=false;
    for(size_t i=0;i<axes.size();++i)if(f.id==axes[i].feedback_id){
      matched=true;auto fb=decode(f.data,axes[i].limits);const auto now=Clock::now();
      Sample incoming{fb,now,true};const bool good=healthy(incoming,axes[i],timeout,now,active && now>enabled_deadline);
      const bool cache_accepted=fb.motor_id==axes[i].motor_id;
      if(i<traffic.axes.size()){
        auto &t=traffic.axes[i];++t.matched_rx_frames;
        if(cache_accepted)++t.cache_rx_frames;else ++t.rejected_id_rx_frames;
        if(!good)++t.unhealthy_rx_frames;
        if(cache_accepted && good){
          if(t.healthy_rx_frames)t.max_healthy_rx_gap_s=std::max(t.max_healthy_rx_gap_s,std::chrono::duration<double>(now-t.last_healthy_rx).count());
          ++t.healthy_rx_frames;t.last_healthy_rx=now;
        }
      }
      // Include the offending frame's counts before immutable first-fault capture.
      if(active && !good){capture(bad?FaultCause::Io:FaultCause::Feedback,now,i,&incoming);bad=true;}
      if(cache_accepted)samples[i]=incoming; // Preserve original cache admission, including ERR8.
    }
    if(!matched)++traffic.unknown_can_rx_frames;
  }
  void receive(){
    if(type=="mock")return;
    // At most 128 frames/2048 serial bytes each cycle; malformed input cannot starve safety.
    if(type=="damiao"){
      uint8_t b[2048];auto n=::read(fd,b,sizeof(b));if(n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR)bad=true;
      for(ssize_t i=0;i<n;++i){Frame f;if(parser.push(b[i],f))accept(f);}return;
    }
    for(int i=0;i<128;++i){can_frame c{};auto n=::read(fd,&c,sizeof(c));if(n<0){if(errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)bad=true;break;}if(n==0)break;if(n!=sizeof(c)){bad=true;break;}if(c.can_dlc!=8 || (c.can_id&(CAN_EFF_FLAG|CAN_RTR_FLAG|CAN_ERR_FLAG)))continue;Frame f;f.id=c.can_id;std::copy_n(c.data,8,f.data.begin());accept(f);}
  }
  bool all_healthy(Clock::time_point now,bool runtime=false){for(size_t i=0;i<axes.size();++i)if(!healthy(samples[i],axes[i],timeout,now,active && now>enabled_deadline,runtime && runtime_ready && reference_runtime))return false;return true;}
  void run(){
    {std::lock_guard<std::mutex> g(mutex);opened=open_device();ready=true;if(!opened)bad=true;}cv.notify_all();
    if(opened){
      // Startup-only formatting; no normal-cycle strings or diagnostic allocation.
      std::string order;for(size_t n=0;n<axes.size();++n){if(!order.empty())order+="->";order+=std::to_string(axes[reference_runtime?n:axes.size()-1-n].motor_id);}
      if(reference_runtime)RCLCPP_WARN(rclcpp::get_logger("LeaderTransport"),"[hardware_reference_runtime] startup_feedback=strict runtime_stale=allowed_cached missing_future_err_id_nonfinite_bounds=failstop command_claim_watchdogs=enabled kp_kd=configured");
      RCLCPP_INFO(rclcpp::get_logger("LeaderTransport"),"[hardware_normal_order] version=%s ids=%s axis_spacing_us=%d safety_order=configured_forward host_write_only",reference_runtime?"reference-forward-continuous-v1":"reverse-index-v1",order.c_str(),reference_runtime?0:400);
    }
    auto last=Clock::now();
    while(!quit){
      std::unique_lock<std::mutex> g(mutex);
      auto now=Clock::now();double dt=std::min(0.02,std::chrono::duration<double>(now-last).count());last=now;
      if(opened && type=="mock")for(size_t i=0;i<axes.size();++i){auto &s=samples[i];auto &f=s.feedback;if(!s.received){f.q=-axes[i].calibration.offset/(axes[i].calibration.direction*axes[i].calibration.scale);f.motor_id=axes[i].motor_id;}const auto &c=axes[i].calibration;const auto &cmd=latest[i];f.tau=active?c.motor_effort(cmd.effort+cmd.kp*(cmd.position-c.position(f.q))+cmd.kd*(cmd.velocity-c.velocity(f.dq))):0;f.dq+=(f.tau-1.5*f.dq)*dt;f.q+=f.dq*dt;f.error=active?1:0;s.stamp=now;s.received=true;}
      if(opened)receive();
      const auto checked_at=Clock::now();
      if(active && (bad || !all_healthy(checked_at,true) || (claimed ? std::chrono::duration<double>(checked_at-command_stamp).count()>timeout : checked_at>claim_deadline))){
        capture(bad?FaultCause::Io:(!all_healthy(checked_at,true)?FaultCause::Feedback:(claimed?FaultCause::CommandWatchdog:FaultCause::ClaimWatchdog)),checked_at);
        bad=true;safe_stop();
      }
      if(request){int r=request;auto seq=sequence;request=0;result=false;
        if(r==2){safe_stop();result=!bad;}
        else if(r==1 && !bad && opened){
          // New activation observation window, including probe/enable RX.
          traffic=TrafficSnapshot{};
          // Invalidate cached feedback, then bounded zero-MIT probe before FC.
          for(auto&s:samples)s.received=false;
          safety_required=true;bool probe=zero();g.unlock();
          auto until=Clock::now()+std::chrono::duration<double>(timeout);
          for(int attempt=0;attempt<100 && Clock::now()<until && !quit;++attempt){
            {std::lock_guard<std::mutex> q(mutex);if(request==2 || bad)break;if(type=="mock"){for(size_t i=0;i<samples.size();++i){auto&s=samples[i];s.received=true;s.stamp=Clock::now();s.feedback.motor_id=axes[i].motor_id;}}else receive();if(all_healthy(Clock::now()))break;}
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
          }
          g.lock();
          if(probe && !bad && request!=2 && all_healthy(Clock::now())){
            result=all_special(0xfc);active=result;claimed=false;command_dirty=false;
            for(auto&s:samples)s.received=false;
            if(result)result=zero(); // Exactly one post-FC zero vector, no periodic replay.
            enabled_deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout));
            bool confirmed=false;
            while(result && !quit && !bad && request!=2 && Clock::now()<enabled_deadline){
              if(type=="mock"){for(size_t i=0;i<samples.size();++i){auto&s=samples[i];s.received=true;s.stamp=Clock::now();s.feedback.error=1;s.feedback.motor_id=axes[i].motor_id;}}
              else receive();
              confirmed=true;for(size_t i=0;i<samples.size();++i)if(!healthy(samples[i],axes[i],timeout,Clock::now(),true))confirmed=false;
              if(confirmed)break;
              cv.wait_for(g,std::chrono::milliseconds(2),[&]{return quit.load()||bad.load()||request==2;});
            }
            result=result&&confirmed&&!quit&&!bad&&request!=2;
            if(result){runtime_ready=true;enabled_deadline=Clock::now();command_stamp=Clock::now();claim_deadline=Clock::now()+std::chrono::seconds(2);}
          }
          if(!result){
            const auto failed_at=Clock::now();
            RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),
              "Activation failed: probe_sent=%d io_fault=%d active=%d stop_pending=%d; per-axis feedback follows",
              probe,bad.load(),active,request==2);
            for(size_t i=0;i<axes.size();++i){
              const auto &a=axes[i];const auto &s=samples[i];
              const double age=s.received?std::chrono::duration<double>(failed_at-s.stamp).count():-1.0;
              RCLCPP_ERROR(rclcpp::get_logger("LeaderTransport"),
                "%s expected_id=%u received=%d actual_id=%u error=%u age=%.6f q_joint=%.6f bounds=[%.6f,%.6f] dq_motor=%.6f tau_motor=%.6f",
                a.name.c_str(),unsigned(a.motor_id),s.received,unsigned(s.feedback.motor_id),
                unsigned(s.feedback.error),age,a.calibration.position(s.feedback.q),a.lower,a.upper,
                s.feedback.dq,s.feedback.tau);
            }
            bad=true;safe_stop();
          }
        }
        completed=seq;cv.notify_all();
      }
      // Finish the immutable bounded snapshot before adopting the newest submit:
      // fast writers cannot repeatedly reset the cursor and starve the tail axes.
      if(active && !bad && !quit && request!=2){
        if(pending_index==axes.size() && command_dirty){
          std::copy(latest.begin(),latest.end(),pending.begin());
          pending_generation=generation;pending_index=0;command_dirty=false;
        }
        while(pending_index<axes.size() && (reference_runtime || Clock::now()>=next_normal_send)){
          const auto i=reference_runtime?pending_index:axes.size()-1-pending_index;const auto &a=axes[i];const auto &c=pending[i];
          if(!bad && !quit){
            if(i<traffic.axes.size())++traffic.axes[i].normal_host_tx_attempts;
            if(!send({a.motor_id,mit(a.calibration.motor_position(c.position),a.calibration.motor_velocity(c.velocity),a.calibration.motor_gain(c.kp),a.calibration.motor_gain(c.kd),a.calibration.motor_effort(c.effort),a.limits)},pending_generation))bad=true;
          }
          ++pending_index;
          // Schedule from completion, never catch up late deadlines in a burst.
          // This deadline also applies across consecutive generations.
          next_normal_send=Clock::now()+axis_spacing;
          if(bad){capture(FaultCause::Io,Clock::now());safe_stop();}
          if(!reference_runtime || bad || quit || request==2)break;
        }
      }
      if(first_fault.captured && !fault_logged){
        // Capture precedes stop; formatting and logger work follow stop and mutex release.
        const auto evidence=first_fault;fault_logged=true;g.unlock();log_fault(evidence);g.lock();
      }
      if(active && (pending_index<axes.size() || command_dirty)){
        // Dirty is deliberately NOT a predicate here: new submits coalesce but
        // cannot spin the worker or advance the next axis deadline. wait releases
        // the mutex, so stop/fault/quit interrupt pacing immediately.
        cv.wait_until(g,std::min(next_normal_send,Clock::now()+std::chrono::milliseconds(2)),[&]{return quit.load()||request!=0||bad.load();});
      }else{
        cv.wait_for(g,std::chrono::milliseconds(2),[&]{return quit.load()||request!=0||command_dirty;});
      }
    }
    std::lock_guard<std::mutex> g(mutex);if(opened)safe_stop();
    // Device ownership and lock are released by the IO owner, never controller callbacks.
    if(fd>=0){::close(fd);fd=-1;}if(lock>=0){flock(lock,LOCK_UN);::close(lock);lock=-1;}
  }
  bool special_request(int r){std::unique_lock<std::mutex> g(mutex);if(!worker.joinable())return false;if(request==2&&r==1)return false;request=r;auto s=++sequence;cv.notify_all();if(!cv.wait_for(g,std::chrono::seconds(1),[&]{return completed>=s || quit.load();})){bad=true;request=2;cv.notify_all();return false;}return result;}
};
AsyncTransport::AsyncTransport(std::string t,std::string d,int b,std::vector<AxisConfig>a,double ft,bool reference):impl_(std::make_unique<Impl>(std::move(t),std::move(d),b,std::move(a),ft,reference)){if(reference && impl_->type!="mock" && impl_->type!="socketcan")throw std::invalid_argument("reference_runtime requires mock or socketcan");}
AsyncTransport::~AsyncTransport(){stop();}
bool AsyncTransport::start(){auto&p=*impl_;p.worker=std::thread([&p]{p.run();});std::unique_lock<std::mutex>g(p.mutex);p.cv.wait(g,[&]{return p.ready;});return p.opened;}
bool AsyncTransport::activate(){return impl_->special_request(1);}
bool AsyncTransport::deactivate(){return impl_->special_request(2);}
bool AsyncTransport::claim_commands(){auto&p=*impl_;std::lock_guard<std::mutex>g(p.mutex);if(!p.active||p.bad||Clock::now()>p.claim_deadline)return false;p.claimed=true;p.command_stamp=Clock::now();return true;}
void AsyncTransport::stop(){auto&p=*impl_;p.quit=true;p.cv.notify_all();if(p.worker.joinable())p.worker.join();}
void AsyncTransport::fault(){auto&p=*impl_;p.bad=true;std::lock_guard<std::mutex>g(p.mutex);p.request=2;++p.sequence;p.cv.notify_all();}
bool AsyncTransport::failed()const{return impl_->bad;}
uint64_t AsyncTransport::transmitted_frames()const{std::lock_guard<std::mutex>g(impl_->mutex);return impl_->sent_frames;}
bool AsyncTransport::submit(const std::vector<JointCommand>&v){
  auto&p=*impl_;std::lock_guard<std::mutex>g(p.mutex);
  if(p.bad||!p.active||!p.claimed)return false;
  auto reject=[&]{p.bad=true;p.request=2;++p.sequence;p.cv.notify_all();return false;};
  if(v.size()!=p.axes.size())return reject();
  const auto now=Clock::now();
  for(size_t i=0;i<v.size();++i){
    const auto &cmd=v[i];const auto &a=p.axes[i];const auto &c=a.calibration;
    if(!healthy(p.samples[i],a,p.timeout,now,true,p.reference_runtime && p.runtime_ready))return reject();
    const double qm=c.motor_position(cmd.position),vm=c.motor_velocity(cmd.velocity);
    const double kpm=c.motor_gain(cmd.kp),kdm=c.motor_gain(cmd.kd),tm=c.motor_effort(cmd.effort);
    const double estimated=cmd.effort+cmd.kp*(cmd.position-c.position(p.samples[i].feedback.q))+
      cmd.kd*(cmd.velocity-c.velocity(p.samples[i].feedback.dq));
    if(!std::isfinite(cmd.position)||!std::isfinite(cmd.velocity)||!std::isfinite(cmd.kp)||
       !std::isfinite(cmd.kd)||!std::isfinite(cmd.effort)||cmd.kp<0||cmd.kd<0||
       !std::isfinite(qm)||std::abs(qm)>a.limits.p||
       cmd.position<a.lower-std::abs(c.scale)*2*a.limits.p/65535.0||
       cmd.position>a.upper+std::abs(c.scale)*2*a.limits.p/65535.0||
       !std::isfinite(vm)||std::abs(vm)>a.limits.v||!std::isfinite(kpm)||kpm>kMotorKpMax||
       !std::isfinite(kdm)||kdm>kMotorKdMax||!std::isfinite(tm)||std::abs(tm)>a.limits.t||
       std::abs(cmd.effort)>a.effort_limit||!std::isfinite(estimated)||std::abs(estimated)>a.effort_limit)
      return reject();
    // Also budget the actual representable wire command; zero q/v/tau are
    // not exact MIT codes, and calibration can amplify their quantization.
    const auto wire=mit(qm,vm,kpm,kdm,tm,a.limits);
    const double qp=dequantize((wire[0]<<8)|wire[1],-a.limits.p,a.limits.p,16);
    const double vp=dequantize((wire[2]<<4)|(wire[3]>>4),-a.limits.v,a.limits.v,12);
    const double pk=dequantize(((wire[3]&15)<<8)|wire[4],0,kMotorKpMax,12);
    const double dk=dequantize((wire[5]<<4)|(wire[6]>>4),0,kMotorKdMax,12);
    const double ff=dequantize(((wire[6]&15)<<8)|wire[7],-a.limits.t,a.limits.t,12);
    const double encoded_estimate=c.effort(ff+pk*(qp-p.samples[i].feedback.q)+dk*(vp-p.samples[i].feedback.dq));
    if(!std::isfinite(encoded_estimate)||std::abs(encoded_estimate)>a.effort_limit)return reject();
  }
  std::copy(v.begin(),v.end(),p.latest.begin());++p.generation;p.command_dirty=true;p.command_stamp=now;p.cv.notify_all();return true;
}
std::vector<Sample> AsyncTransport::snapshot()const{std::lock_guard<std::mutex>g(impl_->mutex);return impl_->samples;}
MockTransmitTrace AsyncTransport::mock_transmit_trace()const{
  auto &p=*impl_;std::lock_guard<std::mutex>g(p.mutex);MockTransmitTrace out;
  if(!p.mock_trace)return out;
  const auto &t=*p.mock_trace;out.count=t.count;out.total=t.total;
  const auto first=t.total-t.count;
  for(size_t i=0;i<t.count;++i)out.entries[i]=t.entries[(first+i)%t.capacity];
  return out;
}
TrafficSnapshot AsyncTransport::traffic_snapshot()const{
  auto &p=*impl_;std::lock_guard<std::mutex>g(p.mutex);auto out=p.traffic;const auto now=Clock::now();
  for(size_t i=0;i<std::min(p.axes.size(),out.axes.size());++i)out.axes[i]=p.traffic_at(i,now);
  return out;
}
FaultSnapshot AsyncTransport::first_fault_snapshot()const{std::lock_guard<std::mutex>g(impl_->mutex);return impl_->first_fault;}
bool AsyncTransport::receive_mock_frame(const Frame &frame){auto &p=*impl_;std::lock_guard<std::mutex>g(p.mutex);if(p.type!="mock")return false;p.accept(frame);p.cv.notify_all();return true;}
} // namespace dual_arm_hardware
