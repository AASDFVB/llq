#pragma once
#include "dual_arm_hardware/transport.hpp"
#include <functional>

namespace dual_arm_hardware {
// Synchronous reference runtime. No worker, replay, watchdog, or fault latch.
// IO callbacks are a host-only seam; default construction owns a SocketCAN fd
// and the same kernel-device identity lock as AsyncTransport.
class ReferenceBus {
 public:
  using Clock = std::chrono::steady_clock;
  struct IO {
    std::function<bool(Frame &)> receive;
    std::function<bool(const Frame &)> send;
    std::function<Clock::time_point()> now;
    std::function<void(std::chrono::microseconds)> wait;
    std::function<bool(uint8_t,uint8_t,uint32_t &)> read_register;
  };
  ReferenceBus(std::string device, std::vector<AxisConfig> axes, IO io = {});
  ~ReferenceBus();
  bool configure(); // registers only; never enables
  bool activate();  // explicit lifecycle request: drain, FB, 50ms, FC, 50ms, drain
  bool deactivate(); // five zero MIT rounds with 5ms waits, then FD
  void read();
  void write(const std::vector<JointCommand> &commands);
  std::vector<Sample> snapshot() const;
  const std::vector<AxisConfig> &axes() const { return axes_; }
 private:
  bool open();
  bool read_register(uint8_t mid,uint8_t rid,uint32_t &raw);
  void drain();
  void send_special(uint8_t code);
  std::string device_;
  std::vector<AxisConfig> axes_;
  std::vector<Sample> samples_;
  std::vector<double> pm_to_xout_;
  IO io_;
  int fd_{-1},lock_{-1};
  bool injected_{false},configured_{false},active_{false};
};
} // namespace dual_arm_hardware
