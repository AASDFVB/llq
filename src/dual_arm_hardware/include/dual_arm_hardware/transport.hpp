#pragma once
#include "dual_arm_hardware/protocol.hpp"
#include <array>
#include <cstdint>
#include <chrono>
#include <memory>
#include <vector>
namespace dual_arm_hardware {
struct Sample { Feedback feedback; std::chrono::steady_clock::time_point stamp{}; bool received{false}; };
enum HealthFailure : uint32_t {
  HealthMissing=1u, HealthStale=2u, HealthError=4u, HealthId=8u,
  HealthBounds=16u, HealthNonfinite=32u, HealthFuture=64u
};
uint32_t health_failures(const Sample &, const AxisConfig &, double,
  std::chrono::steady_clock::time_point, bool require_enabled=false);
enum class FaultCause { None, Feedback, Io, CommandWatchdog, ClaimWatchdog, External, CommandRejected };
// Actual parser-visible frames only; synthetic mock integration is not RX.
// Cache acceptance is the original embedded-ID check, not a health guarantee.
struct AxisTraffic {
  uint64_t normal_host_tx_attempts{0}, matched_rx_frames{0}, cache_rx_frames{0};
  uint64_t healthy_rx_frames{0}, rejected_id_rx_frames{0}, unhealthy_rx_frames{0};
  std::chrono::steady_clock::time_point last_healthy_rx{};
  double max_healthy_rx_gap_s{-1}, healthy_rx_age_s{-1};
};
struct TrafficSnapshot {
  uint64_t seen_rx_frames{0}, unknown_can_rx_frames{0};
  std::array<AxisTraffic,7> axes{};
};
struct FaultAxis { Sample sample; uint32_t failures{0}; AxisTraffic traffic{}; };
// Fixed-size first-event evidence, copied before zero/FD. Config/name lookup uses axis index.
struct FaultSnapshot {
  bool captured{false}, io{false}, feedback_healthy{false}, require_enabled{false};
  FaultCause cause{FaultCause::None};
  std::chrono::steady_clock::time_point at{};
  double command_age{0}, timeout{0};
  size_t count{0}; std::array<FaultAxis,7> axes{};
  uint64_t seen_rx_frames{0}, unknown_can_rx_frames{0};
};
// Bounded observation of the actual IO-owner send seam; allocated only by mock.
struct MockTransmission {
  Frame frame{}; std::chrono::steady_clock::time_point at{}; uint64_t generation{0};
};
struct MockTransmitTrace {
  static constexpr size_t capacity=512;
  std::array<MockTransmission,capacity> entries{};
  size_t count{0}; uint64_t total{0};
};
class AsyncTransport {
 public:
  AsyncTransport(std::string type, std::string device, int bitrate, std::vector<AxisConfig> axes, double timeout, bool reference_runtime=false);
  ~AsyncTransport();
  bool start();
  bool activate();
  bool deactivate();
  bool claim_commands();
  void stop();
  void fault();
  bool failed() const;
  uint64_t transmitted_frames() const;
  bool submit(const std::vector<JointCommand> &commands);
  std::vector<Sample> snapshot() const;
  FaultSnapshot first_fault_snapshot() const;
  TrafficSnapshot traffic_snapshot() const; // locked bounded copy; gaps include current age
  // Host-test seam: enters the real RX accept path; strictly unavailable on real transports.
  bool receive_mock_frame(const Frame &frame);
  MockTransmitTrace mock_transmit_trace() const; // chronological last 512; empty on real IO
 private:
  struct Impl; std::unique_ptr<Impl> impl_;
};
bool healthy(const Sample &sample, const AxisConfig &axis, double timeout, std::chrono::steady_clock::time_point now, bool require_enabled = false, bool allow_stale = false);
} // namespace dual_arm_hardware
