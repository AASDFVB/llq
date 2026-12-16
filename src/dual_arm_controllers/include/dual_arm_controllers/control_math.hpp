#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace dual_arm_controllers
{
constexpr std::size_t kJoints = 7;
using AxisValues = std::array<double, kJoints>;

struct ControlParameters
{
  AxisValues gravity_gains{}, gravity_gains_negative{}, gravity_phase{};
  AxisValues kp{}, kd{0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2};
  AxisValues effort_limits{};
  double ramp_seconds{4.0};
  double feedback_timeout{0.1};
  bool reference_runtime{false};
};

inline void validate_parameters(const ControlParameters & p)
{
  if (!std::isfinite(p.ramp_seconds) || p.ramp_seconds < 0.0 ||
      !std::isfinite(p.feedback_timeout) || p.feedback_timeout <= 0.0) {
    throw std::invalid_argument("Invalid ramp_seconds or feedback_timeout");
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    for (double value : {p.gravity_gains[i], p.gravity_gains_negative[i], p.gravity_phase[i],
                        p.kp[i], p.kd[i], p.effort_limits[i]}) {
      if (!std::isfinite(value)) { throw std::invalid_argument("Nonfinite axis parameter"); }
    }
    if (p.gravity_gains[i] < 0 || p.gravity_gains_negative[i] < 0 ||
        p.kp[i] < 0 || p.kd[i] < 0 || p.effort_limits[i] <= 0) {
      throw std::invalid_argument("Invalid gains or effort limit");
    }
  }
}

// Reference control consumes cached physical values, not diagnostic health. Finite values
// remain an encoding/model representation constraint; failed field reads are not reusable cache.
inline bool reference_feedback_usable(double q, double v, double effort)
{
  return std::isfinite(q) && std::isfinite(v) && std::isfinite(effort);
}

inline bool feedback_valid(double q, double v, double effort, double valid,
                           double age, double error, double temperature, double timeout,
                           bool allow_stale = false)
{
  return std::isfinite(q) && std::isfinite(v) && std::isfinite(effort) && valid == 1.0 &&
         std::isfinite(age) && age >= 0 && (allow_stale || age <= timeout) && error == 1.0 &&
         std::isfinite(temperature);
}

// Phase affects only gravity evaluation, never targets, gain selection or feedback.
inline AxisValues gravity_positions(const ControlParameters & p, const AxisValues & q)
{
  AxisValues result{};
  for (std::size_t i = 0; i < kJoints; ++i) { result[i] = q[i] + p.gravity_phase[i]; }
  return result;
}

inline double blended_gravity_gain(double q, double positive, double negative)
{
  const double positive_weight = std::clamp((q + 0.1) / 0.2, 0.0, 1.0);
  return positive_weight * positive + (1.0 - positive_weight) * negative;
}

struct MitCommand
{
  AxisValues position{}, velocity{}, kp{}, kd{}, effort{};
};

// Fixed-size evidence is constructed only on an exceptional path; no per-cycle formatting.
struct MathDiagnostic
{
  std::size_t axis{kJoints};
  double q{}, v{}, target{}, requested_kp{}, requested_kd{}, actual_kp{}, actual_kd{};
  double ff_raw{}, ff_clamped{}, total{}, effort_limit{}, ramp{}, elapsed{};
};
class CommandException : public std::runtime_error
{
public:
  CommandException(const char * message, const MathDiagnostic & diagnostic)
  : std::runtime_error(message), diagnostic(diagnostic)
  {
    std::snprintf(message_, sizeof(message_),
      "%s axis=%zu q=%.17g v=%.17g target=%.17g requested_kp=%.17g requested_kd=%.17g "
      "actual_kp=%.17g actual_kd=%.17g ff_raw=%.17g ff_clamped=%.17g total=%.17g "
      "effort_limit=%.17g ramp=%.17g elapsed=%.17g",
      message, diagnostic.axis, diagnostic.q, diagnostic.v, diagnostic.target,
      diagnostic.requested_kp, diagnostic.requested_kd, diagnostic.actual_kp, diagnostic.actual_kd,
      diagnostic.ff_raw, diagnostic.ff_clamped, diagnostic.total, diagnostic.effort_limit,
      diagnostic.ramp, diagnostic.elapsed);
  }
  const char * what() const noexcept override { return message_; }
  const MathDiagnostic diagnostic;
private:
  char message_[1024]{};
};

// FF alone is saturated. A PD over-limit is a fault, never hidden by opposing FF.
inline MitCommand gravity_command(const ControlParameters & p, const AxisValues & q,
                                 const AxisValues & v, const AxisValues & gravity,
                                 const AxisValues & target, double elapsed)
{
  if (!std::isfinite(elapsed) || elapsed < 0) { throw std::runtime_error("Invalid ramp time"); }
  MitCommand result;
  result.position = p.reference_runtime ? q : target;
  const double ramp = (p.reference_runtime ? p.ramp_seconds <= 1e-6 : p.ramp_seconds == 0) ? 1.0 :
    std::clamp(elapsed / p.ramp_seconds, 0.0, 1.0);
  for (std::size_t i = 0; i < kJoints; ++i) {
    const double gain = blended_gravity_gain(q[i], p.gravity_gains[i], p.gravity_gains_negative[i]);
    const double ff = ramp * gain * gravity[i];
    if (!std::isfinite(q[i]) || !std::isfinite(v[i]) || !std::isfinite(result.position[i]) ||
        !std::isfinite(gravity[i]) || !std::isfinite(ff)) {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      throw CommandException("Nonfinite MIT input or gravity FF",
        {i, q[i], v[i], target[i], p.kp[i], p.kd[i], ramp*p.kp[i], ramp*p.kd[i],
         ff, nan, nan, p.effort_limits[i], ramp, elapsed});
    }
    result.kp[i] = p.reference_runtime ? p.kp[i] : ramp * p.kp[i];
    result.kd[i] = p.reference_runtime ? p.kd[i] : ramp * p.kd[i];
    result.effort[i] = std::clamp(ff, -p.effort_limits[i], p.effort_limits[i]);
    if (p.reference_runtime) {
      // Reference adds the joint-space soft spring AFTER gravity saturation. Final
      // motor-space MIT effort saturation belongs to hardware, not this joint limit.
      const double over = std::abs(q[i]) - 6.28 - 0.02;
      if (over > 0) {
        result.effort[i] += q[i] > 0 ? -std::min(over * 8.0, 3.0) : std::min(over * 8.0, 3.0);
      }
      if (!std::isfinite(result.effort[i])) {
        throw CommandException("Nonfinite reference MIT effort",
          {i, q[i], v[i], result.position[i], p.kp[i], p.kd[i], result.kp[i], result.kd[i],
           ff, result.effort[i], result.effort[i], p.effort_limits[i], ramp, elapsed});
      }
      continue;  // No reference host-side estimated PD+FF total-torque admission.
    }
    const double total = result.kp[i] * (target[i] - q[i]) - result.kd[i] * v[i] + result.effort[i];
    if (!std::isfinite(total) || std::abs(total) > p.effort_limits[i]) {
      throw CommandException("Estimated total MIT torque exceeds effort limit",
        {i, q[i], v[i], target[i], p.kp[i], p.kd[i], result.kp[i], result.kd[i],
         ff, result.effort[i], total, p.effort_limits[i], ramp, elapsed});
    }
  }
  return result;
}
}  // namespace dual_arm_controllers
