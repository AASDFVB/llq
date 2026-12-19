#pragma once
#include <array>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace dual_arm_hardware {
using Bytes = std::array<uint8_t, 8>;
struct Frame { uint32_t id{}; Bytes data{}; };
inline constexpr double kMotorKpMax = 500.0;
inline constexpr double kMotorKdMax = 5.0;
inline constexpr std::array<const char *, 5> kCommandInterfaceNames{
  "position", "velocity", "kp", "kd", "effort"};
struct JointCommand { double position{}, velocity{}, kp{}, kd{}, effort{}; };
struct Limits { double p{12.5664}, v{10}, t{28}; };
struct Feedback { double q{}, dq{}, tau{}, temperature{}; uint8_t error{}, motor_id{}; };
inline uint32_t quantize(double x, double lo, double hi, unsigned bits) {
  if (!std::isfinite(x) || !std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) throw std::invalid_argument("invalid MIT scalar");
  return static_cast<uint32_t>(std::nearbyint((std::clamp(x, lo, hi)-lo)/(hi-lo)*((1u<<bits)-1)));
}
inline double dequantize(uint32_t x, double lo, double hi, unsigned bits) {
  return double(x)/((1u<<bits)-1)*(hi-lo)+lo;
}
inline Bytes mit(double p, double v, double kp, double kd, double tau, Limits l = {}) {
  auto a=quantize(p,-l.p,l.p,16), b=quantize(v,-l.v,l.v,12), c=quantize(kp,0,kMotorKpMax,12), d=quantize(kd,0,kMotorKdMax,12), e=quantize(tau,-l.t,l.t,12);
  return {uint8_t(a>>8),uint8_t(a),uint8_t(b>>4),uint8_t((b<<4)|(c>>8)),uint8_t(c),uint8_t(d>>4),uint8_t((d<<4)|(e>>8)),uint8_t(e)};
}
inline Feedback decode(const Bytes &b, Limits l = {}) {
  return {dequantize((b[1]<<8)|b[2],-l.p,l.p,16), dequantize((b[3]<<4)|(b[4]>>4),-l.v,l.v,12), dequantize(((b[4]&15)<<8)|b[5],-l.t,l.t,12), double(std::max(static_cast<int8_t>(b[6]),static_cast<int8_t>(b[7]))), uint8_t(b[0]>>4),uint8_t(b[0]&15)};
}
inline Bytes special(uint8_t code) { Bytes b; b.fill(255); b[7]=code; return b; }
struct Calibration {
  double direction{1}, scale{1}, offset{};
  double position(double q) const {return direction*scale*q+offset;}
  double velocity(double v) const {return direction*scale*v;}
  double effort(double t) const {return t/(direction*scale);}
  double motor_position(double q) const {return (q-offset)/(direction*scale);}
  double motor_velocity(double v) const {return v/(direction*scale);}
  double motor_gain(double gain) const {const double a=direction*scale;return a*a*gain;}
  double motor_effort(double t) const {return t*direction*scale;}
};
struct AxisConfig {
  std::string name;
  uint32_t motor_id{}, feedback_id{};
  Limits limits;
  Calibration calibration;
  double effort_limit{5}, lower{-12.5664}, upper{12.5664};
};
inline uint8_t crc8(const std::vector<uint8_t>& bytes) {
  uint8_t c=0; for(auto b:bytes) {c^=b; for(int i=0;i<8;++i)c=(c&1)?uint8_t((c>>1)^0x8c):uint8_t(c>>1);} return c;
}
inline std::vector<uint8_t> serial_frame(const Frame &f) {
  std::vector<uint8_t> b{0x55,0xaa,30,3,1,0,0,0,10,0,0,0,0};
  for(int i=0;i<4;++i)b.push_back(uint8_t(f.id>>(8*i)));
  b.insert(b.end(),{0,8,0,0}); b.insert(b.end(),f.data.begin(),f.data.end()); b.push_back(0); b.back()=crc8(b); return b;
}
// Fixed-size streaming parser: no unbounded accumulation on noise or fragmented input.
class SerialParser {
 public:
  bool push(uint8_t byte, Frame &out) {
    if(n_==16) {std::move(buf_.begin()+1,buf_.end(),buf_.begin());n_=15;}
    buf_[n_++]=byte;
    if(n_!=16 || buf_[0]!=0xaa || buf_[1]!=0x11 || buf_[15]!=0x55 || (buf_[2]&15)!=8)return false;
    uint32_t id=0;for(int i=0;i<4;++i)id|=uint32_t(buf_[3+i])<<(8*i);
    if(id>0x7ff)return false;
    out.id=id;std::copy_n(buf_.begin()+7,8,out.data.begin()); n_=0; return true;
  }
 private: std::array<uint8_t,16> buf_{};size_t n_{};
};
inline std::string lock_path(const std::string &device) {
  uint64_t h=14695981039346656037ull;for(unsigned char c:device){h^=c;h*=1099511628211ull;}
  const char* hex="0123456789abcdef";std::string s(16,'0');for(int i=15;i>=0;--i){s[i]=hex[h&15];h>>=4;}
  return "/tmp/dual_arm_leader_"+s+".lock";
}
} // namespace dual_arm_hardware
