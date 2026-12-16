#pragma once
#include <cstdint>
#include <string>
namespace dual_arm_hardware {
// Pure, testable lock identities; aliases resolve to the same kernel device identity.
inline std::string serial_identity(unsigned major_number,unsigned minor_number) {
  return "serial:"+std::to_string(major_number)+":"+std::to_string(minor_number);
}
inline std::string can_identity(unsigned ifindex,uint64_t netns_device,uint64_t netns_inode) {
  return "socketcan:"+std::to_string(netns_device)+":"+std::to_string(netns_inode)+":"+std::to_string(ifindex);
}
inline bool damiao_usb_identity(const std::string &vid,const std::string &pid) {
  return vid=="2e88" && pid=="4603";
}
} // namespace dual_arm_hardware
