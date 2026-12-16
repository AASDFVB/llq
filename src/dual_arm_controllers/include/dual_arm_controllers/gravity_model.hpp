#pragma once
#include <memory>
#include <string>
#include <vector>

namespace dual_arm_controllers
{
// Owns preallocated Pinocchio workspace. Only the controller update thread may call compute().
class GravityModel
{
public:
  GravityModel(const std::string & path, const std::vector<std::string> & joint_names);
  ~GravityModel();
  GravityModel(const GravityModel &) = delete;
  GravityModel & operator=(const GravityModel &) = delete;
  void compute(const double * positions, double * gravity);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace dual_arm_controllers
