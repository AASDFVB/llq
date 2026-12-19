#include "dual_arm_controllers/gravity_model.hpp"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <cmath>
#include <set>
#include <stdexcept>

namespace dual_arm_controllers
{
struct GravityModel::Impl
{
  pinocchio::Model model;
  std::unique_ptr<pinocchio::Data> data;
  Eigen::VectorXd q;
  struct Mapping { int q, v, nq; };
  std::vector<Mapping> mapping;
};
GravityModel::GravityModel(const std::string & path, const std::vector<std::string> & names)
: impl_(std::make_unique<Impl>())
{
  pinocchio::urdf::buildModel(path, impl_->model);
  auto & model = impl_->model;
  if (names.empty() || model.nv != static_cast<int>(names.size())) {
    throw std::invalid_argument("Model must contain exactly the configured actuated joints");
  }
  std::set<std::string> unique;
  for (const auto & name : names) {
    if (!unique.insert(name).second || !model.existJointName(name)) {
      throw std::invalid_argument("Duplicate or missing model joint: " + name);
    }
    const auto & joint = model.joints[model.getJointId(name)];
    if (joint.nv() != 1 || (joint.nq() != 1 && joint.nq() != 2)) {
      throw std::invalid_argument("Only scalar or continuous revolute joints supported: " + name);
    }
    impl_->mapping.push_back({joint.idx_q(), joint.idx_v(), joint.nq()});
  }
  impl_->data = std::make_unique<pinocchio::Data>(model);
  impl_->q = pinocchio::neutral(model);
}
GravityModel::~GravityModel() = default;
void GravityModel::compute(const double * positions, double * gravity)
{
  for (std::size_t i = 0; i < impl_->mapping.size(); ++i) {
    const auto & m = impl_->mapping[i];
    if (m.nq == 2) {
      impl_->q[m.q] = std::cos(positions[i]);
      impl_->q[m.q + 1] = std::sin(positions[i]);
    } else {
      impl_->q[m.q] = positions[i];
    }
  }
  const auto & g = pinocchio::computeGeneralizedGravity(impl_->model, *impl_->data, impl_->q);
  for (std::size_t i = 0; i < impl_->mapping.size(); ++i) {
    gravity[i] = g[impl_->mapping[i].v];
  }
}
}  // namespace dual_arm_controllers
