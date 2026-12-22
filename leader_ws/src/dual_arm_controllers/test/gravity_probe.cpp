// Offline-only probe of the SAME C++ model implementation used by the controller.
#include "dual_arm_controllers/gravity_model.hpp"
#include <array>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
int main(int argc, char ** argv)
{
  if (argc != 2) { std::cerr << "usage: gravity_probe model.urdf < positions.txt\n"; return 2; }
  try {
    std::vector<std::string> names;
    for (int i = 0; i < 6; ++i) { names.push_back("j" + std::to_string(i) + "_joint"); }
    dual_arm_controllers::GravityModel model(argv[1], names);
    std::cout << std::setprecision(17);
    std::array<double, 6> q{}, g{};
    while (std::cin >> q[0]) {
      for (std::size_t i = 1; i < q.size(); ++i) {
        if (!(std::cin >> q[i])) { std::cerr << "incomplete sample\n"; return 2; }
      }
      model.compute(q.data(), g.data());
      for (std::size_t i = 0; i < g.size(); ++i) { std::cout << (i ? " " : "") << g[i]; }
      std::cout << '\n';
    }
    return 0;
  } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 1; }
}
