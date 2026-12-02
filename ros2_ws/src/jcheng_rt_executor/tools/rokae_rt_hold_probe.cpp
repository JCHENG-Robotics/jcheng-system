// D16/D41 hardware probe: drive the production RokaeRtBackend through a 1 s
// fixed-position hold, read BackendState, then stop/power off.
// Built only with JCHENG_ENABLE_ROKAE_RT.

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>
#include <thread>

#include "jcheng_rt_executor/rokae_rt_backend.hpp"

namespace {

jcheng_rt_executor::ImpedanceConfig site_config() {
  jcheng_rt_executor::ImpedanceConfig config{};
  config.mode = jcheng_rt_executor::ImpedanceMode::kJointImpedance;
  config.joint_stiffness = {100.0, 100.0, 100.0, 80.0, 80.0, 80.0, 80.0};
  config.has_joint_damping = false;
  config.max_position_deviation_rad = 0.0698;
  config.joint_filter_cutoff_hz = 0.0;
  config.confirmed = true;
  return config;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string robot_ip = argc > 1 ? argv[1] : "192.168.2.161";
  const std::string local_ip = argc > 2 ? argv[2] : "192.168.2.98";
  jcheng_rt_executor::RokaeRtBackend backend(robot_ip, local_ip);
  std::string error;

  if (!backend.configure_impedance(site_config(), &error)) {
    std::cerr << "configure_impedance: " << error << "\n";
    return 2;
  }
  if (!backend.connect(&error)) {
    std::cerr << "connect: " << error << "\n";
    return 3;
  }
  if (!backend.start(&error)) {
    std::cerr << "start: " << error << "\n";
    backend.disconnect();
    return 4;
  }
  const auto s0 = backend.state();
  std::cout << "started valid=" << int(s0.valid_mask) << " q0=";
  for (double value : s0.q) {
    std::cout << " " << value;
  }
  std::cout << "\n";

  std::this_thread::sleep_for(std::chrono::seconds(1));
  const auto s1 = backend.state();
  std::cout << "after 1s valid=" << int(s1.valid_mask)
            << " quality=" << int(s1.quality) << " delta_deg=";
  for (std::size_t i = 0; i < 7; ++i) {
    std::cout << " " << (s1.q[i] - s0.q[i]) * 180.0 / M_PI;
  }
  std::cout << "\n";

  backend.hold(&error);
  backend.stop();
  backend.disconnect();
  std::cout << "diagnostics: " << backend.diagnostics() << "\n";
  return 0;
}
