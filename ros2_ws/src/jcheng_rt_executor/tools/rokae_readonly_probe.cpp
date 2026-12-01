#include <cstddef>
#include <iostream>
#include <string>

#include "jcheng_rt_executor/rokae_backend.hpp"

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: rokae_readonly_probe <remote_ip> <local_ip>\n";
    return 2;
  }
  jcheng_rt_executor::RokaeBackend backend(argv[1], argv[2]);
  std::string error;
  if (!backend.connect(&error)) {
    std::cerr << "connect failed: " << error << "\n";
    return 1;
  }
  std::cout << backend.diagnostics() << "\n";
  const auto state = backend.state();
  std::cout << "q:";
  for (std::size_t i = 0; i < state.q.size(); ++i) {
    std::cout << ' ' << state.q[i];
  }
  std::cout << "\n";
  backend.disconnect();
  return 0;
}
