#include "limo_navigation_gate.h"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <unistd.h>

static double steady_now() {
  return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

// An isolated controller consumes a steady fake planner stream. Motion and zero
// are reported to stdout in place of writing a serial frame.
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  LimoNavigationGate navigation(argv[1], getuid(), "test-driver");
  for (std::string source; std::getline(std::cin, source);) {
    auto now = steady_now();
    auto command = navigation.check();
    if (source != "/move_base") {
      std::cout << "blocked " << std::setprecision(16) << now << std::endl;
      continue;
    }
    const char* outcome = "blocked";
    switch (command) {
      case LimoNavigationGate::Decision::prime:
        outcome = "zero";
        break;
      case LimoNavigationGate::Decision::allow:
        outcome = "motion";
        break;
      case LimoNavigationGate::Decision::release:
        outcome = "zero";
        break;
      case LimoNavigationGate::Decision::lost:
        outcome = "latched";
        break;
      case LimoNavigationGate::Decision::wait:
        break;
    }
    std::cout << outcome << " " << std::setprecision(16) << now << std::endl;
  }
}
