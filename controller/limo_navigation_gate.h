#ifndef ROSCLAW_LIMO_NAVIGATION_GATE_H
#define ROSCLAW_LIMO_NAVIGATION_GATE_H

#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>

// Evaluated with the same steady clock and mutex as the chassis watchdog.
// The daemon service owns the runtime directory and is its only writer.
class LimoNavigationGate {
 public:
  enum class Decision { wait, prime, allow, release, lost };

  LimoNavigationGate(const std::string& path, uid_t daemon_uid, std::string boot_id)
      : directory_(path.substr(0, path.rfind('/'))),
        filename_(path.substr(path.rfind('/') + 1)),
        daemon_uid_(daemon_uid), boot_id_(std::move(boot_id)) {}

  Decision check() {
    if (lost_) return Decision::lost;
    std::string goal;
    bool stop = false;
    double issued = 0.0;
    const bool current = read_lease(goal, stop, issued);
    if (owner_.empty()) {
      if (!current || stop || goal == retired_ || issued <= last_issued_) return Decision::wait;
      last_issued_ = issued;
      owner_ = goal;
      return Decision::prime;
    }
    if (!current || goal != owner_) {
      lost_ = true;
      return Decision::lost;
    }
    last_issued_ = issued;
    if (stop) {
      retired_.swap(owner_);
      owner_.clear();
      return Decision::release;
    }
    return Decision::allow;
  }

 private:
  bool read_lease(std::string& goal, bool& stop, double& issued) const {
    struct stat metadata;
    const int directory = open(directory_.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (directory < 0) return false;
    const bool trusted_directory = fstat(directory, &metadata) == 0 &&
        metadata.st_uid == daemon_uid_ && (metadata.st_mode & 0022) == 0;
    const int lease = trusted_directory
        ? openat(directory, filename_.c_str(), O_RDONLY | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC)
        : -1;
    close(directory);
    if (lease < 0) return false;
    const bool trusted_lease = fstat(lease, &metadata) == 0 && S_ISREG(metadata.st_mode) &&
        metadata.st_uid == daemon_uid_ && (metadata.st_mode & 0022) == 0;
    char buffer[384];
    const ssize_t size = trusted_lease ? read(lease, buffer, sizeof(buffer)) : -1;
    close(lease);
    if (size <= 0 || size == static_cast<ssize_t>(sizeof(buffer))) return false;

    // Sample after reading the atomic snapshot. A renewal can be published
    // concurrently and may otherwise appear to have a future timestamp.
    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    std::istringstream frame(std::string(buffer, size));
    std::string version, driver, phase, trailing;
    // Never bridge a gap in controller observations. Even a fresh replacement
    // snapshot cannot revive a previously observed lease after its deadline.
    if (!owner_.empty() && now - last_issued_ >= kLeaseSeconds) return false;
    if (!(frame >> version >> driver >> goal >> phase >> issued) || frame >> trailing ||
        version != "v1" || driver != boot_id_ || goal.size() > 200 ||
        (phase != "run" && phase != "stop") ||
        !std::isfinite(issued) || !std::isfinite(now) || issued > now ||
        issued < last_issued_ || now - issued >= kLeaseSeconds) {
      return false;
    }
    stop = phase == "stop";
    return true;
  }

  const std::string directory_;
  const std::string filename_;
  const uid_t daemon_uid_;
  const std::string boot_id_;
  std::string owner_;
  std::string retired_;
  static constexpr double kLeaseSeconds = 0.25;
  double last_issued_ = 0.0;
  bool lost_ = false;
};

#endif
