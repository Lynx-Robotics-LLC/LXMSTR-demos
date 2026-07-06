#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <functional>
#include <iostream>
#include <thread>
#include <vector>

#include <lxmaster/lxmaster.hpp>

static std::atomic<bool> g_interrupted{false};

constexpr double  kFrequencyHz             = 1.0;
constexpr int     kCyclesPerPhase          = 5;
constexpr int32_t kPositionAmplitudeCounts = 50000;
constexpr int32_t kVelocityAmplitudeCntsSec = 100000;
constexpr int32_t kTorqueAmplitudePerMille = 50;
constexpr double  kSettleSeconds           = 0.5;
constexpr double  kTwoPi                   = 6.283185307179586;

using TimePoint = std::chrono::steady_clock::time_point;

static double elapsedS(TimePoint now, TimePoint start) {
  return std::chrono::duration<double>(now - start).count();
}

/** Run `command` each EtherCAT cycle for `duration` seconds. Returns false if interrupted. */
static bool runPhase(lxmaster::EcNetwork& net, double duration,
                     const std::function<void(TimePoint, TimePoint)>& command) {
  const auto period = std::chrono::nanoseconds(net.cycleTimeNs());
  const auto start  = std::chrono::steady_clock::now();
  while (net.isRunning() && !g_interrupted) {
    const auto now = std::chrono::steady_clock::now();
    if (elapsedS(now, start) >= duration) break;
    command(now, start);
    std::this_thread::sleep_for(period);
  }
  return net.isRunning() && !g_interrupted;
}

/** Idle for `seconds` so the drive settles before switching operating mode. */
static void settle(lxmaster::EcNetwork& net, double seconds) {
  const auto period = std::chrono::nanoseconds(net.cycleTimeNs());
  const auto start  = std::chrono::steady_clock::now();
  while (net.isRunning() && !g_interrupted) {
    if (elapsedS(std::chrono::steady_clock::now(), start) >= seconds) break;
    std::this_thread::sleep_for(period);
  }
}

int main() {
  signal(SIGINT,  [](int){ g_interrupted = true; });
  signal(SIGTERM, [](int){ g_interrupted = true; });

  // --- 1. Config & prepare ---
  lxmaster::NetworkConfig cfg = lxmaster::NetworkConfig::defaults();
  cfg.eni.eni_path = "/home/user/myenifolder/myenifile.xml";

  lxmaster::EcNetwork net(cfg);
  if (!net.prepare()) { std::cerr << "prepare failed: " << net.lastError() << "\n"; return 1; }

  std::vector<lxmaster::Axis*> axes = net.axes();
  if (axes.empty()) { std::cerr << "No motion axes in ENI.\n"; return 1; }

  // --- 2. Configure axes ---
  for (lxmaster::Axis* ax : axes) {
    ax->setDriveMode(lxmaster::DriveOpMode::Csp);
    ax->configure();
  }
  lxmaster::Axis* drive = axes.front();

  // --- 3. Start ---
  if (!net.start()) { std::cerr << "start failed: " << net.lastError() << "\n"; return 1; }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const int32_t home   = drive->actualPosition();
  const double  phaseS = kCyclesPerPhase / kFrequencyHz;

  // Phase 1: CSP — sinusoidal position around home
  drive->setDriveMode(lxmaster::DriveOpMode::Csp);
  drive->moveTo(home);
  runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->moveTo(home + static_cast<int32_t>(0.5 * kPositionAmplitudeCounts * (std::cos(wt) - 1.0)));
  });

  // Phase 2: CSV — sinusoidal velocity (starts and ends at zero)
  drive->moveTo(home);
  settle(net, kSettleSeconds);
  drive->setDriveMode(lxmaster::DriveOpMode::Csv);
  drive->moveAtVelocity(0);
  runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->moveAtVelocity(static_cast<int32_t>(kVelocityAmplitudeCntsSec * std::sin(wt)));
  });

  // Phase 3: CST — sinusoidal torque (starts and ends at zero)
  drive->moveAtVelocity(0);
  settle(net, kSettleSeconds);
  drive->setDriveMode(lxmaster::DriveOpMode::Cst);
  drive->applyTorque(0);
  runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->applyTorque(static_cast<int32_t>(kTorqueAmplitudePerMille * std::sin(wt)));
  });

  // --- 4. Stop ---
  drive->applyTorque(0);
  drive->moveAtVelocity(0);
  net.stop();
  return 0;
}
