#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

#include <lxmaster/lxmaster.hpp>

static std::atomic<bool> g_interrupted{false};

/* Target torque (0x6071) unit is per-mille of rated torque (1000 = rated). 100 = 10%. */
constexpr int32_t kAmplitudePerMille = 100;
constexpr double  kFrequencyHz       = 0.5;
constexpr int     kCycles            = 5;
constexpr double  kTwoPi             = 6.283185307179586;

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
    ax->setDriveMode(lxmaster::DriveOpMode::Cst);
    ax->configure();
  }
  lxmaster::Axis* drive = axes.front();

  // --- 3. Start ---
  if (!net.start()) { std::cerr << "start failed: " << net.lastError() << "\n"; return 1; }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const auto period   = std::chrono::nanoseconds(net.cycleTimeNs());
  const auto start    = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::duration<double>(kCycles / kFrequencyHz));

  drive->applyTorque(0);
  std::this_thread::sleep_for(period);

  while (net.isRunning() && !g_interrupted) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;

    const double t = std::chrono::duration<double>(now - start).count();
    drive->applyTorque(static_cast<int32_t>(kAmplitudePerMille * std::sin(kTwoPi * kFrequencyHz * t)));
    std::this_thread::sleep_for(period);
  }

  // --- 4. Stop ---
  drive->applyTorque(0);
  net.stop();
  return 0;
}
