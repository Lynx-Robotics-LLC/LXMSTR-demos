#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

#include <lxmaster/lxmaster.hpp>

static std::atomic<bool> g_interrupted{false};

constexpr int32_t kAmplitudeCounts = 50000;
constexpr double  kFrequencyHz     = 1.0;
constexpr int     kNumBits         = 16;
constexpr double  kBitIntervalS    = 1.0;
constexpr double  kTwoPi           = 6.283185307179586;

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

  // --- 2. Configure axis and IO module ---
  for (lxmaster::Axis* ax : axes) {
    ax->setDriveMode(lxmaster::DriveOpMode::Csp);
    ax->configure();
  }
  lxmaster::Axis* drive = axes.front();

  lxmaster::IoModule* io = nullptr;
  for (lxmaster::IoModule* m : net.ioModules()) {
    if (m->digitalOutputCount() >= static_cast<std::size_t>(kNumBits)) { io = m; break; }
  }
  if (!io) { std::cerr << "No IO module with >= " << kNumBits << " digital outputs.\n"; return 1; }
  io->configure();

  // --- 3. Start ---
  if (!net.start()) { std::cerr << "start failed: " << net.lastError() << "\n"; return 1; }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const int32_t home   = drive->actualPosition();
  const auto    period = std::chrono::nanoseconds(net.cycleTimeNs());
  for (int ch = 0; ch < kNumBits; ++ch) io->writeDigital(static_cast<std::size_t>(ch), false);
  drive->moveTo(home);

  // --- 4. Combined loop ---
  const auto start = std::chrono::steady_clock::now();
  int active_bit = -1;

  while (net.isRunning() && !g_interrupted) {
    const auto   now     = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - start).count();
    const int    bit     = static_cast<int>(elapsed / kBitIntervalS);
    if (bit >= kNumBits) break;

    // advance the active output bit once per interval
    if (bit != active_bit) {
      active_bit = bit;
      for (int ch = 0; ch < kNumBits; ++ch) io->writeDigital(static_cast<std::size_t>(ch), false);
      io->writeDigital(static_cast<std::size_t>(bit), true);
      std::cout << "Bit " << bit << " ON\n";
    }

    // send sine position setpoint
    drive->moveTo(home + static_cast<int32_t>(0.5 * kAmplitudeCounts * (std::cos(kTwoPi * kFrequencyHz * elapsed) - 1.0)));
    std::this_thread::sleep_for(period);
  }

  // --- 5. Stop ---
  for (int ch = 0; ch < kNumBits; ++ch) io->writeDigital(static_cast<std::size_t>(ch), false);
  drive->moveTo(home);
  net.stop();
  return 0;
}
