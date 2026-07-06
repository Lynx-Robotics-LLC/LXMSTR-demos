#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <iostream>
#include <thread>

#include <lxmaster/lxmaster.hpp>

static std::atomic<bool> g_interrupted{false};

constexpr int    kNumBits      = 16;
constexpr double kBitIntervalS = 1.0;

int main() {
  signal(SIGINT,  [](int){ g_interrupted = true; });
  signal(SIGTERM, [](int){ g_interrupted = true; });

  // --- 1. Config & prepare ---
  lxmaster::NetworkConfig cfg = lxmaster::NetworkConfig::defaults();
  cfg.eni.eni_path = "/home/user/myenifolder/myenifile.xml";

  lxmaster::EcNetwork net(cfg);
  if (!net.prepare()) { std::cerr << "prepare failed: " << net.lastError() << "\n"; return 1; }

  // --- 2. Find IO module & configure ---
  lxmaster::IoModule* mod = nullptr;
  for (lxmaster::IoModule* m : net.ioModules()) {
    if (m->digitalOutputCount() >= static_cast<std::size_t>(kNumBits)) { mod = m; break; }
  }
  if (!mod) { std::cerr << "No IO module with >= " << kNumBits << " digital outputs.\n"; return 1; }
  mod->configure();

  // --- 3. Start ---
  if (!net.start()) { std::cerr << "start failed: " << net.lastError() << "\n"; return 1; }
  for (int ch = 0; ch < kNumBits; ++ch) mod->writeDigital(static_cast<std::size_t>(ch), false);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // --- 4. Walk loop ---
  const auto start = std::chrono::steady_clock::now();
  int active_bit = -1;

  while (net.isRunning() && !g_interrupted) {
    const auto now = std::chrono::steady_clock::now();
    const int bit  = static_cast<int>(std::chrono::duration<double>(now - start).count() / kBitIntervalS);
    if (bit >= kNumBits) break;

    if (bit != active_bit) {
      active_bit = bit;
      for (int ch = 0; ch < kNumBits; ++ch) mod->writeDigital(static_cast<std::size_t>(ch), false);
      mod->writeDigital(static_cast<std::size_t>(bit), true);
      std::cout << "Bit " << bit << " ON\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // --- 5. Stop ---
  for (int ch = 0; ch < kNumBits; ++ch) mod->writeDigital(static_cast<std::size_t>(ch), false);
  net.stop();
  return 0;
}
