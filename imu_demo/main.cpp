#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include <lxmaster/lxmaster.hpp>

// Direct device-layer headers for defining a brand-new device class.
#include "devices/device_profile.hpp"
#include "devices/identity_profile.hpp"
#include "devices/process_image.hpp"
#include "devices/profile_registry.hpp"
#include "devices/slave_services.hpp"

/**
 * Custom profile for an EtherCAT IMU.
 * Implements IDeviceProfile directly — no typed Axis / IoModule facade.
 * PDO refs are resolved once at PreOP; values are snapshotted each cycle
 * into lock-free atomics that application threads read through the getters.
 */
namespace demo {

class ImuProfile : public ecdev::IDeviceProfile {
public:
  const char* profileName() const override { return "vendor:imu"; }

  // Called once before cyclic data flows: resolve the six mapped TxPDO objects.
  std::string configurePreOp(ecdev::ISlaveServices& svc, ecdev::ProcessImage& image) override {
    (void)svc;
    accel_ref_[0] = image.resolve(0x6000, 0x01);
    accel_ref_[1] = image.resolve(0x6000, 0x02);
    accel_ref_[2] = image.resolve(0x6000, 0x03);
    gyro_ref_[0]  = image.resolve(0x6010, 0x01);
    gyro_ref_[1]  = image.resolve(0x6010, 0x02);
    gyro_ref_[2]  = image.resolve(0x6010, 0x03);
    return {};  // non-empty string aborts bring-up with that reason
  }

  // Called every EtherCAT cycle: copy mapped words into the lock-free snapshot.
  void readInputs(const ecdev::ProcessImage& image, bool wkc_valid, bool) override {
    if (!wkc_valid) return;
    for (int i = 0; i < 3; ++i) {
      std::int16_t v = 0;
      if (image.readI16(accel_ref_[i], &v)) accel_[i].store(v, std::memory_order_release);
      if (image.readI16(gyro_ref_[i],  &v))  gyro_[i].store(v, std::memory_order_release);
    }
  }

  std::int16_t accel(int i) const noexcept { return accel_[i].load(std::memory_order_acquire); }
  std::int16_t gyro (int i) const noexcept { return  gyro_[i].load(std::memory_order_acquire); }

  static std::unique_ptr<ecdev::IDeviceProfile> make(const ecdev::ProfileSelectionInput&) {
    return std::make_unique<ImuProfile>();
  }

private:
  ecdev::PdoEntryRef        accel_ref_[3]{};
  ecdev::PdoEntryRef        gyro_ref_[3]{};
  std::atomic<std::int16_t> accel_[3]{};
  std::atomic<std::int16_t> gyro_[3]{};
};

}  // namespace demo

constexpr std::uint32_t kImuVendorId    = 0x00000ABC;
constexpr std::uint32_t kImuProductCode = 0x00010001;
constexpr const char*   kEniPath        = "/home/user/myenifolder/myenifile.xml";

int main() {
  // --- 1. Config & register IMU profile ---
  lxmaster::NetworkConfig cfg = lxmaster::NetworkConfig::defaults();
  cfg.eni.eni_path = kEniPath;
  cfg.extra_profile_factories.push_back(
      ecdev::makeIdentityProfileFactory(
          ecdev::DeviceIdentityMatch{kImuVendorId, kImuProductCode},
          demo::ImuProfile::make, "vendor:imu"));

  lxmaster::EcNetwork net(cfg);
  if (!net.prepare()) { std::cerr << "prepare failed: " << net.lastError() << "\n"; return 1; }

  // --- 2. Find the IMU device ---
  lxmaster::GenericDevice* imu_dev = nullptr;
  demo::ImuProfile*        imu     = nullptr;
  for (lxmaster::GenericDevice* d : net.devices()) {
    ecdev::IDeviceProfile* p = d->deviceProfile();
    if (p && std::strcmp(p->profileName(), "vendor:imu") == 0) {
      imu_dev = d;
      imu     = static_cast<demo::ImuProfile*>(p);
      break;
    }
  }
  if (!imu) { std::cerr << "IMU not found in ENI.\n"; return 1; }
  imu_dev->configure();

  // --- 3. Start & sample ---
  if (!net.start()) { std::cerr << "start failed: " << net.lastError() << "\n"; return 1; }

  for (int i = 0; i < 5; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << "accel=[" << imu->accel(0) << ", " << imu->accel(1) << ", " << imu->accel(2)
              << "] gyro=[" << imu->gyro(0) << ", " << imu->gyro(1) << ", " << imu->gyro(2) << "]\n";
  }

  // --- 4. Stop ---
  net.stop();
  return 0;
}
