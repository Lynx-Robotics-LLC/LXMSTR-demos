# IMU Demo — custom device with no built-in profile

> Source: [imu_demo/main.cpp](https://github.com/Lynx-Technologies-LLC/lxmaster-demos/blob/main/imu_demo/main.cpp)

Shows how to support any EtherCAT device that has no built-in lxmaster profile and uses a custom PDO mapping — an IMU is used as the example, but the same pattern applies to any device: custom sensors, proprietary controllers, or anything else that does not fit the standard drive / I/O / encoder contracts.

The approach is to implement `IDeviceProfile` directly, resolve your PDO objects by CoE index once at PreOP, and snapshot them each cycle into lock-free atomics. The device is then accessed through the generic `GenericDevice` handle instead of `Axis` or `IoModule`.

---

### 1. Define the profile class

```cpp
class ImuProfile : public ecdev::IDeviceProfile {
public:
  const char* profileName() const override { return "vendor:imu"; }

  std::string configurePreOp(ecdev::ISlaveServices& svc, ecdev::ProcessImage& image) override {
    accel_ref_[0] = image.resolve(0x6000, 0x01);  // accel X
    accel_ref_[1] = image.resolve(0x6000, 0x02);  // accel Y
    accel_ref_[2] = image.resolve(0x6000, 0x03);  // accel Z
    gyro_ref_[0]  = image.resolve(0x6010, 0x01);  // gyro X
    gyro_ref_[1]  = image.resolve(0x6010, 0x02);  // gyro Y
    gyro_ref_[2]  = image.resolve(0x6010, 0x03);  // gyro Z
    return {};
  }

  void readInputs(const ecdev::ProcessImage& image, bool wkc_valid, bool) override {
    if (!wkc_valid) return;
    for (int i = 0; i < 3; ++i) {
      std::int16_t v = 0;
      if (image.readI16(accel_ref_[i], &v)) accel_[i].store(v, std::memory_order_release);
      if (image.readI16(gyro_ref_[i],  &v))  gyro_[i].store(v, std::memory_order_release);
    }
  }
  ...
};
```

`configurePreOp` is called once before cyclic data flows. `image.resolve()` converts a CoE object index + subindex into a fast handle (`PdoEntryRef`) that avoids repeated map lookups at runtime.

`readInputs` is called every EtherCAT cycle by the real-time thread. It reads the six mapped words directly from the process image and stores them into lock-free atomics so the application thread can read them safely without blocking the RT thread.

---

### 2. Register the profile & prepare

```cpp
cfg.extra_profile_factories.push_back(
    ecdev::makeIdentityProfileFactory(
        ecdev::DeviceIdentityMatch{kImuVendorId, kImuProductCode},
        demo::ImuProfile::make, "vendor:imu"));

lxmaster::EcNetwork net(cfg);
net.prepare();
```

The profile is bound to the IMU's vendor ID and product code. When `prepare()` scans the ENI, any slave with a matching identity gets `ImuProfile` assigned to it. The device is then reachable through `net.devices()` rather than `net.axes()` or `net.ioModules()` because it has no typed facade.

---

### 3. Find the IMU device

```cpp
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
imu_dev->configure();
```

`net.devices()` iterates every profile-carrying slave. The IMU is identified by its unique profile name and cast once to the concrete type — no RTTI or `dynamic_cast` needed. Calling `configure()` on the `GenericDevice` opts it into the OPERATIONAL bring-up.

---

### 4. Start & sample

```cpp
net.start();

for (int i = 0; i < 5; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << "accel=[" << imu->accel(0) << ", " << imu->accel(1) << ", " << imu->accel(2)
              << "] gyro=[" << imu->gyro(0)  << ", " << imu->gyro(1)  << ", " << imu->gyro(2) << "]\n";
}
```

Once the bus is running, `imu->accel()` and `imu->gyro()` read from the atomics that the RT thread updates each cycle. The application thread never touches the process image directly.

---

### 5. Stop

```cpp
net.stop();
```

`net.stop()` gracefully shuts down the cyclic thread and transitions all slaves back to INIT.
