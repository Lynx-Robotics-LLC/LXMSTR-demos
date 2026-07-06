# Servo Mode Sweep Demo — live CSP / CSV / CST mode switch

> Source: [servo_mode_sweep_demo/main.cpp](https://github.com/Lynx-Technologies-LLC/lxmaster-demos/blob/main/servo_mode_sweep_demo/main.cpp)

Sweeps a single drive through all three cyclic CiA402 operating modes — position, velocity, and torque — back-to-back without leaving OPERATIONAL.

This example shows how to switch a drive from one control mode to another mid-execution. `setDriveMode()` updates the modes-of-operation PDO (0x6060) live — no bus restart or re-homing is required. The zeroing and settle steps shown before each switch are not an API requirement; they are a safety practice to avoid a large command discontinuity (e.g. a high position error or a sudden torque spike) that could trip a drive fault at the moment the new mode takes over.

---

### 1. Config & prepare

```cpp
lxmaster::NetworkConfig cfg = lxmaster::NetworkConfig::defaults();
cfg.eni.eni_path = "/home/user/myenifolder/myenifile.xml";

lxmaster::EcNetwork net(cfg);
net.prepare();
```

`NetworkConfig::defaults()` reads the EtherCAT interface name from the environment (set by `lxmaster host setup`). The ENI file describes the bus topology, PDO layout, and cycle time — `prepare()` parses it and brings all slaves to PreOP.

---

### 2. `runPhase` and `settle` helpers

```cpp
static bool runPhase(lxmaster::EcNetwork& net, double duration,
                     const std::function<void(TimePoint, TimePoint)>& command) { ... }

static void settle(lxmaster::EcNetwork& net, double seconds) { ... }
```

`runPhase` runs a caller-supplied command lambda every EtherCAT cycle for a fixed duration. `settle` idles for a short period between mode changes so the drive reaches a neutral setpoint before the next mode takes over. Both helpers check `net.isRunning()` so they stop cleanly on a bus fault.

---

### 3. Configure axes & start

```cpp
for (lxmaster::Axis* ax : net.axes()) {
    ax->setDriveMode(lxmaster::DriveOpMode::Csp);
    ax->configure();
}
lxmaster::Axis* drive = net.axes().front();
net.start();
const int32_t home = drive->actualPosition();
```

All axes start in CSP mode (required for initial bring-up). After `net.start()` the home position is latched so the position phase can oscillate around it.

---

### 4. Phase 1 — CSP (position)

```cpp
drive->setDriveMode(lxmaster::DriveOpMode::Csp);
drive->moveTo(home);
runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->moveTo(home + static_cast<int32_t>(
        0.5 * kPositionAmplitudeCounts * (std::cos(wt) - 1.0)));
});
```

The drive oscillates around its home position for `kCyclesPerPhase` full cycles. `setDriveMode()` updates the modes-of-operation PDO (0x6060) live without leaving OPERATIONAL.

---

### 5. Phase 2 — CSV (velocity)

```cpp
drive->moveTo(home);
settle(net, kSettleSeconds);
drive->setDriveMode(lxmaster::DriveOpMode::Csv);
drive->moveAtVelocity(0);
runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->moveAtVelocity(static_cast<int32_t>(kVelocityAmplitudeCntsSec * std::sin(wt)));
});
```

Before switching modes the drive is returned to a neutral setpoint and given a moment to settle. This prevents a large position error or velocity spike from becoming a fault the instant CSV takes over — it is a safety practice, not an API requirement.

---

### 6. Phase 3 — CST (torque)

```cpp
drive->moveAtVelocity(0);
settle(net, kSettleSeconds);
drive->setDriveMode(lxmaster::DriveOpMode::Cst);
drive->applyTorque(0);
runPhase(net, phaseS, [&](TimePoint now, TimePoint start) {
    const double wt = kTwoPi * kFrequencyHz * elapsedS(now, start);
    drive->applyTorque(static_cast<int32_t>(kTorqueAmplitudePerMille * std::sin(wt)));
});
```

Same pattern: zero velocity and settle before switching to CST, for the same safety reason — preventing a torque discontinuity at the moment the mode changes.

---

### 7. Stop

```cpp
drive->applyTorque(0);
drive->moveAtVelocity(0);
net.stop();
```

Both torque and velocity are zeroed before shutdown to leave the drive in a safe state.
