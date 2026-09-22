# Motor Enable Check Demo — enable + brake/verification check

> Source: [motor_enable_check_demo/main.cpp](https://github.com/Lynx-Technologies-LLC/lxmaster-demos/blob/main/motor_enable_check_demo/main.cpp)

Enables a single axis and reports every software-observable signal LXMASTER has for whether that actually worked: did the drive reach Operation Enabled, and — with one small, safe verification step — is the shaft genuinely free to move.

There is no facade-level read of vendor safety objects (FSoE/STO/SBC): `Axis` and `CiA402DriveProfile` only expose the standard CiA402 set (statusword, position/velocity/torque, mode, enabled/faulted). So "is the brake released" is answered indirectly here — by commanding a small step and checking whether the shaft actually got there — rather than by reading a safety status bit directly.

---

### 1. Config & prepare (with logging on)

```cpp
lxmaster::NetworkConfig cfg = lxmaster::NetworkConfig::defaults();
cfg.eni.eni_path = "/home/user/myenifolder/myenifile.xml";
cfg.debug.enabled   = true;
cfg.debug.min_level = ecdev::LogLevel::Info;
cfg.debug.category_mask = static_cast<std::uint32_t>(ecdev::LogCat::Bringup) |
                           static_cast<std::uint32_t>(ecdev::LogCat::State) |
                           static_cast<std::uint32_t>(ecdev::LogCat::Coe);

lxmaster::EcNetwork net(cfg);
net.prepare();
```

Unlike the other demos, this one turns `cfg.debug` on by default (`Info`, categories `Bringup`/`State`/`Coe`). Since the whole point of this demo is diagnosing bring-up/enable problems, any AL-state timeout, rejected mailbox init command, or CoE abort during PRE-OP shows up in this same run instead of needing a second pass with logging enabled. Note that `Info`/`Debug`/`Trace` output requires a debug build of LXMASTER (`Error`/`Warn` are always compiled in) — see the "Errors, logging, and debugging" tutorial in the LXMASTER docs.

---

### 2. Configure the axis

```cpp
lxmaster::Axis* drive = axes.front();
drive->setDriveMode(lxmaster::DriveOpMode::Csp);
drive->configure();
```

Same as the other servo demos: CSP mode, `configure()` opts the axis into the OPERATIONAL bring-up.

---

### 3. Start & capture home

```cpp
net.start();
std::this_thread::sleep_for(std::chrono::milliseconds(50));
const int32_t home = drive->actualPosition();
```

---

### 4. Enable & watch for Operation Enabled

```cpp
drive->enable();
while (net.isRunning() && !g_interrupted) {
  if (drive->isEnabled()) { /* reached it */ break; }
  if (drive->isFaulted()) { /* faulted trying to get there */ break; }
  if (/* kEnableTimeout elapsed */) break;
  // print statusword()/modeDisplay()/isEnabled()/isFaulted() every 200ms
}
```

This is layer one: did the drive even reach *Operation Enabled*? If it faults or times out here, that alone is informative — a drive that can't leave `Switch On Disabled` (or that faults immediately) because a safety input is blocking it is a very different situation from one that enables cleanly but keeps a brake engaged mechanically.

---

### 5. Verification move

Only runs if step 4 succeeded:

```cpp
HoldResult step = holdTarget(net, drive, home + kVerifyStepCounts, kVerifyHoldSeconds);
HoldResult back = holdTarget(net, drive, home, kReturnHoldSeconds);
```

`holdTarget()` commands one fixed target every cycle for a fixed duration, printing `target`/`actual`/`followingError`/`torque` every 200ms, and returns the position where the hold ended. `kVerifyStepCounts` (2000 by default) is intentionally small — shrink it in `main.cpp` if your axis has a short travel range or fine encoder resolution.

---

### 6. Verdict

```cpp
const int32_t final_following_error = abs((home + kVerifyStepCounts) - step.end_position);
if (step.faulted) {
  // inconclusive -- check statusword / fault code
} else if (final_following_error <= kFollowingErrorOkCounts) {
  // shaft tracked the step -- brake appears released
} else {
  // shaft stayed near home despite the commanded step -- brake likely still engaged
}
```

`kFollowingErrorOkCounts` is `kVerifyStepCounts / 10` — a generous "close enough" band that scales if you change the step size. A large, persistent following error (the shaft never gets near the target) combined with `actualTorque()` climbing while nothing moves is the software signature of a mechanically blocked shaft — most likely a brake that never released.

---

### 7. Safe shutdown & report

```cpp
drive->moveTo(home);
drive->disable();
net.stop();
net.reportDeviceStatus(std::cout);
```

`reportDeviceStatus()` is always called, whichever way the run went — it prints the AL status and CiA402 fault code (`0x603F`), which is the fastest way to see *why* an enable attempt failed if step 4 timed out or faulted.

---

## Reading the output

- **Never reached Operation Enabled** → look at the `cfg.debug` bring-up log and the device status report first; this points at an AL/CoE/safety-input problem before the shaft is even in play.
- **Enabled, but the verification move shows a large following error and the shaft stayed near home** → strong signal something is still mechanically holding the shaft (a brake that didn't release being the prime suspect).
- **Enabled and the shaft tracked the step** → the axis is genuinely free to move; whatever was previously stopping motion is no longer in effect.

This demo does not know anything about *why* a brake would or wouldn't be engaged (FSoE/SBC, a hardwired STO-gated brake circuit, or a plain non-safety brake output) — it only reports what LXMASTER can see: did the drive enable, and did the shaft actually move when commanded.
