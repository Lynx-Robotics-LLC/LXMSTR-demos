# State Walk Demo — ESM state-machine walk

> Source: [state_walk_demo/main.cpp](https://github.com/Lynx-Technologies-LLC/lxmaster-demos/blob/main/state_walk_demo/main.cpp)

Walks one device, or every device in lock-step, through the EtherCAT ESM states INIT → PRE_OP → SAFE_OP → PRE_OP → INIT, pausing 2 seconds after each confirmed step. The device to walk is selected by a command-line argument: `0` walks the whole network together, `N` walks only device `N` (1-based bus position), and an out-of-range `N` is a hard error.

Unlike the other demos, this one talks to the bus through the lower-level `ecmaster::EcMaster` API instead of `lxmaster::EcNetwork`. `EcNetwork` only ever walks bring-up forward (to PRE_OP, then SAFE_OP/OP) for every slave together, with no way to target a single device or walk back down — exactly the two things this demo needs. `EcMaster`'s broadcast/subset primitives give us that, and they are installed and exported by the LXMASTER package the same way the `ecnet` facade headers are (`#include <ecmaster/ec_master.hpp>`).

---

### 1. Parse the device index

```cpp
const long parsed = std::strtol(argv[1], &endp, 10);
if (endp == argv[1] || *endp != '\0' || parsed < 0) {
  std::cerr << "error: device index must be a non-negative integer, got \"" << argv[1] << "\"\n\n";
  printUsage(argv[0]);
  return 1;
}
const std::uint16_t device_index = static_cast<std::uint16_t>(parsed);
```

A non-numeric or negative argument is rejected immediately. Range-checking against the live device count happens after the bus is scanned (step 3) — that's the only place the count is actually known.

---

### 2. Open the bus & discover devices

```cpp
ecmaster::EcMaster master;
master.init(ifname);          // ifname from LXMASTER_RT_IFACE
master.configInit(false);     // discovers slaves, reaches PRE_OP
const int device_count = master.slaveCount();
```

`configInit()` is the `EcMaster`-level equivalent of `EcNetwork::prepare()`'s bus-scan step: it discovers every slave and brings the whole network to PRE_OP, which is also the state every fresh bring-up needs before the walk can force it back down to INIT.

---

### 3. Validate the index & build the target list

```cpp
if (device_index > static_cast<std::uint16_t>(device_count)) {
  std::cerr << "error: device index " << device_index << " is out of range -- ...";
  return 1;
}

std::vector<std::uint16_t> targets;
if (device_index == 0) {
  for (std::uint16_t i = 1; i <= static_cast<std::uint16_t>(device_count); ++i) targets.push_back(i);
} else {
  targets = {device_index};
}
```

`targets` is the list of 1-based slave indices every subsequent state request is addressed to. Index `0` fills it with every device on the bus; any other in-range index narrows it to a single device. Every state transition below is written in terms of `targets`, so "walk all" and "walk one" are the same code path.

---

### 4. Walk INIT → PRE_OP → SAFE_OP → PRE_OP → INIT

```cpp
constexpr ecmaster::EcState kWalk[] = {
    ecmaster::EcState::Init, ecmaster::EcState::PreOp, ecmaster::EcState::SafeOp,
    ecmaster::EcState::PreOp, ecmaster::EcState::Init,
};

for (std::size_t step = 0; step < kWalkLen && !g_interrupted; ++step) {
  const ecmaster::EcState state = kWalk[step];
  bool ok = (state == ecmaster::EcState::SafeOp)
                ? master.ensureListedSafeOperational(targets)
                : walkToState(master, targets, state, /*timeout=*/std::chrono::milliseconds(5000));
  if (!ok) { /* print diagnostics, exit 1 */ }
  std::this_thread::sleep_for(kStepDelay);   // 2 s between steps
}
```

The INIT and PRE_OP legs use `walkToState()`, a small helper that calls `writeListedStateRequest(targets, state)` then polls `listedSlavesInState(targets, state)` — no process-data exchange needed, matching how `EcNetwork`'s own INIT/PRE_OP bring-up works. The SAFE_OP leg instead calls `ensureListedSafeOperational(targets)`, the one call that correctly walks a slave subset PRE_OP → SAFE_OP with the process-data exchange real hardware needs for that specific transition. Right before that leg, `configMap()` is called once (a soft-fail warning, not fatal, for mailbox-only devices with no PDOs) so the required SM2/SM3 sync managers are actually configured.

Ctrl+C sets an atomic flag that's checked between polling iterations and between steps, so the walk stops cleanly instead of leaving a request half-sent.

---

### 5. Exit

`ecmaster::EcMaster`'s destructor calls `close()`, so there is no explicit teardown call — every return path (success, validation error, transition timeout, or interrupt) leaves the bus in a clean state automatically.
