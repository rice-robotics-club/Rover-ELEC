# Next Steps (Design Notes)

> **Status:** Design notes only — **not implemented**. These notes capture the
> planned follow-up work after Phase 5 (`cleanup/rover-common-split`). Keep the
> existing design rules from [`../ros2_ws/README.md`](../ros2_ws/README.md):
> only the two gateways know the radio protocol, only `master_spi` knows the SPI
> protocol, gateways stay transport-only, and every link fails safe.

---

## 1. `master_spi` for 3 ESP32s with a GPIO chip select and reply parsing

### Current state
- [`master_spi.py`](../ros2_ws/src/rover_nodes/rover_nodes/master_spi.py) opens a
  single device (`/dev/spidev0.0`), subscribes to one topic (`/rover/drive_out`),
  keeps a single `self.seq` counter, and stores the full-duplex reply bytes in
  `self.last_reply` without validating or parsing them.
- Jetson Orin Nano SPI1 exposes only **two** hardware chip selects
  (`/dev/spidev0.0` and `/dev/spidev0.1`).

### Hardware / CS options for 3 ESP32s
- **Option A — 2 hardware CS + 1 GPIO CS (minimal change):** Drive ESP32 #0 and
  #1 with CS0/CS1 via `spidev` and ESP32 #2 with a GPIO output line. Note: when
  using `spidev.open(bus, dev)` for the third device, `spidev` will still toggle
  its hardware CS unless `SPI_NO_CS` (`spi.no_cs = True`) is supported by the
  kernel/driver; **do not** leave a hardware CS wired to another ESP32 while
  talking to the GPIO-selected ESP32.
- **Option B — All 3 ESP32s on GPIO CS (uniform timing, recommended):** Open one
  `spidev` handle with `spi.no_cs = True` (verify on the Jetson kernel first;
  if unsupported, pick an unused hardware CS pin in pinmux) and toggle three
  dedicated GPIO CS lines explicitly. This avoids accidental double-selection
  and makes adding a 4th peripheral trivial.
- **Option C — 2-to-4 decoder/demux (e.g. 74HC138/139):** Only worth considering
  if Jetson GPIO pins are scarce; adds a part and requires care to keep all
  outputs deasserted (high) during boot/reset.

Hardware checks before wiring (from `ros2_ws/README.md`):
- Keep a **10 kΩ pull-up** from each ESP32's CS line to that ESP32's own 3.3 V
  rail so unpowered/booting boards do not drive MISO or latch spurious frames.
- Common ground, 3.3 V logic levels, and verify Docker container GPIO access
  (`/dev/gpiochip*` / `libgpiod` or `Jetson.GPIO` permissions and pinmux on
  Ubuntu 24.04 / JetPack).

### Multi-device software design
- Replace single-device fields with a per-device descriptor/config table:
  - `name` (e.g. `drive`, `arm`, `science`)
  - `topic` and expected ROS message type / mapping to SPI `code`
  - CS selector (hardware `dev` or GPIO pin)
  - independent `seq` counter (0..255 wrap)
  - independent `cmd_timeout`, `last_cmd_time`, and `stale` flag
  - reply parser/handler, health counters, and status topic
- **Strict bus serialization:** All SPI transfers run inside one scheduler loop
  (or behind a single lock). For each device:
  1. Wait a small guard time after the previous CS deassertion so the previous
     ESP32 slave releases MISO.
  2. Assert only this device's CS (active low).
  3. Perform `xfer2(list(frame))`.
  4. Deassert CS in a `finally:` block even if `OSError` occurs.
- **Independent failsafes:** If one subsystem topic goes stale, only that
  peripheral receives zero/safe frames; healthy subsystems keep running.
- **Shutdown:** In `destroy_node()`, send three zero/stop frames to **each**
  ESP32 before releasing SPI and GPIO handles (leaving CS lines deasserted/high).

### Parsing the ESP32 reply
The ESP32 reply uses the same fixed 10-byte frame layout as outbound frames:
`0xAA 0x55 | code | seq | payload[4] | CRC-16 high | CRC-16 low`, and **arrives
one transaction late** (it was loaded into the ESP32's TX buffer before the
current transfer started).

- Add a pure-Python `parse_frame(data: bytes)` helper to
  [`rover_common/protocol.py`](../ros2_ws/src/rover_common/rover_common/protocol.py)
  and unit-test it in `rover_common/test/test_protocols.py`:
  1. Check `len(data) == 10` (i.e. `2 + 1 + 1 + PAYLOAD_LEN + 2`).
  2. Check `data[:2] == HEADER` (`0xAA 0x55`).
  3. Check `crc16_spi_fujitsu(data[2:8]) == int.from_bytes(data[8:10], 'big')`.
  4. Return `(code, seq, payload)` on success, or `None` on failure.
- Track per-device RX stats (`ok_count`, `bad_header`, `bad_crc`, `seq_gaps`,
  `last_ok_time`).
- Account for the **one-transaction lag** when checking `seq` (compare reply
  `seq` against the previously transmitted `seq` for that device, not the
  current one).
- Publish per-device health (e.g. `/rover/spi/<name>/ok` `Bool`, optional
  decoded feedback topics) and warn (throttled) if valid replies stop arriving
  for longer than a reply timeout.

---

## 2. Rover mode topic (autonomy on radio loss) and status LED

### Why a change is needed today
- [`rover_gateway.py`](../ros2_ws/src/rover_nodes/rover_nodes/rover_gateway.py)
  publishes `/rover/manual = True` every time *any* `CMD_DRIVE` packet arrives —
  including the `0, 0` heartbeats sent at 10 Hz by `command_pc_gateway`. If a
  node sets `/rover/manual` to `False` for autonomy, the next radio heartbeat
  flips it back to `True`.
- `rover_gateway.py` never publishes `/rover/manual = False` when the radio goes
  silent.
- [`manual_drive.py`](../ros2_ws/src/rover_nodes/rover_nodes/manual_drive.py)
  only gates one source (`/rover/drive_cmd`) with a boolean (`/rover/manual`);
  there is no mode arbitration between teleoperation, autonomy, and target
  arrival.

### Proposed rover mode architecture
- **Stop coupling mode to radio heartbeats:** Remove the
  `self.manual_pub.publish(Bool(data=True))` line from `rover_gateway.py` once
  mode handling is in place so the gateway remains transport-only.
- **Single mode topic:** Introduce `/rover/mode` (e.g. `std_msgs/String` for
  early bringup, or a custom message in `rover_interfaces` with named constants
  once that package exists). Candidate states:
  - `IDLE` / `SAFE` — default at startup; drive output is `0, 0`.
  - `TELEOP` — operator drives over the radio.
  - `AUTONOMOUS` — autonomy planner/controller drives.
  - `ARRIVED` — goal reached; drive output is held at `0, 0` until the next
    goal or mode change.
  - `ESTOP` — emergency stop active (latched as today).
- **Mode/arbitration node (e.g. `drive_mux` or extended `manual_drive`):**
  Subscribes to `/rover/mode`, `/rover/drive_cmd` (teleop),
  `/rover/auto_drive_cmd` (autonomy), `/rover/link_ok`, and `/rover/estop`, and
  is the **only** publisher of `/rover/drive_out`.
  - `ESTOP` **always** overrides every mode and forces `0, 0` until
    `estop_hold` expires and the active command source is neutral. (Also review
    the existing `neutral` check ordering in `manual_drive.py`, where
    `speed_scale` is applied before comparing against `neutral`.)
  - `TELEOP`: outputs `/rover/drive_cmd` (scaled by `speed_scale`) only while
    `/rover/link_ok` is `True` and `/rover/drive_cmd` is fresh; radio silence
    immediately produces `0, 0`.
  - `AUTONOMOUS`: outputs `/rover/auto_drive_cmd` while fresh (its own
    `cmd_timeout`). **Radio silence does not stop autonomous driving.** An
    incoming `/rover/estop` (or hardware e-stop) still stops it immediately.
  - `IDLE` / `ARRIVED`: outputs `0, 0` at the steady publish rate.
- **Open safety decisions before implementing:**
  - Who can transition between `TELEOP`, `AUTONOMOUS`, and `IDLE` (e.g. new
    radio command code vs local topic/service)?
  - How does an operator abort autonomy when the radio link returns (radio
    e-stop always works; should sending a non-zero teleop stick or explicit mode
    command take over?).
  - Autonomy must enforce its own watchdog/bounds and hardware e-stop must
    remain independent of ROS.
  - Should `/rover/manual` be removed cleanly or derived temporarily from
    `/rover/mode == TELEOP` during migration?

### Status LED
- Implement a small standalone node (e.g. `status_led`) subscribed to
  `/rover/mode` (and optional `/rover/link_ok` / `/rover/estop`) so LED logic
  stays out of gateways and drive gating.
- Required visual indications:
  - **Solid red:** `AUTONOMOUS`
  - **Solid blue:** `TELEOP`
  - **Flashing green:** arrived at a target (`ARRIVED`; choose a clear cadence,
    e.g. 2 Hz / 250 ms on, 250 ms off, and define what clears it)
- Additional states worth defining during implementation:
  - `ESTOP` (e.g. fast flashing red)
  - `IDLE` / startup / stale `/rover/mode` heartbeat (off or slow amber; never
    show a stale `TELEOP` or `ARRIVED` color after a publisher crash)
  - `TELEOP` with `/rover/link_ok == False` (optional slow flashing blue)
- Hardware considerations:
  - Prefer driving high-brightness rover LEDs via a MOSFET/transistor driver or
    an ESP32-controlled addressable LED strip rather than sourcing beacon
    current directly from Jetson 3.3 V GPIO pins.
  - Check competition/safety requirements for autonomous indicator colors and
    placement.

---

## 3. Handling command types currently passed raw on `/rover/radio_rx`

### Current state
- `rover_gateway.py` decodes `COMMAND` `CMD_DRIVE` (code 1, 2-byte payload) and
  `CMD_ESTOP` (code 3, 0-byte payload).
- Every other valid CRC-checked message (other command codes, any `DATA` code,
  or codes 1/3 with unexpected payload length) is published raw on
  `/rover/radio_rx` as `std_msgs/UInt8MultiArray` with
  `data = [(kind << 7) | code, *payload]`.
- From `ros2_ws/README.md`, the remaining defined codes are:
  - **Command 2:** Drive to coordinates (payload TBD)
  - **Command 4:** Placeholder
  - **Command 5:** Arm teleop (payload TBD)
  - **Command 6:** Science (payload TBD)
  - **Data 1 / 3 / 4:** Coordinates / Twist / Spectrometer (payload TBD)

### Recommended approach (preserving protocol ownership)
Keep `/rover/radio_rx` strictly as a diagnostic/fallback stream for **unknown
or unimplemented** codes — do not have subsystem nodes parse raw radio bytes
from `/rover/radio_rx`.

For each new command or data code:
1. **Specify the wire format** in the protocols PDF and add constants plus
   pack/unpack helpers to `rover_common/protocol.py` (fixed byte widths,
   endianness, scaling, valid ranges, signed vs unsigned). Pin vectors with unit
   tests in `rover_common/test/test_protocols.py`.
2. **Decode in `rover_gateway.py` / encode in `command_pc_gateway.py`:** Map
   each command code to a typed `/rover/<subsystem>_cmd` topic (and validate
   exact payload length and finiteness/bounds). On the station side, subscribe
   to `/station/<subsystem>_cmd` and send the command over radio.
3. **Define watchdog and e-stop policy per command:**
   - Extend `rover_gateway.check_watchdog()` so radio silence publishes safe
     zeros for continuous **teleop** actuator topics (e.g. arm teleop).
   - Do **not** blindly zero non-teleop/latched mission commands (e.g. Drive to
     coordinates) on radio silence if autonomy is supposed to continue.
   - Document which commands `/rover/estop` halts immediately vs which remain
     allowed (e.g. read-only telemetry).
4. **Add a local gating node per actuator subsystem** (mirroring
   `manual_drive`): steady publish rate, own `cmd_timeout`, mode check, and
   e-stop handling feeding its own entry in `master_spi` (its own CS, `seq`, and
   SPI `cmd_timeout`).
5. **Handle sequence numbers explicitly:** `rover_gateway.py` currently ignores
   the decoded `seq` byte after CRC validation. Track sequence gaps for link
   quality logging, and consider **duplicate suppression** for non-idempotent
   one-shot commands (such as Drive-to-coordinates or Science triggers) if the
   station repeats them for reliability.

### Per-code decisions to finalize
| Code | Direction | Name | Open decisions |
|---|---|---|---|
| CMD 2 | Station → Rover | Drive to coordinates | Coordinate frame (WGS84 `int32 × 1e7` vs local ENU `float32`), duplicate handling, cancel/override behavior, arrival feedback. |
| CMD 4 | Station → Rover | Placeholder | Leave reserved or assign (e.g. explicit rover mode switch command). |
| CMD 5 | Station → Rover | Arm teleop | Joint vs Cartesian velocities, number of axes/bytes, scaling, watchdog & e-stop behavior. |
| CMD 6 | Station → Rover | Science | Discrete triggers vs continuous PWM/position, interlocks, watchdog behavior. |
| DATA 1 | Rover → Station | Coordinates | Payload encoding and transmit rate limit on RFD900x. |
| DATA 3 | Rover → Station | Twist | Payload encoding and transmit rate limit on RFD900x. |
| DATA 4 | Rover → Station | Spectrometer | Multi-packet chunking vs summary payload (note `MAX_FRAME = 256` bytes and radio airtime). |
