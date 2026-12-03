# Proposed dashboard-to-controller contract: REII-DASH-1

This dashboard defines a proposed STM32/ESP32 protocol. Hardware motion defaults to disabled. The firmware build and radio fragmentation layer are pending.

The flashed STM32 test firmware uses the separate [PWM bench mode](REII_Dashboard_README.md#7-check-hoist-pwm-from-the-dashboard) over CP210x USB–UART. Use **USB serial** for the protocol below once the bridge and controller implement it.

## Transport and coordinates

- PC to STM32 over USB CDC/serial: UTF-8 JSON objects, one per newline (`\n`). Optional UART bench transport uses the same text adapter, 115200 8N1 by default.
- Maximum accepted PC USB line: 8192 bytes, including bounded parser recovery. Oversize input is discarded through its newline. Do not use an unbounded `readline`/allocation on the MCU.
- NaN, infinity, malformed UTF-8/JSON, invalid types and missing required fields must not start movement.
- The STM32 bridges application messages to the ESP32 and returns controller-originated status/telemetry. It must preserve command/session identity and freshness, not report RF ACK as application acceptance.
- RF serialization/fragmentation is an open implementation step. Each nRF24 payload is at most 32 bytes. Validate and assemble a complete transaction before accepting it, reject stale/incomplete/oversize assemblies, and do not interleave stale fragments into a new command/session. A JSON line is not a radio packet.
- `s_m`: distance along the fixed rail. `h_m`: payload-centre height **above floor**, positive upward. Convert from the actual encoder/homing convention before using the PC map.
- SI units: position/length metres, speed m/s, acceleration m/s^2, load kg, current A, delay seconds, simulated sway degrees.

## Handshake

PC sends:

```json
{"type":"HELLO","protocol":"REII-DASH-1","session":"new-random-session-string"}
```

ESP32-originated reply (forwarded by STM32):

```json
{"type":"HELLO_ACK","protocol":"REII-DASH-1","session":"same-string","boot_id":"changes-on-ESP32-reset","controller":"ESP32-S3","capabilities":{"command_status":true,"local_watchdog":true,"jog_lease":true,"zvd":true}}
```

Advertise `zvd` only if the controller implements the supplied weights/delays correctly. Capability fields are declarations, not proof of validation. A new PC session invalidates queued commands from the previous session and inhibits its pending movement. It does not silently create a valid position reference or clear a latched fault. `boot_id` changes on an ESP32 reset. Old-session replies/requests are discarded.

## All subsequent PC messages

Include `protocol`, `session`, and `seq`. `seq` is a 16-bit counter. Treat a sequence as newer when `0 < ((new-old) mod 65536) < 32768`; specify any re-synchronisation policy before firmware deployment. Old/repeated frames must not create fresh movement permission or renew a JOG lease.

All commands except ACTIVE additionally contain `command_id`, an increasing positive integer in a session. A retry uses the same command ID and identical semantic content but a fresh sequence. Return the stored current status without executing it again. Reject a reused ID with different content. Use a bounded, defined deduplication strategy; if an old ID is no longer cached, do not execute it as a new request. STOP cancels PC-side pending movement retries and the controller must prevent delayed pre-STOP commands from restarting motion.

### ACTIVE

```json
{"type":"ACTIVE","protocol":"REII-DASH-1","session":"...","seq":1}
```

The controller maintains its own valid-PC-communication watchdog. The dashboard sends ACTIVE on receipt of fresh telemetry and at its refresh interval while telemetry stays fresh. After HELLO_ACK, start publishing telemetry so the PC can begin ACTIVE. Example dashboard refresh is 100 ms with a 500 ms local timeout. The ESP32 executes its stop-and-hold response on timeout. JOG has its own lease and renewals.

### MOVE

```json
{"type":"MOVE","protocol":"REII-DASH-1","session":"...","seq":2,"command_id":10,"axis":"lateral","target_m":2.7,"speed_mps":0.2,"acceleration_mps2":0.2,"zvd":null}
```

`axis` is `lateral` or `hoist`. The PC checks the full route against configured rail-distance/height obstacle intervals and checks each stage again from fresh position before sending it. The ESP32 independently checks targets, speed, references, limits, faults and valid required measurements. The controller locally generates the timed motion and motor signals for one axis at a time.

For ZVD lateral moves, replace null with an object such as:

```json
{"weights":[0.2659526135,0.4995066471,0.2345407394],"delays_s":[0.0,1.0032340072,2.0064680145],"length_m":1.0,"damping":0.02}
```

These values apply to the stated length/damping example only. Weights multiply delayed copies of the **same rest-to-rest reference**; they do not request three separate trips. Do not apply another unplanned ramp/filter after shaping and assume the same anti-sway result. Reject unsupported shaping or invalid parameters, rather than silently ignoring ZVD. Hoist moves use `zvd:null`.

#### Local lateral reference

The [C99 reference generator](anti_sway/reii_lateral_profile.h) implements the three-impulse ZVD reference for straight, fixed-length lateral moves starting at rest. It returns the absolute trolley position and signed velocity and acceleration in SI units. [ZVD derivation, Eq. (7)](https://repository.gatech.edu/server/api/core/bitstreams/0cc592bc-24bd-43c2-8c4a-e715aedc47bc/content)

1. After local movement checks, call `reii_lateral_profile_init` with the referenced starting position, the target, approved speed and acceleration, and the decoded ZVD object or `NULL`. For a shaped MOVE, verify that the design length corresponds to the actual fixed effective hanging length. Measure it from the suspension point to the payload centre of mass. The generator checks the weights and delays against the transmitted length and damping and accepts a final delay up to 10 s, the current simulator bound. Reject MOVE if initialization fails.
2. The local motion task owns the active profile. Sample it from elapsed time on the controller's monotonic clock and pass the reference to the lateral drive control loop. Keep the hoist fixed through the shaped move. Choose the control update rate and verify tracking on the actual drive.
3. Use `reference_finished` to identify the end of the scheduled move including the delayed tail. Send `COMPLETED` after verifying the actual target and stopped state. Discard the active reference on STOP, watchdog expiry or fault and use the controller's stop procedure.

### JOG

```json
{"type":"JOG","protocol":"REII-DASH-1","session":"...","seq":3,"command_id":11,"axis":"lateral","direction":1,"speed_mps":0.1,"lease_ms":250}
```

Direction is +1 or -1. The PC sends fresh command IDs and sequences on renewals. The controller bounds the lease and initiates its agreed stop when the lease expires, even if ACTIVE still arrives. Renewals may continue the same axis/direction. STOP before reversal or an axis change. A duplicate old renewal is not a fresh lease. Physical end travel and stopping reserves must be enforced locally.

### STOP, HOME and FAULT_RESET

```json
{"type":"STOP","protocol":"REII-DASH-1","session":"...","seq":4,"command_id":12,"axis":"all"}
{"type":"HOME","protocol":"REII-DASH-1","session":"...","seq":5,"command_id":13,"axis":"hoist"}
{"type":"FAULT_RESET","protocol":"REII-DASH-1","session":"...","seq":6,"command_id":14,"fault_id":"DRIVE_FAULT"}
```

STOP requests the agreed controlled stop. Complete STOP after the controller's defined stop/hold sequence. HOME runs the controller's reference procedure on the selected axis. With **Both** selected, the PC sends hoist HOME then lateral HOME, waiting for completion and fresh reference confirmation between them. Verify that sequence against the actual crane's homing geometry before use. HOME can start while the selected axis reference is unknown. The ESP32 verifies the inputs and travel needed for its local homing procedure.

FAULT_RESET clears eligible software fault latches after underlying causes are removed and stopping has completed. The PC includes `fault_id` when one fault is reported. Omission requests a reset of eligible latches. Observe any physical reset and homing requirements before sending a fresh motion command.

### BRAKE

Advertise `manual_brake:true` in HELLO_ACK when the controller supports explicit brake requests.

```json
{"type":"BRAKE","protocol":"REII-DASH-1","session":"...","seq":7,"command_id":15,"request":"hold"}
{"type":"BRAKE","protocol":"REII-DASH-1","session":"...","seq":8,"command_id":16,"request":"release"}
```

Hold cancels pending motion and requests the controller's controlled stop and brake-hold sequence. Complete the request after that sequence. Release requires an idle, fault-free controller and the controller's local release interlocks. STOP, a fault, a session change or communication timeout cancels a manual release. Publish the requested state in `brake_requested`. The simulation implements these requests. **Wireless dashboard** uses the separate isolated bench protocol.

## COMMAND_STATUS (ESP32 to PC)

```json
{"type":"COMMAND_STATUS","protocol":"REII-DASH-1","session":"...","boot_id":"...","command_id":10,"status":"ACCEPTED","reason":""}
```

Report ACCEPTED, EXECUTING, COMPLETED, REJECTED or FAILED and include a clear reason on rejection or failure. RECEIVED is optional and indicates application receipt with acceptance still pending. A JOG renewal acceptance means the controller renewed the lease. Duplicate replies report the current state of the original command.

The PC sends the next planned stage only after its current command is COMPLETED **and a newer valid telemetry sample confirms the target/reference and IDLE state**. Failures, stale feedback, lost reference and STOP discard the remaining route.

## TELEMETRY (ESP32 to PC)

```json
{"type":"TELEMETRY","protocol":"REII-DASH-1","session":"...","boot_id":"...","sample_id":42,"simulated":false,"s_m":0.3,"h_m":1.2,"load_kg":null,"current_a":0.2,"speed_s_mps":0.0,"speed_h_mps":0.0,"valid":{"s":true,"h":true,"load":false,"current":true,"speed_s":true,"speed_h":true},"available":{"load":false},"referenced":{"lateral":true,"hoist":true},"state":"IDLE","faults":[],"brake_requested":"HOLD REQUESTED"}
```

- `sample_id` increases for genuinely new controller samples; re-forwarding an old sample must not refresh its identity. The PC ignores repeated/backward sample IDs. Restart the session on counter exhaustion or controller reset.
- `valid`, `referenced` and optional `available` entries are JSON booleans. A valid measurement must have a finite numeric value. Use a null value with `valid:false` for an invalid measurement. Use `available:false` for an unfitted or unreported channel. Send signed axis velocities in m/s with `speed_s` and `speed_h` validity flags. Older packets with finite velocities and omitted speed validity flags remain readable.
- Position reference validity is independent of numeric measurement validity. MOVE and JOG require both valid referenced positions for the course check, together with the configured required feedback. The app displays unavailable and invalid channels and inhibits commands that require them.
- `hoist_distance_m` with `valid.hoist_distance` is optional signed travel from the encoder zero. Convert the count change using 46,736.65 counts/m, measured from the ten 2.00 m bench trials. Floor-referenced `h_m` requires a verified reference height and upward sign.
- For HX711 load, use the mean unloaded count as tare. Establish a fixed signed counts/kg factor from a linear fit to the unloaded and known-mass captures for the fitted assembly. The bench takes twelve valid conversions per capture and can save the factor. Convert a valid raw count to kg with `(raw_count - tare_count) / counts_per_kg`.
- `state`: IDLE, MOVING, HOMING, JOGGING, STOPPING or FAULT.
- `faults`: array of fault identifiers/text. Report active and latched recovery conditions consistently.
- `brake_requested` is the controller's requested state. Do not report actual engagement without independent evidence/sensing. This contract does not implement the hardware drive-OK/brake interlock.
- A simulated backend sets `simulated:true` and may include `sway_deg`. The supplied app does not treat hardware sway as a measured input.
- Telemetry ageing is measured using the PC's receipt clock. Do not subtract unsynchronised MCU and PC timestamps to claim a one-way network delay.

## Before physical integration

Reconcile this proposed encoding with the actual firmware, RF payload arrangement and course requirements. Agree real watchdog/lease/update rates, pin allocation, supported mass, reference convention, speed/acceleration/stopping limits and brake sequence. Verify local fault responses and the hardwired emergency stop. Complete the test pack with inhibited outputs and a constrained rig before powered missions. The PC dashboard is not an independent safety system.
