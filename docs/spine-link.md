# Spine link reference (RIO ↔ Orin UDP protocol)

This is the reference for anyone writing the **coprocessor end** of the Spine link: the Orin's companion node, the adapter that feeds TavSLAM (a library in TavSLAM's process, not a ROS node), or a synthetic stand-in such as a ROS 2 test node. It describes the protocol exactly as the robot-side code implements it, and the behaviour the robot side has that the code comments don't spell out.

Spine was formerly called **KatanaUDP**; old commits and notes use that name. TavSLAM is the team's name for the SLAM stack on the Orin.

Source of truth on the robot side (this repo):
- `src/main/java/frc/lib/SpineUDP/SpineUDP.java`: the protocol, sockets and threads. `VisionLinkProtocol` holds every offset.
- `src/main/java/frc/robot/Constants.java`, `VisionLinkConstants`: addresses, ports and rates for the bench build.
- `src/main/java/frc/robot/bench/SyntheticOdometrySource.java`: what the bench RIO puts into Stream 1 (a smooth synthetic path).
- `src/main/java/frc/robot/bench/SyntheticRawOdometrySource.java`: what the bench RIO puts into Stream 4 (the sensors of a four-module swerve driving that same path, with fault injection).
- `src/main/java/frc/robot/bench/BenchTriggerPulser.java`: what drives Stream 3 on the bench (60 Hz, optional DIO pulse).
- `src/test/java/frc/lib/SpineUDP/SpineUDPTest.java`: working encode/decode examples over loopback.
- `ros_ws/src/spine_link/test/data/spine-link-vectors.txt`: golden packets (field values and expected little-endian hex) that both ends' tests check.

This repo ships only **synthetic producers**. The production Stream 1 and Stream 4 sampler (real swerve encoders and gyro) and the production DIO camera pulser live in the robot project. They feed the same library classes, so everything below applies to them unchanged.

Source of truth on the coprocessor side: `ros_ws/src/spine_link/` (the companion and synthetic nodes, with `include/spine_link/protocol.hpp` mirroring `VisionLinkProtocol`) and `ros_ws/src/spine_interfaces/` (the ROS messages in §3).

---

## 1. What the link is for

The robot controller (a roboRIO 2 today; the library is also meant to run on SystemCore) drives the swerve drivetrain and owns the robot's pose estimate. An Orin-class coprocessor runs TavSLAM, which fuses camera AprilTag detections with the robot's odometry and produces a globally corrected field pose. Spine is the transport between them: four independent, one-directional UDP streams, each with its own socket and port.

| # | Name | Direction | Rate | Size | Default port (bound by) |
|---|---|---|---|---|---|
| 1 | Odometry | RIO → Orin | 200 Hz, fixed | 64 B | 5801 (Orin binds) |
| 2 | Vision pose | Orin → RIO | event-driven, one per fused result | 40 B | 5802 (RIO binds, all interfaces) |
| 3 | Trigger table | RIO → Orin | one per camera trigger pulse, ~60 Hz | 88 B | 5803 (Orin binds) |
| 4 | Raw odometry | RIO → Orin | 200 Hz, same thread and tick as Stream 1 | 168 + 48·N B; **360 B** for this robot's N = 4 | 5804 (Orin binds) |

- **Who reads what:** Stream 4 is TavSLAM's **only** odometry input (decision R17-2). Stream 1 is still sent (decision D1, 2026-12-03) for other users and the bench; TavSLAM ignores it. Revisit once Stream 4 has run on a robot.

- **Addresses:** the RIO sends to `kOrinIp`, which defaults to `10.105.83.11` (a placeholder; see §8), or `127.0.0.1` in simulation. The `Spine/orinHost` Preference overrides it at robot-program startup, so a real RIO can be pointed at a PC without redeploying. The roboRIO itself is `10.105.83.2` (team 10583).
- **Source ports:** RIO senders use ephemeral source ports, so don't filter on them. The RIO accepts Stream 2 datagrams from any source address.

**The overall loop:**
1. The RIO fires a hardware trigger on a DIO pin. That pulse exposes the cameras.
2. At the same moment, the RIO records the controller timestamp of the pulse and sends it in Stream 3.
3. On the Orin, the adapter (in TavSLAM's process) attaches that timestamp to the frame the pulse exposed, by an exact frame-count match (§3.1).
4. TavSLAM fuses those frames with the Stream 4 raw odometry, carrying each frame's timestamp through.
5. The companion node sends the fused field pose back in Stream 2, stamped with that trigger's timestamp, copied through unchanged.
6. The RIO feeds that pose into its pose estimator *at that timestamp* and replays its own odometry forward from there.

---

## 2. Wire format

### Conventions (all streams)
- **Byte order:** little-endian on the wire, always, on both ends. Never "native order."
- **Field types:** every field is exactly 8 bytes, either `int64` (two's-complement) or `float64` (IEEE-754 double). Every offset is a multiple of 8 and there is no padding, header, magic number, version field or checksum.
- **Packet identification:** a packet is identified only by the port it arrives on and its exact length. Stream 4's length depends on the module count N, which both ends take from configuration (fixed at 4 for this robot); a mismatched N shows up as a counted wrong-length datagram, never as a misparse.
- **Parsing:** read and write each field at its absolute byte offset. In C/C++, do **not** cast a struct over the buffer; use `memcpy` per field, or a packed struct with `static_assert`s on `offsetof` and `sizeof`. In Python, use `struct` with the `<` prefix.

### Types: sequence numbers are int64; timestamps are float64 seconds
- **Sequence numbers are `int64`:** `seq`, `packetSeq` and `triggerSeq`. Don't decode them as doubles. Stream 4's `status` bitfield is an `int64` too.
- **Timestamps are `float64` seconds, not integer microseconds or nanoseconds.** This applies to every timestamp field in every stream. Decoding a timestamp field as an `int64` produces garbage.
  - A `float64` holds a controller uptime to well under a microsecond for any realistic uptime, so precision is not a concern *as long as the value is never converted*.

### Stream 1: odometry, RIO → Orin, 64 bytes

| Offset | Field | Type | Unit / meaning |
|---|---|---|---|
| 0 | `seq` | int64 | Packet sequence number. 0 on the first packet after robot code starts, +1 per packet sent |
| 8 | `timestamp` | float64 | Controller time (s) at which the sensors were read (see §3) |
| 16 | `x` | float64 | m, odometry frame |
| 24 | `y` | float64 | m, odometry frame |
| 32 | `theta` | float64 | rad, wrapped to (−π, π], CCW positive |
| 40 | `vx` | float64 | m/s, odometry frame (not robot frame) |
| 48 | `vy` | float64 | m/s, odometry frame |
| 56 | `omega` | float64 | rad/s from the gyro, CCW positive |

**What the pose is:** pure wheel+gyro dead reckoning. It is **not** the RIO's vision-corrected pose; sending that would feed TavSLAM its own output. (The bench RIO sends a synthetic path instead; its fields are mutually consistent, but it is not a real robot.)
- **Frame:** it starts at `x = 0, y = 0` on the first tick, with `theta` equal to the gyro heading at that moment (not 0). It is never reset while the code runs.
- **Treat it as relative.** Use deltas between samples; its absolute origin is meaningless.
- **Rate:** 200 Hz with a fixed schedule. The sensors underneath refresh every 5 ms, so consecutive samples normally carry new data.
- **Sequence gaps:** a gap in `seq` means the packet was lost on the network, or the RIO's `send()` failed. Sequence numbers are not used up by skipped ticks.

### Stream 2: vision pose, Orin → RIO, 40 bytes

| Offset | Field | Type | Unit / meaning |
|---|---|---|---|
| 0 | `seq` | int64 | Orin-assigned. The RIO reads it but does not validate or reorder on it |
| 8 | `timestamp` | float64 | **Byte-for-byte copy** of the Stream 3 `timestamp` of the trigger that produced this pose |
| 16 | `x` | float64 | m, **field frame** (see below) |
| 24 | `y` | float64 | m, field frame |
| 32 | `theta` | float64 | rad, field frame, CCW positive |

**Field frame:** the pose replaces the robot's pose estimate outright (see §4), and PathPlanner and the drive code consume that estimate. So it must be in WPILib's field convention:
- Origin at the blue-alliance corner, +x pointing toward the red alliance wall, +y to the left looking downfield, θ counter-clockwise from +x.
- The frame does not flip for red alliance.

**Length:** the datagram must be **exactly 40 bytes**. Any other length is dropped (see §5).

### Stream 3: trigger table, RIO → Orin, 88 bytes

| Offset | Field | Type | Meaning |
|---|---|---|---|
| 0 | `packetSeq` | int64 | Packet counter, independent of trigger numbering. Starts at 0 |
| 8 + 16·i | `triggerSeq[i]` | int64 | i = 0..4, **most recent first** |
| 16 + 16·i | `timestamp[i]` | float64 | Controller time (s) of that trigger pulse |

- **Five triggers per packet.** Each packet carries the five most recent triggers, not just the newest, so a single dropped datagram loses nothing: every trigger appears in five consecutive packets.
- **Trigger numbering:** `triggerSeq` starts at 0 and increases by exactly 1 per pulse, with no gaps on the RIO side.
- **Empty slots:** until five triggers have fired, the unused slots are `triggerSeq = -1`, `timestamp = 0.0`.
- **Expected handling:** keep a `lastSeenTriggerSeq`, starting at -1. For each packet, take the entries with `triggerSeq > lastSeenTriggerSeq`, process them oldest-first (walk from i = 4 down to i = 0), then update `lastSeenTriggerSeq`. The `-1` sentinel is rejected by this rule automatically.
- **Coalescing:** the RIO may merge triggers under load, so one packet can carry two or more new triggers. That is expected; the table design covers it. Don't assume one new trigger per packet.

### Stream 4: raw odometry, RIO → Orin, 168 + 48·N bytes (360 B for N = 4)

The sensors underneath Stream 1, for the estimator's slip detection, per-module calibration and gyro scale/bias. Layout `stream4-provisional-d2845df-6.2`, as specified by TavSLAM in its handover of 2026-12-03, §2 (`docs/handover/SPINE_HANDOVER_2026-12-03.md`, kept locally and not in the public repo); provisional until TavSLAM's open questions on `NoMotionCount`, a separate `drive_current` stamp and the SystemCore IMU fields are settled. Sent on the Stream 1 thread in the same 200 Hz tick (Stream 4 first), with its own socket and its own `seq`.

**N:** the offset formulas below are general for N = 1..8 (the status bitfield has 8 drive and 8 steer bits). **This robot is fixed at N = 4** (decision D3): `Config.rawModuleCount` and the companion's `raw_module_count` both reject any other value at startup.

**Header:**
| Offset | Field | Type | Meaning |
|---|---|---|---|
| 0 | `seq` | int64 | 0 on the first packet after robot code starts, +1 per packet sent. Skipped ticks use up no number |
| 8 | `sample_ts` | float64 | Controller time (s) when the tick read its signals: one `SpineClock` read per tick |
| 16 | `status` | int64 | Bitfield, below |

**Per module i (base `24 + 48·i`, i = 0..N−1, YAGSL module-file order):**
| Offset | Field | Unit | Meaning |
|---|---|---|---|
| +0 | `drive_pos` | rad of wheel | Cumulative, never wrapped; forward roll positive; after gear reduction and inversion; **no wheel radius, no coupling compensation** |
| +8 | `drive_vel` | rad/s of wheel | Same conventions |
| +16 | `drive_current` | A | Signed torque-producing current. NaN if not sampled |
| +24 | `drive_ts` | s | Stamp of `drive_pos`; `drive_vel` and `drive_current` share it |
| +32 | `steer` | rad | (−π, π], CCW from above, 0 = wheel rolling toward robot +x; from the absolute encoder after offset and inversion |
| +40 | `steer_ts` | s | Stamp of `steer` |

**Pigeon (base `P = 24 + 48·N`; 216 for N = 4):**
| Offset | Field | Unit | Meaning |
|---|---|---|---|
| P+0, +8, +16 | `gyro_x`, `gyro_y`, `gyro_z` | rad/s | Robot frame: x forward, y left, z up, CCW positive |
| P+24 | `gyro_ts` | s | Stamp of `gyro_z` (x and y share it) |
| P+32, +40, +48 | `accel_x`, `accel_y`, `accel_z` | m/s² | Gravity included; send the Pigeon's value as is (no clipping: the consumer reads ±2 g as the rail) |
| P+56 | `accel_ts` | s | Stamp of the accelerometer axes |
| P+64 | `accum_z` | rad | Accumulated Z rotation, unwrapped |
| P+72 | `yaw` | rad | Fused yaw, unwrapped. Fallback only |
| P+80 | `yaw_ts` | s | Stamp of `yaw` (`accum_z` shares it) |

**SystemCore IMU (base `S = P + 88`; 304 for N = 4):** `sc_gx`, `sc_gy`, `sc_gz` (rad/s), `sc_ax`, `sc_ay`, `sc_az` (m/s², gravity included), `sc_ts` (s), at S+0 … S+48. **All seven NaN** until implemented, with status bit 19 clear; the space stays reserved so adding it later changes nothing.

**`status` bits (1 = good):** 0–7 drive OK for module 0–7; 8–15 steer OK for module 0–7; 16 gyro OK; 17 accel OK; 18 `accum_z`/`yaw` OK; 19 SystemCore IMU OK; 20 robot enabled; **21–63 zero**. A bit means **"the device's status code is OK and the signal is not stale"**. Always send the latest values even when a bit is 0; NaN only when no value has ever existed.
- **Resets.** On an encoder reset or a device reboot (a position jump because the source reset), clear that module's drive bit for that tick so the consumer re-anchors. On a heading reset (zero-heading), clear bit 18 (`yaw` and `accum_z`) for the tick the new value lands (Aiden, 2026-12-05).
- **Stale (added 2026-12-05, at TavSLAM's request).** Under tick-only stamps a held value looks fresh, so a sender that knows when a new frame arrived clears the group's bit once it has gone a bound without one, and sets it again on the next frame. The reference sampler's bound is `max(3, ceil(2.5 x 200 / applied Hz))` ticks: 15 ms at 200 Hz, 25 ms at 100 Hz. Only signals with a vendor new-frame indication can go stale (Phoenix: yes; REV SPARK: none exists in REVLib 2026, so a SPARK that stops sending keeps its bit). The wire layout and every other rule are unchanged; a receiver that already drops a signal whose bit is 0 needs no change.

**Units:** the wire is always radians, metres and seconds; convert on the RIO (rotations × 2π, degrees × π/180, G × 9.80665).

**Stamps: tick-only (decision D2, 2026-12-03).** Every `_ts` field is a controller time from `SpineClock`, and production sets **every `_ts` equal to `sample_ts`**. No vendor timestamp (Phoenix status-signal time, REV) goes on the wire, and the one-clock rule (§3) is unchanged. Whether Phoenix's clock equals the controller clock on SystemCore is **OPEN** until a clock test runs on real hardware; the per-signal `_ts` fields exist so that decision can change without a layout change. The consumer's invariants, which a sender must keep: `sample_ts` never decreases while `seq` rises; every `_ts ≤ sample_ts`; each `_ts` is non-decreasing. (Consequence noted by TavSLAM: under tick-only a re-read value with no new CAN sample looks fresh to the consumer; totals stay right, rate statistics see it as noise.)

**Raw values only:** no latency compensation, averaging or filtering. Repeats are fine.

The bench's `SyntheticRawOdometrySource` sends tick-only stamps by default; its opt-in `TIERED` mode (Tier 2 values and `accel_ts`/`yaw_ts` updating every second tick, still controller times) is test stimulus for the consumer's de-duplication only, never the contract.

---

## 3. Time: one clock, owned by the robot controller

This is the part most likely to be got wrong.

- **One clock.** The robot controller's clock is the only clock in the system. Every timestamp on the wire was produced by the RIO calling `MathSharedStore.getTimestamp()`. On the roboRIO that is the FPGA clock, normally in seconds since the controller booted. One roboRIO 2 read about 4.97e12 s instead (MEASURED on Robuzz's roboRIO, 2026-12-08), which rounds every stamp to 0.98 ms; see section 8. What backs this clock on SystemCore is UNVERIFIED.
- **No clock sync.** There is deliberately no clock synchronization and no offset estimation anywhere. Adding them would reintroduce the very problem the design exists to avoid.
- **Not Unix, ROS or wall-clock time.** It is not comparable to the Orin's clock, and it is not monotonic across RIO reboots: on the roboRIO it restarts near 0 when the RIO reboots (SystemCore UNVERIFIED). Restarting only the robot program does *not* reset it, but it *does* reset every sequence number to 0 and the Stream 1 odometry origin.
- **Treat it as opaque.** A controller timestamp is an opaque value you may compare with other controller timestamps and copy. Never convert it to or from your own clock.
- **Echo it exactly.** The Stream 2 `timestamp` must be the exact 8 bytes the RIO sent in Stream 3 for that frame's trigger.
  - Don't recompute it, add latency to it, round it, or store it in a `float32`.
  - Don't carry it through a ROS `builtin_interfaces/Time` (split into sec/nanosec and rebuilt); that does not return the same double bit-for-bit.
  - Keep the original `float64`, or the raw 8 bytes, alongside the frame and write it back out unchanged.
  - A wrong timestamp does not raise an error on the RIO. It silently shifts every correction in time and degrades the pose.
- **Pose timestamps are RIO-original.** A Stream 2 timestamp is attached exactly once, upstream at the adapter, by an exact frame-count -> trigger-table match, before TavSLAM ever sees the frame (§3.1). Nothing downstream of that lookup may touch, re-derive or round-trip it through `builtin_interfaces/Time`. Nothing on the Orin pairs anything by time, on any clock.
- **Detecting a RIO restart.**
  - On Stream 1, the same idea with a wider window (Stream 1 runs at 200 Hz): the RIO is treated as restarted if `seq` is more than 50 behind the last one, or `seq` went back while `timestamp` went forward, or `seq` went forward while `timestamp` went back. Reset your odometry tracking. Any other `seq <= last` is a duplicate or reordered packet; drop it. The companion reports a Stream 1 restart as a `LinkEvent` only; `rioRestarts` counts Stream 3 detections, since those are what reset protocol state.
  - Stream 4 uses exactly the Stream 1 rules on (`seq`, `sample_ts`), tracked separately. A Stream 4 restart is also a `LinkEvent` only.
  - On Stream 3, the RIO is treated as restarted if either `triggerSeq[0] < lastSeenTriggerSeq - 5` (the sequence went back further than one table, which LAN reordering can't produce), or `triggerSeq[0] <= lastSeenTriggerSeq` while `timestamp[0]` is greater than the newest timestamp seen (the sequence went back but RIO time went forward, which a reordered packet can't produce), or `triggerSeq[0] > lastSeenTriggerSeq` while `timestamp[0]` is less than the newest timestamp seen (the sequence went forward but RIO time went back: the RIO rebooted and the first packets of the new run were missed). Reset `lastSeenTriggerSeq` to -1 and discard every trigger kept from the old run. Any other packet with `triggerSeq[0] <= lastSeenTriggerSeq` is a duplicate or reordered packet and adds nothing.
  - All these tests use RIO data only; none reads an Orin clock.
- **Synthetic stand-ins:** use the timestamps from Stream 3; never generate your own. A test node that sends Stream 2 without first receiving Stream 3 has no valid timestamp to send. The RIO's unit tests fake one as "now minus 50 ms" only because they run inside the RIO process. The repo's `SyntheticPoseNode` takes each timestamp from `spine/triggers` by exact `triggerSeq`, standing in for the adapter and TavSLAM.

### 3.1 The timestamp pipeline on the Orin

```
RIO --Stream 3--> companion --triggers--> adapter --frame + float64--> TavSLAM
                                                                               |
RIO <--Stream 2-- companion <------------ fused_pose (FusedPose) --------------+
```

1. **Companion (the Spine UDP node)** receives Stream 3, applies the §2 read rule, and publishes each new trigger once, oldest first, as `spine_interfaces/SpineTrigger` on `spine/triggers`:
   ```
   int64   trigger_seq           # triggerSeq from Stream 3
   int64   packet_seq            # packetSeq of the Stream 3 packet it first arrived in (logs only)
   float64 controller_timestamp  # the Stream 3 timestamp, bit-for-bit
   ```
   It also publishes Stream 1 as `spine_interfaces/SpineOdometry` on `spine/odometry` (`seq`, `controller_timestamp` and the six motion fields, same units as §2), and Stream 4 as `spine_interfaces/SpineRawOdometry` on `spine/raw_odometry` (every field of §2's Stream 4, per-module arrays `float64[4]`, `module_count` always 4, every stamp a bit-for-bit `float64`). None of these messages has a `header`, so there is no Orin receive time for anyone to pair against.
2. **Adapter** (outside this repo) gives each camera frame its trigger's `controller_timestamp` by an exact frame-count match, and hands TavSLAM the frame plus that float64.
3. **TavSLAM** (outside this repo) computes with that timestamp and outputs the fused pose carrying the same float64, as `spine_interfaces/FusedPose` (§3.3).
4. **Companion** copies `FusedPose.controller_timestamp` into Stream 2 bytes 8..15 as its exact 8 bytes. It does no pairing, lookup, arrival-time estimation or tolerance window, and never reads an Orin clock for protocol time.

**Carrier rule:** at every hop the timestamp travels in a real `float64` field. Never put it in `header.stamp` or any `builtin_interfaces/Time`: that type is sec+nanosec, so a double written into it is rounded to the nearest nanosecond and does not come back bit-for-bit. CDR serializes a `float64` as its raw IEEE-754 bits, so a `float64` field is exact across ROS.

### 3.2 Interface to the upstream nodes (adapter and TavSLAM)

The adapter and TavSLAM are outside this repo, and how they work internally is their authors' business. This is everything the companion gives them and expects back.

**Transport (Aiden, 2026-12-09):** the adapter is not a ROS node; it runs with the detector and TavSLAM in one process. Stream 4, triggers, fused poses and the session rows will cross to and from that process through shared-memory rings ([shm-ring.md](shm-ring.md), PROPOSED, not built). The ROS topics below stay: they are what the bench, the tests and the logs use today, and the timestamp rules are the same on both paths.

**The companion provides:**
- `spine/triggers` (`SpineTrigger`): each new trigger exactly once per RIO run, in increasing `trigger_seq` order.
  - A gap in `trigger_seq` means five or more Stream 3 packets in a row were lost (counted as `triggersMissed`).
  - A `trigger_seq` that goes backwards means the RIO restarted.
- `spine/odometry` (`SpineOdometry`): every Stream 1 packet, with its controller timestamp.
- `spine/raw_odometry` (`SpineRawOdometry`): every accepted Stream 4 packet (duplicates and reordered older packets dropped), with all its controller timestamps. **TavSLAM's odometry input.**
- `spine/events` (`LinkEvent`): RIO restarts, trigger and odometry gaps, decode errors, and trigger stalls.

**The companion expects:**
- `fused_pose` (`FusedPose`, §3.3).
- `controller_timestamp` must be the exact float64 received on `spine/triggers` for the trigger that exposed the frame, carried in `float64` fields end to end (the carrier rule above).
- Poses the companion can't use are withheld and counted (§3.3), never corrected.

**Optional:** if the upstream side publishes `spine/adapter_stats` (a `spine_interfaces` message carrying at least `frames_unpaired`), `spine_stats` forwards it to NT as `Spine/Orin/framesUnpaired`.

### 3.3 FusedPose contract (what the companion consumes)

The companion subscribes to `fused_pose` as `spine_interfaces/FusedPose`. In production that is TavSLAM's output (remapped in `orin.launch.py`); in test it's `SyntheticPoseNode` publishing the same type on the same topic.

```
float64 controller_timestamp  # RIO time of the trigger that exposed the frame; the adapter's float64, unmodified
int64   trigger_seq           # informational only (logs); the companion never looks it up
float64 x                     # m, map frame (see field_from_map below)
float64 y                     # m
float64 theta                 # rad, CCW positive
bool    valid                 # false = no fix
```

For each message, the companion applies these steps in order. A message that fails a step is withheld (not sent) and counted under `Spine/Orin/*` (§6):

1. **No fix:** `valid` is false, or `x`, `y` or `theta` is not finite -> `withheldNoFix`.
2. **Bad timestamp:** `controller_timestamp` is NaN -> `withheldBadTimestamp`. There is no lookup or matching here; the only lookup happened in the adapter.
3. **Stale:** `newest_trigger_ts - controller_timestamp > max_age_s` (default 1.4 s, under the RIO's 1.5 s) -> `withheldStale`. This compares RIO time only with RIO time. If no trigger has arrived since the companion started or the RIO last restarted, the pose is also withheld as stale.
4. **Order gate:** `controller_timestamp <= last_sent_ts` -> `withheldOutOfOrder`. The companion never sends a pose older than, or equal to, one it has already sent (see §4 for why). On a detected RIO restart the gate is kept if the new run's trigger times are still later than the last sent pose (a robot-program restart: the RIO clock kept running), and reset only if RIO time went backwards (a reboot), since otherwise the new run could never send anything.
5. **Field frame:** apply the static 2-D transform `field_from_map_{x,y,yaw}` (default identity) to `x`, `y` and `theta`, so Stream 2 is in the WPILib field frame (§2).
6. **Encode** the 40-byte Stream 2 packet: the companion's own `seq`, then `controller_timestamp` as its exact 8 bytes (little-endian bit copy, no arithmetic), then `x`, `y`, `theta`.
7. **Send** to `rio_address:5802` -> `posesSent`, or `sendErrors` on failure.

If there is no pose, or no good pose, nothing is sent: silence is the no-fix signal (§4).

---

## 4. What the RIO does with a Stream 2 pose

1. **Receive (network thread).** A daemon thread blocks in `receive()`. For each datagram it:
   - drops it if the length is not exactly 40;
   - drops it if the timestamp is NaN, in the future, or more than 1.5 s old, measured against the RIO's clock at arrival;
   - drops it if `x`, `y` or `theta` is not finite;
   - otherwise copies it into a lock-free 64-slot ring. If the ring is full, the packet is dropped.
   Every drop is counted (§6).
2. **Apply (main robot loop, 50 Hz).** Once per 20 ms loop, the ring is drained in arrival order. Each pose is passed to WPILib's `SwerveDrivePoseEstimator.addVisionMeasurement(pose, timestamp, stdDevs)` with **std-devs of 0.0**.
3. **Why 0.0 std-devs work.** The estimator's closed-form Kalman gain per axis is `q / (q + sqrt(q·r))`, where `r = stddev²`. With `r = 0` and nonzero state std-devs `q`, the gain is exactly 1. The estimator also records its own odometry for the last 1.5 s. So a pose stamped at time *t*:
   - *replaces* the estimate at time *t* (TavSLAM has already fused odometry, so it isn't blended again);
   - then has the RIO's odometry since *t* replayed on top.
   The result is the Orin's pose with its latency compensated. With end-to-end latency L, the pose the robot drives on is the Orin pose from time *t* plus L of local odometry.

**Consequences for the sender:**
- **Send poses in timestamp order.** When WPILib accepts a measurement at time *t*, it **deletes every vision update newer than *t***. A late-arriving older pose therefore rolls back any newer correction already applied. The RIO does not reorder, dedupe or check `seq`. If you might produce an older result after a newer one, drop the older one on the Orin side. The companion's order gate (§3.3) does exactly this.
- **Keep end-to-end latency well under 1.5 s.** Older poses are dropped on arrival, and WPILib would ignore them anyway.
- **Every pose is trusted completely.** There is no outlier rejection on the RIO beyond the validity checks above. One bad pose teleports the robot's estimate, and PathPlanner will steer toward it. Gate quality on the Orin.
- **There is no "no fix" message.** If you have nothing good, send nothing. When Stream 2 goes quiet, the RIO continues on odometry alone. It has no link-health timeout and no fallback behaviour.

---

## 5. Delivery guarantees (there are none beyond UDP's)

- **No retransmission, acknowledgement, handshake or heartbeat** on any stream. Each side just sends. Ports can come up in any order, and neither side waits for the other.
  - A session handshake over NetworkTables (not over these streams) is built and tested in simulation (2026-12-13), and off by default on both ends: see `docs/session-handshake.md`. It changes no stream, no layout and no rate.
- **Loss:**
  - Stream 1: lost samples are simply gone. Use `seq` gaps to notice.
  - Stream 3: loss is harmless unless five or more consecutive packets are lost.
  - Stream 2: a lost pose is a missed correction; nothing retries it.
  - Stream 4: like Stream 1; `seq` gaps are counted (`rawSeqGaps`).
- **Reordering and duplication** are possible in principle on a switched robot LAN, though rare.
  - Stream 1: order by `seq`.
  - Stream 3: the `triggerSeq > lastSeen` rule handles both.
  - Stream 2: see the ordering requirement in §4.
- **Nothing listening:** the RIO's send sockets are unconnected, so ICMP port-unreachable errors don't come back to it. If nothing is listening on 5801 or 5803, packets are silently discarded and the RIO's send counters look healthy. You can't infer from the RIO side that the Orin is receiving.
- **Rates are not negotiable** from the Orin side. Streams 1 and 4 are fixed at 200 Hz, and Stream 3 follows the physical trigger rate of 60 Hz.

---

## 6. Observing the RIO side

The RIO publishes counters to NetworkTables under the `VisionLink` table, about once per second:

| Topic | Meaning |
|---|---|
| `odomSent`, `odomSendErrors`, `odomSkipped` | Stream 1 send health |
| `odomLateTicks` | 5 ms schedule slips |
| `odomStaleTicks` | Ticks where no sensor value had changed |
| `rawSent`, `rawSendErrors`, `rawSkipped`, `rawStaleTicks` | Stream 4 send health (same thread as Stream 1, so `odomLateTicks` covers both) |
| `trigSent`, `trigSendErrors`, `trigRecorded`, `trigSeqlockRetries`, `trigLateTicks` | Stream 3 |
| `poseRecvd` | Stream 2 poses accepted |
| `poseDroppedSize` | Dropped for wrong length |
| `poseDroppedStale` | Bad or old timestamp, or non-finite pose |
| `poseDroppedRingFull` | Main loop didn't drain in time |
| `*ThreadAllocBytes` | Per-thread allocation gauges (should stop climbing) |

If you're building a stand-in and `poseDroppedSize` or `poseDroppedStale` climbs, your encoding or your timestamp handling is wrong.

The bench RIO also publishes, under `SpineBench`:

| Topic | Meaning |
|---|---|
| `poseOutOfOrder` | Stream 2 poses whose timestamp was `<=` the newest one already seen. The RIO-side end-to-end check of the Orin's ordering guarantee; should stay at 0 |
| `visionPose`, `visionPoseAgeSec`, `visionPosesSeen` | Latest Stream 2 pose as `[x, y, theta]`, controller time minus its timestamp (-1 before the first), and poses drained |
| `odomPose` | The synthetic Stream 1 pose as `[x, y, theta]`, for side-by-side viewing |
| `rawFault/*` | Writable Stream 4 fault injection (all off by default): `skipProbability`, `clearDriveMask`, `clearSteerMask`, `nanCurrentMask`, `stuckDriveMask`, `accelRail`, `clearImuBits`, `forceEnabled` (−1 follow the DS), and the one-shots `encoderResetModule` and `backwardStamp` (the latter deliberately breaks the stamp invariant) |
| `pausePulser` | Writable: stops recording triggers (the bench pulser is otherwise never paused, enabled or not), to exercise the Orin's trigger stall check |
| `poseSessionGated` | Only with `Spine/sessionEnabled` true: Stream 2 poses the RIO did not apply because its session view was not LIVE or the pose was older than the start trigger S (layer 3 of the session gates) |

### Orin side: `Spine/Orin/*`

The `spine_stats` node connects to the RIO as an NT4 client (`nt_server`, with a team-number fallback of 10583) and publishes these integer topics about once per second. They cover only what the Orin knows, so they don't duplicate `VisionLink/*`.

| Topic | Meaning |
|---|---|
| `posesSent` | Stream 2 poses handed to the socket |
| `withheldNoFix` | `FusedPose` with `valid = false` or a non-finite pose |
| `withheldBadTimestamp` | `FusedPose` with a NaN `controller_timestamp` |
| `withheldStale` | Older than `max_age_s` relative to the newest trigger, or no trigger yet |
| `withheldOutOfOrder` | Failed the order gate (`ts <= last sent`) |
| `framesUnpaired` | Frames the adapter dropped for having no matching trigger. Present only if the adapter publishes `spine/adapter_stats` |
| `odomRecvd`, `odomSeqGaps` | Stream 1 packets received, and missing `seq` values |
| `trigRecvd`, `triggersMissed` | Stream 3 packets received, and `triggerSeq` values never seen (5+ packets lost in a row) |
| `decodeErrors` | Wrong-length datagrams on any stream, or a Stream 3 packet whose entries aren't consecutive and descending |
| `rawRecvd`, `rawSeqGaps`, `rawDecodeErrors` | Stream 4 packets received, missing `seq` values, and wrong-length datagrams (also in `decodeErrors`) |
| `trigStalls` | Trigger stall episodes: Stream 4 flowing for over 0.5 s of RIO time while the newest trigger is over 0.5 s old, or no trigger has been seen at all. RIO time only. Each episode also emits a `TRIGGER_STALL` event whose detail carries the Stream 4 enabled bit; "robot disabled" means the pulser may be gated on enable, which R17-5 forbids |
| `sendErrors` | Stream 2 `sendto` failures |
| `rioRestarts` | RIO restarts detected on Stream 3 (Stream 1 detections are logged as events) |
| `statsAgeMs`, `heartbeat` | Health of the stats path itself |
| `sessionState`, `sessionFault` | Session core state (0 NOT_READY, 1 WAIT_RIO, 2 REQUESTING, 3 MATCHING, 4 CONFIRMING, 5 LIVE, 6 BACKOFF) and the fault code shown to the operator (0 none; 1 FAILURES, 2 NO_SESSION, 3 CAP_REACHED, 4 TAVSLAM_NOT_READY, 10 RING_FULL, 11 RING_STALE_CONSUMER, 12 RING_VERSION, 13 RING_STALE_PRODUCER). With `session_enabled` false the session counters stay 0, except that with `shm_rings` on the core still runs (state NOT_READY or WAIT_RIO, and TavSLAM restarts are counted) |
| `sessionStarts`, `sessionLives`, `sessionFailuresTotal`, `sessionRestartsRio`, `sessionRestartsTavslam`, `sessionClockBackwards` | Session handshake counters (`docs/session-handshake.md`) |
| `withheldSessionNotLive`, `withheldSessionNotInTable`, `withheldSessionBeforeStart` | Poses the Stream 2 session gate withheld (layer 2): not LIVE; stamp not a trigger of this run; trigger before the start trigger S |
| `ringWritten`, `ringUnwritten`, `ringFullEvents`, `ringNotAttached`, `ringResyncs`, `ringRecordsSkipped` | Shared-memory rings to TavSLAM (`docs/shm-ring.md`): records written; records NOT written (full ring or stalled consumer, cumulative, never reset); entries into RING_FULL; records skipped before TavSLAM attached (not a fault); gaps the companion saw as a consumer; records from `/tavslam.*` the companion dropped unread (too long, unknown type or undecodable) |

With the handshake on, `spine_stats` also relays `/Spine/Session/rio` and `/Spine/Session/orin` (`int[]` rows, `docs/session-handshake.md` section 9) and mirrors the Orin row under `Spine/Orin/session/{state, reqN, failures, lastReason, fault, tavslamCamMask, liveStartSeq}`. The `/Spine/Session/orin` topic does not exist on NT until the companion sends its first row.

`spine_stats` also subscribes read-only to the RIO's `VisionLink/*`, and writes both ends side by side into rotating JSON Lines logs on the Orin (`spine_logs/`, 10 MB x 20 files by default), together with every `LinkEvent` (RIO restart, trigger or odometry gap, decode error, trigger stall) and NT connects and disconnects. That makes "the RIO sends fine but the Orin never receives" easy to spot afterwards. `ros_ws/scripts/pull_logs.sh` copies them to another machine (rsync over SSH). Whether that pull becomes part of the match routine, or the logs stay Orin-only, is still an **open decision**; see `ros_ws/README.md`.

The companion also publishes `/diagnostics` (`diagnostic_msgs/DiagnosticArray`), WARN when a RIO stream (1, 3 or 4) stops or a trigger stall is active, for standard ROS tooling.

---

## 7. Robot-side design constraints (why the code looks the way it does)

You don't need to reproduce these, but they explain choices that constrain the protocol:

- **Zero allocation, lock-free threads.** Every Spine thread on the RIO is measured at zero bytes allocated in steady state, and the hot paths take no locks. That rules out variable-length or self-describing packets: fixed-size records at fixed offsets are decoded straight from preallocated off-heap buffers. (Stream 4's size depends on the module count, but it is fixed for a given robot's configuration, so the same holds.) Please don't propose JSON, protobuf or variable-length framing.
- **Seqlock on the trigger table.**
  - One thread (the pulser, driven by a hardware-timer alarm) writes trigger records. The Stream 3 sender thread reads them.
  - The writer bumps a version counter to odd, writes the slot, then bumps it back to even.
  - The reader copies the table, then retries if the version was odd or changed during the copy.
  - A packet is therefore always an internally consistent snapshot: entries are consecutive, `triggerSeq` descends by exactly 1, and each timestamp belongs to its sequence number. On the Orin side, you can rely on that consistency within one packet.
- **Periodic threads use the HAL notifier**, scheduled from `SpineClock`. On the roboRIO that is the FPGA clock, the same one the timestamps come from, which is why Stream 1's 5 ms cadence and its timestamps agree with each other. On SystemCore the same code runs, but that both share one timebase there is UNVERIFIED.
- **Stream 2 hand-off** from the network thread to the 50 Hz main loop goes through a single-producer/single-consumer ring. That, plus the drain cadence, is why a pose can wait up to about 20 ms on the RIO before it is applied. This latency is compensated automatically, because the replay works from the timestamp, not the arrival time.

---

## 8. Status: done vs. not done

**On real hardware** (labels: READ, MEASURED with the machine, UNVERIFIED, ROUGH):
- The RIO side of Streams 1-3 has run on a **roboRIO 2**, with the link threads at zero allocation (reported by Aiden, 2026-12-03). The details of that run (which coprocessor, counters) are not recorded here.
- **Stream 4 on a roboRIO 2, inside the Robuzz robot project (2026-12-08, robot disabled, about 16 minutes).** The production sampler (four drive SPARK MAXes, four steer SPARK MAXes with Through Bore absolute encoders, a Pigeon 2) filled Stream 4, sent it to `127.0.0.1` (no Orin) and wrote every datagram to the raw log on a USB drive. MEASURED on Robuzz's roboRIO: the odometry thread allocated nothing after startup, the logger dropped nothing, CAN utilisation was about 48 % at Tier 1 200 Hz and Tier 2 100 Hz, and the SPARK configuration check passed on all 8 SPARKs.
- **That roboRIO's clock was faulty.** `MathSharedStore.getTimestamp()` read about 4.97e12 s, so every stamp rounded to 0.98 ms, and every notifier loop (the 200 Hz odometry thread, the 60 Hz pulser, the 50 Hz main loop) ran at about 38.4 Hz (MEASURED). No rate, jitter, latency or staleness number from that session is valid, and its data is not 200 Hz data. A spare roboRIO 2 ran the same build at 199.7 Hz with a normal clock (MEASURED, spare roboRIO, no CAN devices and no camera). That the slow loops come from the clock is ROUGH.
- **Power cut:** cutting the roboRIO's 12 V with the raw log open left every earlier segment readable and lost at most one 2 s sync window (MEASURED, spare roboRIO, FAT32 USB drive).
- **Never run on an Orin.** The Orin side (companion, stats, stall check) has run only on x86 PCs.

**Implemented and tested on a desktop:**
- The RIO side of all four streams:
  - loopback encode/decode tests;
  - a seqlock stress test under tens of millions of forced collisions;
  - zero-allocation measurement per thread;
  - a check that the odometry math matches WPILib's to 1e-9;
  - a check that zero std-devs give gain = 1, and that the replay works;
  - Stream 4: the encoder against TavSLAM's own 11 golden datagrams byte for byte, the sender (its own port and `seq`, skipped ticks use no number), the N = 4 config check, and the allocation test with Stream 4 running.

**Coprocessor side, implemented and tested on x86 (Ubuntu 26.04, ROS 2 Lyrical):**
- `ros_ws/` (see `ros_ws/README.md`): `spine_interfaces`; `spine_link` (the companion node, a synthetic fused-pose node that plays the adapter+TavSLAM role, and ROS-free protocol / trigger-table / order-gate / pipeline code); `spine_stats` (`Spine/Orin/*` over NT4, rotating JSONL logs); `spine_bringup` (launch files, parameters).
- gtests: golden vectors (Stream 4 included), bit-exact timestamp echo, every trigger-table case in the plan, the order gate, the companion's withhold pipeline, Stream 4 length and module-count checks, and the trigger stall detector. pytest: the JSONL logger and the stats mapping.
- A `launch_testing` integration test: a Python fake RIO drives the composed companion and synthetic nodes over loopback UDP, with coalesced, duplicate, reordered and lost trigger packets, a junk datagram and a robot-program restart, plus Stream 4 with a wrong-length datagram, a `seq` gap, a run that starts with no triggers and a trigger pause while disabled. It checks that every Stream 2 datagram is 40 B, that every timestamp is bit-identical to a sent trigger's, that timestamps strictly increase, that `spine/raw_odometry` carries Stream 4 with bit-exact stamps, and that each injected fault is counted (exactly two trigger stalls). In December 2026 the suite was also run against ROS 2 Jazzy on Ubuntu 24.04 (GCC 13) as a local stand-in; CI runs Lyrical.
- **Bench RIO** (`frc.robot.bench`): a synthetic Stream 1 source, a synthetic Stream 4 source with fault injection, a 60 Hz trigger pulser (DIO optional; runs whether or not the robot is enabled, as R17-5 requires) and a Stream 2 monitor. It runs in simulation and builds for the roboRIO.
- **Golden vectors** in `ros_ws/src/spine_link/test/data/spine-link-vectors.txt`, checked by both the Java and the C++ tests.
- **Stream 4 end to end in simulation (2026-12-03, Ubuntu 24.04, ROS 2 Jazzy as a stand-in for Lyrical):** `./gradlew simulateJava` plus `bench.launch.py sim:=true` for 60 s:
  - `Spine/Orin/rawRecvd` 12000 with `rawSeqGaps`, `rawDecodeErrors` and `decodeErrors` at 0;
  - `VisionLink/rawSendErrors` and `rawSkipped` at 0;
  - Streams 1-3 unchanged (`poseDropped*` and `SpineBench/poseOutOfOrder` at 0);
  - the link threads' allocation gauges flat after warm-up.
  - Setting `SpineBench/pausePulser` produced exactly one `trigStalls` and a `TRIGGER_STALL` event ("robot disabled: the pulser may be gated on enable"); triggers resumed when it was cleared.
- **End to end in simulation (2026-09-29):** `./gradlew simulateJava` plus `bench.launch.py sim:=true` for about 45 s: `VisionLink/poseRecvd` 1172 with every `poseDropped*` counter at 0, `SpineBench/poseOutOfOrder` 0, and `Spine/Orin/*` visible in NT. The link threads' allocation gauges stayed flat after startup.

**Bench workflows (PC as a fake coprocessor):**
- **Sim:** run `./gradlew simulateJava` (Orin host `127.0.0.1`) alongside `source ros_ws/scripts/env.sh && ros2 launch spine_bringup bench.launch.py sim:=true`. Under WSL2, `networkingMode=mirrored` is required, and `env.sh` switches Fast DDS to shared memory because WSL2 doesn't deliver DDS discovery multicast.
- **Real RIO:** deploy the bench build, set the `Spine/orinHost` Preference to the PC's IP, restart the robot code, and run `bench.launch.py` on the PC (defaults to the RIO at 10.105.83.2).
- **Healthy link:** `VisionLink/poseRecvd` climbs; `poseDroppedSize`, `poseDroppedStale` and the bench's `poseOutOfOrder` stay at 0; `VisionLink/rawSent` and `Spine/Orin/rawRecvd` climb with `rawDecodeErrors` and `trigStalls` at 0; `Spine/Orin/*` is visible in NT. With the synthetic node's default latency jitter, `Spine/Orin/withheldOutOfOrder` climbs too; that is the order gate working.
- **On-robot acceptance for the production pulser (R17-5):** disable the robot and confirm `VisionLink/trigRecorded` keeps climbing and `Spine/Orin/trigStalls` stays at 0. A `TRIGGER_STALL` event that says "robot disabled" means the pulser is gated on enable. The RIO half has been seen: on 2026-12-08 Robuzz's pulser recorded triggers for the whole disabled session (MEASURED, Robuzz's roboRIO, at the faulty 38 Hz, DIO off). The Orin half (`trigStalls` at 0 with a real companion) waits for an Orin. The pulse itself (width, active-low polarity, the cameras' minimum) still needs a scope on the trigger line.

**Not done or unverified:**
- **Never run on an Orin.** `sample_ts` and trigger jitter on a roboRIO with a healthy clock, and trigger pulse timing, are unmeasured; CAN load is measured only with the robot disabled (above). The Isaac ROS container path (`setup_host.sh --isaac`: Ubuntu 24.04 with NVIDIA's Lyrical build) and the `--plain` Docker path are written but unexercised.
- **SystemCore:** the code targets the roboRIO today (the build deploys to a `RoboRIO` target), and the robot stays on a roboRIO 2 for now (decision D4: wording only, no build or address change). Statements here about the clock (FPGA time, reset near 0 on reboot, the notifier's timebase), the FPGA-timed trigger pulse and the roboRIO's address `10.105.83.2` are roboRIO facts; their SystemCore equivalents are UNVERIFIED. SystemCore is expected to have five CAN 2.0 buses and no CAN FD this season (work order v4, UNVERIFIED on hardware), so the roboRIO's single bus is the worst case for CAN load. Code comments in `SpineUDP.java` and the pulser carry the same roboRIO wording; they are left as they are because the Robuzz copy must match them byte for byte.
- **Production Stream 4 sampler:** a vendor-neutral core lives in this repo (`frc.robot.reference`); the vendor adapters live in each robot project (Robuzz: `frc.robot.spine` for Robot A, `frc.robot.robotb` for Robot B, never on hardware). Per-vendor facts are in `docs/reference/vendor-notes.md`.
- **Phoenix clock vs. controller clock (O-1):** OPEN until a clock test runs on SystemCore. Stream 4 stays tick-only until then (§2).
- **Adapter and TavSLAM:** outside this repo. The interface to them is §3.2.
- **Orin address:** `kOrinIp = 10.105.83.11` is a placeholder. The Orin must be given that static address, or the constant (or the `Spine/orinHost` Preference) changed.
- **Trigger wiring:** `kTriggerDioChannel` is disabled (-1) on the bench until the cameras are wired. The 100 µs pulse width has not been checked against the cameras' minimum.
- **No protocol versioning.** Changing any layout means changing both ends in lockstep; nothing detects a mismatch except the size checks. The golden vectors catch drift between the two codebases, not between deployed builds.
