# Vendor notes for the Stream 4 adapters

The adapters are thin seams over each vendor's API, feeding the vendor-free sampler core (`frc.robot.reference`). Written 2026-12-05; curated 2026-12-08 with the first hardware results (work order v4, step F).

**Claim labels:**
- **READ (javap):** checked against the vendor jar: REVLib 2026.0.5, Phoenix 6 26.3.0. **READ (Robuzz):** in the Robuzz code, branch `spine-integration`.
- **MEASURED:** with the machine named: PC-WSL simulated devices, or Robuzz's roboRIO 2 (2026-12-08, robot disabled).
- **UNVERIFIED:** not checked.
- **ROUGH:** an estimate; the arithmetic is shown.

**Where the code lives** (packaging decision, work order v4: adapters per robot project; no vendordeps in this repo, so D7 is moot):
- Robot A (Robuzz: REV SPARK MAX + NEO drive and steer, REV Through Bore absolute encoder on each steer SPARK, Pigeon 2): Robuzz `frc.robot.spine`. Ran on Robuzz's roboRIO on 2026-12-08, disabled.
- Robot B (Kraken X60 drive, CANcoder or Thrifty magnetic encoder steer, Pigeon 2, under YAGSL): Robuzz `frc.robot.robotb`. Compile-checked and sim-tested there, **never on hardware**; for Robot B these notes are documentation only. Whether those files stay compiled in Robuzz is Aiden's call (work order v4 asked for docs-only files).

**First hardware results (Robot A, MEASURED on Robuzz's roboRIO 2, 2026-12-08, disabled, about 16 minutes):**
- The SPARK configuration check read back all 8 SPARKs before and after the rate step: OK, so the rate step did not change Robuzz's own configuration.
- The Pigeon reported applied rates of 200 Hz (gyro z), 100 Hz (accel x) and 100 Hz (yaw) after `setUpdateFrequency` (from the start marker; `getAppliedUpdateFrequency`, as Phoenix reports it).
- The odometry thread allocated nothing after startup (`VisionLink/odomThreadAllocBytes` flat at 10,112 B), with every adapter running.
- CAN utilisation about 48 % at Tier 1 200 Hz and Tier 2 100 Hz, no bus-off, no TX-full, no errors (section "CAN cost" below).
- That roboRIO's clock was faulty and its loops ran at about 38 Hz instead of 200 Hz (see `docs/spine-link.md` section 8). Counts per second taken on the robot (Pigeon frame rates, value changes per second) are therefore capped by the 38 Hz sampling and are not valid here.

## Common to all adapters

| Topic | What the code does |
|---|---|
| Reading model | A getter returns the newest cached CAN frame. The sampler polls every seam on the 200 Hz tick and never waits for frames. Rates are raised on the device (`applyUpdateRates`) |
| Stamps | Tick-only (D2): no vendor time on the wire |
| Status bit | The device status is OK and, where the vendor reports new frames, the signal is not stale (see `spine-link.md`) |
| Allocation | Measured per adapter in sim, below. The roboRIO gauge (`VisionLink/odomThreadAllocBytes`) is the real check: flat with every Robot A adapter running (MEASURED, Robuzz's roboRIO, 2026-12-08). With no SPARKs or Pigeon on the bus the odometry thread allocates on the error path (about 260 kB/s, MEASURED on the spare roboRIO); accepted, since it only happens when devices are missing |
| Thread safety | Phoenix: each adapter uses its **own clones** of the StatusSignals, because they are not thread-safe (READ, CTRE javadoc). REV: two threads calling getters on one SPARK is undocumented (UNVERIFIED); T1 step "two threads" checks for anomalies |

## SPARK MAX + NEO drive (Robot A: `RevDriveSignals`)

| Item | Value |
|---|---|
| Units | `getEncoder().getPosition()` / `getVelocity()` in Robuzz's conversion (m, m/s; READ Robuzz `Configs`), divided by the wheel radius to rad and rad/s |
| Signed | Position and velocity: yes. Output current: **magnitude only** (UNVERIFIED wording; javadoc via a summariser) |
| "Drive current" | Wire `drive_current` = **NaN** (Aiden, 2026-12-05, confirmed in the GO of 2026-12-07, ruling 4, which overrides work order v4's "send the magnitude"). The unsigned `getOutputCurrent()` goes only to the raw log. A TalonFX's torque current is a different quantity: signed and torque-producing |
| Rates | `SignalsConfig.primaryEncoderPositionPeriodMs` / `VelocityPeriodMs` (Tier 1) and `outputCurrentPeriodMs` (Tier 2), applied once at startup with `kNoResetSafeParameters` and `kNoPersistParameters` (READ, Robuzz `RevDriveSignals.applyUpdateRates`). Defaults: 20 ms for the encoder, 10 ms for output current (UNVERIFIED, REV codedocs via a summariser) |
| Velocity filter | The NEO hall-sensor velocity is filtered: `EncoderConfig.uvwMeasurementPeriod`, `uvwAverageDepth` (READ). Robuzz doesn't set them (READ), so REV's defaults apply, reported as 32 ms and depth 8 (UNVERIFIED); that is tens of ms of lag (ROUGH). Not changed, because it would change Robuzz's control. TavSLAM can differentiate `drive_pos` instead |
| Encoder reset | `resetEncoders()` → `noteReset(0)`, latched to the tick the jump appears |
| Reboot | Two checks (Aiden, 2026-12-05):<br>• the jump check (10 rad per tick, ROUGH) on the odometry thread;<br>• `SparkResetMonitor`: sticky `Warnings.hasReset` (bit 0x40, READ) polled every 200 ms on the main loop, armed with `clearFaults()`, with a guard if it won't clear. A reboot within 0.5 s of a jump is deduped |
| New-frame indication | **None** in REVLib 2026 (READ: no timestamp or updated flag), so no first-sight stamps and no stale bit. A SPARK that stops sending keeps its bit. Whether `getLastError()` goes non-OK on a dead SPARK is UNVERIFIED; a test sheet item, needs Aiden's OK |
| Health | `ok` = `getLastError() == kOk` straight after `getPosition()`. Tracked per thread (UNVERIFIED) |
| Allocation | 0 B per tick (MEASURED) |
| CAN cost | One status frame per period per signal group; which signals share a frame is UNVERIFIED |

## REV Through Bore on the steer SPARK's absolute port (Robot A: `RevAbsoluteSteerSignals`)

| Item | Value |
|---|---|
| Units | `getAbsoluteEncoder().getPosition()` in Robuzz's conversion (rad), minus the chassis offset; the core wraps to (-pi, pi] |
| Rates | `absoluteEncoderPositionPeriodMs` at Tier 1, applied once at startup, not persisted (READ, Robuzz `RevAbsoluteSteerSignals`). Default 20 ms per REV's `SignalsConfig` codedocs (UNVERIFIED: read via a summariser) |
| Reboot | Absolute, so no jump |
| Other | As for the drive SPARK: no new-frame indication, 0 B per tick (MEASURED) |

## Thrifty magnetic encoder through the steer SPARK's analog input (Robot B option: `RevSparkAnalogSteer`)

| Item | Value |
|---|---|
| Units | `getAnalog().getVoltage()` × 2 pi / full-scale volts, minus the offset. Volts rather than `getPosition()`, so a YAGSL conversion factor can't change it. Full scale and wiring UNVERIFIED |
| Rates | `analogVoltagePeriodMs` at Tier 1 (READ) |
| Other | As for REV above. Compile-checked; 0 B per tick in sim (MEASURED) |

## TalonFX / Kraken X60 drive (Robot B: `PhoenixTalonFxDrive`)

| Item | Value |
|---|---|
| Units | `getPosition()` / `getVelocity()` in mechanism rotations after SensorToMechanismRatio (READ), times `wheelRadPerSignalRotation`. Whether YAGSL sets that ratio is UNVERIFIED |
| "Drive current" | `getTorqueCurrent()`: signed, A, torque-producing (READ: the signal exists; semantics from its name and CTRE docs, UNVERIFIED wording). This is what the wire field specifies |
| Rates | `setUpdateFrequency`: position and velocity at Tier 1, torque current at Tier 2. Phoenix applies the highest rate requested in a frame to the whole frame |
| New frame | `hasUpdated()` on position, so first-sight and the stale bit work |
| Reboot | `getResetOccurredChecker()` **allocates 16 B per call** (MEASURED), so it is polled on the main loop (`pollRebootOnMainThread`). Plus `noteReset` for a position YAGSL sets, and the core's jump check |
| Velocity filter | UNVERIFIED |
| Allocation | 0 B per tick with the poll off the odometry thread (MEASURED) |

## CANcoder steer (Robot B option: `PhoenixCANcoderSteer`)

| Item | Value |
|---|---|
| Units | `getAbsolutePosition()` rotations (READ) × 2 pi, minus the offset (0 if the magnet offset is on the device) |
| Rates | Tier 1; `hasUpdated()` available |
| Allocation | 0 B per tick (MEASURED) |

## Pigeon 2 (Robots A and B: `Pigeon2ImuSignals`)

| Item | Value |
|---|---|
| Signals | `getAngularVelocity{X,Y,Z}World`, `getAcceleration{X,Y,Z}`, `getAccumGyroZ`, `getYaw`: cloned, and each refreshed individually, never `refreshAll` (which allocates; CLAUDE.md) |
| Units | deg/s to rad/s; g x 9.80665, gravity kept; deg to rad. World-frame rates need the right mount pose. Robuzz sets none; the at-rest accel mean checks it: `accel_z` 9.81 m/s^2 at rest, yaw drift -0.051 deg (-0.001 rad) over 10 minutes, gyro noise at most 0.0013 rad/s (MEASURED, Robuzz's roboRIO, 2026-12-08; values, not rates, so the faulty clock does not affect them) |
| Rates | `setUpdateFrequency`; gyro_z at Tier 1, the rest at Tier 2. Defaults on CAN 2.0 are 10 Hz for world rates and accel (UNVERIFIED). In sim every signal applied at 200 Hz, measured at about 153-175 Hz (MEASURED; possibly a sim artifact) |
| New frame | `hasUpdated()`, once per refresh per group owner, so the stale bit is on (Robuzz) |
| Heading reset | `Pigeon2.reset()` → `noteHeadingReset()`; bit 18 is cleared on the tick yaw lands near 0. Whether `accum_z` jumps on `reset()` is UNVERIFIED (in sim it did not) |
| Allocation | 0 B per tick (MEASURED) |
| Clock test | `Utils.getCurrentTimeSeconds()` and the yaw's system timestamp: `PhoenixSecondClock`, measurement only |

## CAN cost (per device and per rate, for budgeting any bus layout)

Work order v4 asks for a cost table so a bus layout can be budgeted later. **Only one number here is
MEASURED**; the rest is ROUGH arithmetic from frame sizes, with which signals share a frame UNVERIFIED.

**Cost of one frame stream** (ROUGH): FRC devices use 29-bit extended CAN IDs (UNVERIFIED) with 8 data
bytes. An extended data frame is 128 bits plus 3 bits of interframe space, plus 0 to 29 stuff bits.
Taking about 9 stuff bits as typical gives about 140 bits; the worst case is 160 bits. On a 1 Mbit/s
CAN 2.0 bus (the roboRIO; SystemCore has five such buses, UNVERIFIED):

| Frame rate | Typical (140 bits) | Worst case (160 bits) |
|---|---|---|
| 4 Hz (a 250 ms fault frame) | 0.06 % | 0.06 % |
| 50 Hz | 0.70 % | 0.80 % |
| 100 Hz | 1.40 % | 1.60 % |
| 200 Hz | 2.80 % | 3.20 % |

**What Spine raises, per device, at production rates (Tier 1 200 Hz, Tier 2 100 Hz)** (ROUGH; frame
grouping UNVERIFIED):

| Device | Frames Spine raises | Cost at 200 / 100 Hz | Cost if Tier 1 drops to 100 Hz |
|---|---|---|---|
| SPARK MAX drive | Encoder position and velocity at 200 Hz: one frame if they share it, two if not. Output current at 100 Hz rides on a frame that is already 100 Hz by default (UNVERIFIED) | 2.8 % (5.6 % if two frames) | 1.4 % (2.8 %) |
| SPARK MAX steer (Through Bore on the absolute port) | Absolute position at 200 Hz | 2.8 % | 1.4 % |
| Pigeon 2 | Angular velocity (gyro z at 200 Hz, so its frame too), acceleration, yaw, accumulated z at 100 Hz: about four frames | about 7 % | about 5.6 % |
| TalonFX / Kraken drive (Robot B, docs only) | Position and velocity at 200 Hz, torque current at 100 Hz | about 4.2 % (frames UNVERIFIED) | about 2.8 % |
| CANcoder (Robot B, docs only) | Absolute position at 200 Hz | 2.8 % | 1.4 % |

Default traffic Spine does not touch (ROUGH): each SPARK MAX's 10 ms status frame (1.4 % each, 11.2 %
for eight), its 250 ms fault frame (0.5 % for eight), the steer SPARKs' 20 ms primary-encoder frame
(2.8 % for four), and the Pigeon's other default frames (about 1-2 %). CTRE's own table gives default
averages of 3.1 % for a Pigeon 2, 4.1 % for a TalonFX and 1.7 % for a CANcoder (UNVERIFIED, CTRE docs
via a summariser).

**Robot A, total** (ROUGH): Spine's frames 4 x 2.8 + 4 x 2.8 + 7, about 29 % (about 40 % if the drive
encoder uses two frames), plus about 15 % of untouched defaults, gives about 45 % (or about 56 %).
**MEASURED: about 48 %** with the robot disabled at Tier 1 200 Hz and Tier 2 100 Hz, no bus-off, no
TX-full, no errors (Robuzz's roboRIO 2, 2026-12-08; `RobotController.getCANStatus()`; its loops ran
slow, which should not change what the devices send). That fits the one-frame reading better.

**Enabled** (ROUGH, not measured): Robuzz's main loop sends a set-point to each of 8 SPARKs every 20
ms (how often REVLib puts one on the bus is UNVERIFIED), about 400 frames/s, about 5.6 %, so about 54 % enabled. That is under the 60 % pass line but close
to it; measure it on the first enabled session. If it is above 60 %, dropping Tier 2 to 50 Hz saves
only about 2 % (three Pigeon frames); dropping Tier 1 to 100 Hz saves about 12.6 % (eight SPARK frames
and the Pigeon's angular-velocity frame). Thresholds (Aiden, 2026-12-07): pass at 60 % or less, stop
above 70 %, on any bus-off, or on climbing TX-full.
