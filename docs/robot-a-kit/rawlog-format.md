# Spine raw log on the roboRIO: file format (`spine.rawlog` v1)

Written by Robuzz's `SpineRawLogger` and `SpineLogFiles` (branch `spine-integration`). Read with
`tools/spine_rawlog.py` (stdlib Python) or any WPILib .wpilog tool (AdvantageScope, `wpilog` readers).

## Files
- **Where:** `/u/spine-logs/` on the USB drive. Without a USB drive, on a roboRIO 2:
  `/home/lvuser/spine-logs/` (microSD). In simulation: `spine-logs/` in the project folder.
- **Names:** `spine_s<session>_<segment>.wpilog`, both four digits. One session per robot-code start;
  the session number is one more than the highest already in the folder (no wall clock needed).
- **Segments:** a new file every `Spine/logSegmentSeconds` (default 30 s). Each is a complete
  .wpilog with its own entry starts. The first record of every segment is a marker
  `segment <k> of session <s> (<file>), SpineClock <t> s, free <MB> MB`. From Robuzz `ecba21b` it
  goes on with `; clock OK: SpineClock <t> s, first <t0> s, OS uptime <u> s, since start <a> s (monotonic
  <b> s)`, or `; CLOCK_BAD (<reasons>): ...`; once a check has failed, every later header says
  `CLOCK_BAD (latched: <reasons>)` (the clock guard, below). Segment 0 also has the startup marker
  (Robuzz and SpineUDP commits, CAN rates, Pigeon applied rates, Orin host) and, from `ecba21b`,
  two more: `roboRIO identity: serial .., team .., runtime .., FPGA version .., FPGA revision ..,
  image .., kernel .., WPILib .., comments '..'` and `clock OK: first SpineClock <t> s, FPGA raw us
  0x<hex>, OS uptime <u> s, resolution <ms> ms` (or `CLOCK_BAD (<reasons>): ...`).
- **Clock guard** (Aiden, 2026-12-08; logs and flags only, never gates): `CLOCK_BAD` means the
  clock resolves worse than 10 us, reads more than 60 s ahead of the OS uptime, or runs more than
  1 % off `System.nanoTime` after 10 s. Also NT `SpineRobuzz/clockBad` and `clockStatus`, and a
  Driver Station alert. The reader prints the identity and clock lines and fails on any
  `CLOCK_BAD`. Built and tested on PC-WSL sim only; on a roboRIO UNVERIFIED.
- **Durability:** the writer thread `fsync`s the open file every `Spine/logSyncSeconds` (default 2 s)
  and each segment when it closes. After a power cut, expect the last few seconds to be missing and
  the last segment possibly truncated mid-record; the reader reports it (ROUGH, UNVERIFIED on the
  roboRIO's USB mount).
- **Size:** about 95 kB/s, 340 MB per hour (MEASURED in sim on PC-WSL, 2026-12-07).
- WPILib's own log (`DataLogManager`, NetworkTables and Driver Station data including joysticks)
  is separate, in `/u/logs/`.

## Time
All times are **SpineClock seconds** (`MathSharedStore.getTimestamp()`, the RIO's FPGA clock),
read from `sample_ts` inside each Stream 4 datagram. The .wpilog record timestamps are when the
writer thread wrote the record; do not use them as data time. The one exception is
`spine/pigeonFrameTsPhoenix`, in Phoenix time.

## Entries
Per sample (200 Hz), written together and in this order, so the records after a `spine/stream4`
record belong to that sample:

| Entry | Type | Content |
|---|---|---|
| `spine/stream4` | raw, type string `spine.stream4.v1` | The exact 360 B Stream 4 datagram (layout: `docs/spine-link.md`, Stream 4). `seq` (offset 0) is the logger's own sample count, dropped samples included, so a jump means a drop; it is not the wire seq. `sample_ts` (offset 8) is bit for bit the wire value. `status` (offset 16): bits 0-7 drive OK, 8-15 steer OK, 16 gyro, 17 accel, 18 yaw/accum_z, 19 SystemCore IMU, **20 enabled**. `drive_current` is NaN (REV, Aiden's ruling) |
| `spine/aux` | double[7] | 0 `cmd_vx` m/s, 1 `cmd_vy` m/s, 2 `cmd_omega` rad/s: the last chassis speeds Robuzz's `drive()` or `driveRobotRelative()` was given, before desaturation; 3 `cmd_field_relative` 1/0 (NaN before the first command); 4 `cmd_ts`: SpineClock time of that command (its age is `sample_ts - cmd_ts`; commands stop while disabled); 5 `battery_v`: battery voltage read by the main loop (20 ms old at most); 6 `marker_bits` (below), an integer stored as a double |
| `spine/driveOutputCurrentMagA` | double[4] | SPARK output current magnitude per module, FL, FR, RL, RR, unsigned, A. Logger only |
| `spine/pigeonFrameTsPhoenix` | double[3] | Phoenix system time of the gz, ax and yaw frames the sampler read on that tick (Phoenix time). Logger only (D2) |

Other entries:

| Entry | Type | Content |
|---|---|---|
| `spine/marker` | string | Startup and segment headers, operator presses (`NORMAL start t=...`, `NORMAL end t=...`, `SKID t=...`, `ODD t=...`, with SpineClock time), heading resets, encoder resets, Spark reboots |
| `spine/canStatus` | double[5] | 10 Hz: bus utilisation (as WPILib reports it; 0-1 or 0-100 is UNVERIFIED), bus-off, TX-full, RX-error, TX-error counts |
| `spine/logDrops` | int64 | Samples dropped because the 2.56 s ring was full; written on change and at the start of each segment |

## Marker bits (`spine/aux[6]`)

| Bit | Value | Name | Kind | Meaning |
|---|---|---|---|---|
| 0 | 1 | NORMAL_BLOCK | held | A normal-driving block is open (between two presses of A) |
| 1 | 2 | NORMAL_PRESS | event | A was pressed (block opened or closed) since the previous sample |
| 2 | 4 | SKID | event | B was pressed: a hard stop or skid happened **in the few seconds before** this sample |
| 3 | 8 | ODD | event | X was pressed: something looked wrong in the few seconds before |
| 4 | 16 | IMPACT | event | Defined, unbound this week. Skids are never impacts |

An event bit appears on exactly one sample (the first written after the press). Treat SKID and
ODD as a **window**, not a stamp: the reader uses the 5 s before the press (PLACEHOLDER). There is
**no ground truth** in driving logs; the markers are the driver's after-the-fact labels.

## Buttons (driver Xbox controller, port 0)
A = NORMAL (press at the start and at the end of a block), B = SKID, X = ODD. A 0.2 s rumble confirms
a press. They work while disabled. Y is unbound. No Robuzz binding was removed: Aiden named A, B, X
and Y free, and Robuzz's old Y binding is commented out in its code.
