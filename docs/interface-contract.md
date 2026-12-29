# Spine interface contract (for the Grand Integrator)

Written 2026-12-08 (work order v4, step F); updated 2026-12-09 with Aiden's decisions. It lists what other repos and the integration images
consume from Spine, and which parts are stable. The byte-level reference is `docs/spine-link.md`;
this page points into it and does not repeat it.

Claim labels: READ (in this repo's code or config, on the dev PC), MEASURED (with the machine
named), UNVERIFIED, ROUGH. Unlabelled lines in a table are READ from the file named in that table.

## 1. Parties and processes

| Where | Process | Owner | What it does |
|---|---|---|---|
| Robot controller (roboRIO 2 today; SystemCore later, unverified) | The robot program (Java, WPILib 2026) with `frc.lib.SpineUDP` copied in | Robot project (Robuzz for Robot A) | Sends Streams 1, 3 and 4; receives Stream 2; writes the raw log |
| Orin | `spine_container` (`component_container`) holding `spine::SpineCompanionNode` (`spine_companion`) | Spine | UDP <-> ROS 2 for all four streams |
| Orin | `spine_stats` (Python, rclpy + pyntcore) | Spine | Counters to NetworkTables, rotating JSONL logs |
| Orin | TavSLAM's hot-path process: capture, the no-ROS detector, the adapter (frame -> trigger match) and TavSLAM, as libraries in one process (TavSLAM's design; the process is not built). **The adapter is not a ROS node** (Aiden, 2026-12-09) | TavSLAM, detector, driver | **Built today:** the companion offers only the ROS topics in section 3. **Decided, not built:** Stream 4, triggers, fused poses and the session rows cross through shared-memory rings (section 3a) |
| Orin or any Linux PC | `tools/spine_udp_logger.py` | Spine | Standalone pcap logger for runs without ROS. Cannot share ports with the companion |

## 2. Network (stable)

| Stream | Direction | Port (bound by) | Size | Rate | Bytes |
|---|---|---|---|---|---|
| 1 odometry | RIO -> Orin | 5801 (Orin) | 64 B | 200 Hz | `spine-link.md` section 2 |
| 2 fused pose | Orin -> RIO | 5802 (RIO, all interfaces) | 40 B | per fused result | same |
| 3 trigger table | RIO -> Orin | 5803 (Orin) | 88 B | about 60 Hz | same |
| 4 raw odometry | RIO -> Orin | 5804 (Orin) | 360 B (N = 4, fixed) | 200 Hz | same |

- Little-endian, fixed size, no version field, no handshake on any stream. A layout change is a
  lockstep change of both ends (see `CLAUDE.md`); the golden vectors in
  `ros_ws/src/spine_link/test/data/spine-link-vectors.txt` are the executable form.
- Addresses: roboRIO `10.105.83.2` (team 10583). Orin `10.105.83.11` is a **placeholder** the RIO
  sends to; the Orin must take that static address, or the robot sets the `Spine/orinHost`
  Preference. In simulation everything is `127.0.0.1`. SystemCore's address is not known (UNVERIFIED).
- Time: every timestamp is the robot controller's clock (float64 seconds). The Orin never stamps
  protocol data. See `spine-link.md` section 3 before writing any consumer.
- The Orin must not run Tailscale (Aiden, 2026-12-07).

## 3. ROS 2 interface on the Orin (stable unless marked)

Package `spine_interfaces` (messages); package `spine_link` (nodes); `spine_bringup` (launch, params).

QoS is the publisher's history depth with rclcpp defaults (reliable, volatile) unless stated.

| Topic | Type | QoS | Publisher -> consumer |
|---|---|---|---|
| `spine/odometry` | `SpineOdometry` | 200 | companion -> logs (TavSLAM ignores Stream 1 today) |
| `spine/raw_odometry` | `SpineRawOdometry` (`float64[4]` per module, no header) | 200 | companion -> TavSLAM today (built); decided to move to the ring (not built), after which this topic is for logs and tools |
| `spine/triggers` | `SpineTrigger` | 64 | companion -> synthetic pose node, any ROS consumer (built); TavSLAM's input decided to move to the ring (not built) |
| `fused_pose` (remap with `fused_pose_topic`) | `FusedPose` | 32 | TavSLAM or the synthetic pose node -> companion (built, the only pose path today); production poses decided to move to the ring (not built) |
| `spine/stats` | `LinkStats` | 10 | companion -> `spine_stats` |
| `spine/events` | `LinkEvent` | 100, reliable, transient local | companion -> `spine_stats`, anyone |
| `spine/adapter_stats` (optional) | `AdapterStats` | - | `spine_stats` listens for it. **The adapter is a library inside TavSLAM's process, not a ROS node** (Aiden, 2026-12-09), so nothing publishes this topic unless TavSLAM's process adds a ROS edge for diagnostics |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 10 | companion |
| `spine/session/rio_rx` | `SessionRow` (`int64[] values`, `bool present`) | 10 | `spine_stats` -> companion: NT `/Spine/Session/rio` verbatim (built 2026-12-13; used only with `session_enabled`) |
| `spine/session/orin_tx` | `SessionRow` | 10 | companion -> `spine_stats` -> NT `/Spine/Session/orin` (built; only with `session_enabled`) |

- RIO time travels only in `float64` fields (`controller_timestamp`, `sample_ts`, the trigger
  stamp), never in `header.stamp` or `builtin_interfaces/Time`. The companion copies
  `FusedPose.controller_timestamp` into Stream 2 as its exact 8 bytes (`spine-link.md` 3.2, 3.3).
- `FusedPose` x, y, theta are in TavSLAM's map frame; the companion applies the static
  `field_from_map_*` transform.

### 3a. Shared-memory rings to TavSLAM (Aiden, 2026-12-09; Spine's side BUILT 2026-12-13, off by default)
| Ring (POSIX shm) | Producer (owns it) | Consumer | Records | Rate |
|---|---|---|---|---|
| `/spine.data` | companion receive thread | TavSLAM | type 3 Stream 3 datagram (88 B), type 4 Stream 4 datagram (360 B), verbatim | 200 + ~60 per s |
| `/spine.session` | companion ring thread | TavSLAM | type 1 `SpineSessionRow` (88 B) | 10 per s + on change |
| `/tavslam.session` | TavSLAM liveness thread | companion | type 2 `TavslamStatusRow` (72 B) | 10 per s + on change |
| `/tavslam.pose` | TavSLAM estimator thread | companion ring thread (1 ms poll) | type 5 `FusedPose` record (48 B) | <= 1 per trigger |

Headers: version 1 and the session counters (`producer_session`, `consumer_session`); a full ring
latches a fault and counts every record not written (Aiden, option 1); the consumer sees the
resume as a gap. Code for TavSLAM to link: `spine_link/shm_ring.hpp`, `session_rows.hpp`,
`ring_records.hpp`, `shm_reference_consumer.hpp` (header-only C++20, no ROS). TavSLAM confirmed the
contract on 2026-12-13 as fitting its design; its side is not built. The companion keeps publishing
the ROS topics above for logging, dashboards and diagnostics, and chooses its pose source at start
(`pose_source` `shm` or `ros`, never both). Both processes need a shared IPC namespace and `/dev/shm`
and the same user (deployment open, Aiden). Details: [shm-ring.md](shm-ring.md).

## 4. Launch files and parameters

| Launch | Use | Arguments (default) |
|---|---|---|
| `spine_bringup orin.launch.py` | Production on the Orin: companion + `spine_stats` | `fused_pose_topic` (`fused_pose`), `rio_address` (`10.105.83.2`), `nt_server` (`10.105.83.2`), `bind_address` (`0.0.0.0`), `params_file` (`config/spine.yaml`) |
| `spine_bringup bench.launch.py` | Bench: companion + synthetic pose node + stats | `sim` (`false`; `true` = RIO at `127.0.0.1`), `rio_address`, `nt_server`, `bind_address`, `stats` (`true`), `params_file` |

Parameters live in `ros_ws/src/spine_bringup/config/spine.yaml`: ports (5801, 5803, 5804, and
`rio_pose_port` 5802), `raw_module_count` (must be 4; anything else stops the node), `max_age_s`
(1.4), `field_from_map_{x,y,yaw}` (identity), `stats_period_s`; for `spine_stats` `nt_server`,
`team` (10583), `nt_identity` (`spine-orin`), `log_dir` (empty: `$SPINE_LOG_DIR`, else
`~/.ros/spine_logs`), log size and count, `nt_port` (0 = 5810; tests only).
Added 2026-12-13, all off by default: companion `shm_rings` (false), `pose_source` (`ros`),
`ring_name_prefix` (empty), `ring_poll_period_s` (0.001), `session_enabled` (false) and the
`session_*` timers (values and roles in `session-handshake.md` section 15); synthetic node
`fake_tavslam_shm` (false), `fake_tavslam_ready` (true). `bench.launch.py session:=true` turns the
handshake and the rings on with the synthetic node as a fake TavSLAM. Required pairs, refused at
start otherwise: `session_enabled` needs `shm_rings`; `pose_source: shm` needs `session_enabled`.

Environment: `source ros_ws/scripts/env.sh` (ROS, overlay, pyntcore). Under WSL2 it sets
`FASTDDS_BUILTIN_TRANSPORTS=SHM`, and WSL must use `networkingMode=mirrored`.

## 5. Robot side

- Copy `src/main/java/frc/lib/SpineUDP/` (and, for a real sampler, `frc/robot/reference/`) into the
  robot project. Robot A's copy is checked with `tools/check_robuzz_sync.sh`; the synced commit is
  `SpineConstants.kSpineUdpCommit` in Robuzz.
- `Config` (library): ports, rates, Orin host, `rawOdometryPort` 5804, `rawModuleCount` 4.
- Preferences, bench build: `Spine/orinHost`; `Spine/sessionEnabled` (false; the session handshake,
  added 2026-12-13: with it false the bench behaves exactly as before). Robuzz build (read at robot-code start; restart after
  changing): `Spine/enabled` (false), `Spine/orinHost`, `Spine/tier1Hz` and `Spine/tier2Hz` (0 = vendor
  defaults; production 200 and 100), `Spine/rawLog` (true), `Spine/logSegmentSeconds` (30),
  `Spine/logSyncSeconds` (2), `Spine/staleCheck` (true), `Spine/sparkResetMonitor` (true),
  `Spine/triggerDio` (-1 = no pulse). READ, Robuzz `spine-integration` `SpineConstants.java`.
- NetworkTables: `VisionLink/*` (library counters), `SpineBench/*` (bench only), `SpineRobuzz/*`
  (Robuzz integration), `Spine/Orin/*` (published by `spine_stats`). Lists in `spine-link.md` section 6.
- Raw log on the robot: `/u/spine-logs/spine_s<session>_<segment>.wpilog` on the USB drive; format in
  `docs/robot-a-kit/rawlog-format.md`; readers `tools/spine_rawlog.py` and
  `tools/spine_rawlog_to_tslog.py` (TavSLAM replay input).

## 6. Build and test

| What | Command |
|---|---|
| Java library, bench and tests | `JAVA_HOME=<JDK 17> ./gradlew build` (WPILib 2026 JDK, or Temurin 17) |
| ROS setup | `ros_ws/scripts/setup_host.sh --native` (Ubuntu 26.04), `--isaac` (Orin, Isaac ROS 5.0 CLI), `--plain` (Docker on `ros:lyrical-ros-base`) |
| ROS build | `ros_ws/scripts/build.sh` |
| ROS tests | `ros_ws/scripts/test.sh`; `ros_ws/scripts/check_gcc13.sh` |
| Python tools | each `tools/*.py --selftest` (stdlib only) |
| CI | `.github/workflows/ci.yml`: Java on JDK 17 + ASCII check; ROS in `ubuntu:26.04` on x86_64 and arm64 |

**Target image (Aiden, 2026-12-09): the Isaac ROS 5.0 container, Ubuntu 24.04, as both repos document**;
`--isaac` is that path. The `--isaac` and `--plain` paths are written but have never run (UNVERIFIED). Nothing has run on
an Orin.

## 7. Versions

- No protocol version field. Compatibility is "both ends built from the same commit of the
  lockstep files".
- Branches: `main` (public), `stream4` (PR #1, unmerged), `deliverable2` (local, not pushed).
- Tags: `spine-bundle-2026-12-10` (Stream 4 + stall check, on `stream4`), `spine-v4-ad-2026-12-07`
  (local, on `deliverable2`). Pushing tags and merging PR #1 wait for Aiden.
- Robuzz records both commits in its start marker (for example `robuzz 2d93347 ... spineudp 6f2eefa`,
  READ from the 2026-12-08 raw log).

## 8. Stable and open

**Stable** (changes need Aiden and a lockstep change): the four layouts and ports; N = 4; tick-only
stamps (D2); the one-clock rule; `FusedPose` and `SpineRawOdometry` fields; topic names in section 3.

**Open** (do not build against these yet):
- Session handshake: built and tested in simulation 2026-12-13 (`docs/session-handshake.md`), off by
  default; turning it on is Aiden's decision after the hardware check
  (`docs/session-hardware-check.md`). Rows and topic names as decided 2026-12-09; the PLACEHOLDER
  timers may still change.
- Shared-memory rings to TavSLAM (section 3a): Spine's side built; TavSLAM's side and the container
  layout (shared IPC) open.
- Orin static address (placeholder above); SystemCore address and clock behaviour.
- `drive_current` is NaN on the wire on Robot A (Aiden, 2026-12-07); the kind declaration for other
  robots is not built.
- Phoenix clock versus controller clock: open until a clock test runs on real hardware.
- Pulling Orin logs to the driver station (`ros_ws/scripts/pull_logs.sh`): an open decision.
- Hardware facts: Stream 4 has run on a roboRIO 2 (Robuzz, 2026-12-08, disabled, sent to
  `127.0.0.1` and logged), but that roboRIO's clock was faulty, so no timing number from it is valid
  (MEASURED, see `spine-link.md` section 8).
