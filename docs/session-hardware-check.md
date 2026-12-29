# Session handshake: the one hardware check

**Run 2026-12-14** on a spare roboRIO 2 (bench build, no robot) with a laptop as the coprocessor. All 10 steps
pass. Two problems were found and fixed on the way: restarts that reused ring session ids (steps 6 and 8;
ids now come from `std::random_device`, the ring never republishes the id already in its header, and a
lower TavSLAM counter under the same instance is a restart), and a 53-95 ms main-loop stall at the first
Driver Station warning of each run (warnings now go through `AsyncWarner`). Both were re-checked on the
roboRIO. NT round trip on that rig: p99 24.5 ms. Not covered: the robot radio, an Orin, TavSLAM, cameras.

Written 2026-12-13 for D7 of that day's work order: simulated tests cover every retry and recovery
path; this is the **one** hardware check, written as steps and **not run**. Nothing in the work
order was deployed to any robot. Labels: READ, MEASURED, UNVERIFIED, ROUGH.

**Rig (all three exist):** Aiden's home roboRIO (no robot, no motors), this laptop as the
coprocessor (WSL2 with `networkingMode=mirrored`, as in `CLAUDE.md`), a Driver Station. No Orin and
no TavSLAM are needed: the synthetic node plays TavSLAM over the same shared-memory rings. **Later,
the same steps on the Orin** (section "On the Orin") replace the laptop.

**What it proves that simulation can't:** the NT round trip over a real network (it sets T_to), the
RIO main loop and pulser on real hardware (the k = 2 skip and S, with zero allocation), the Driver
Station warning text on a real DS, and that a fault changes nothing on the RIO's link threads.

**Time:** about 45 minutes. **Stop and ask** at any FAIL.

## Before you start
1. Laptop: branch `session-handshake` at the commit named in the work-order report.
   `ros_ws/scripts/build.sh`, then `source ros_ws/scripts/env.sh`. Note the laptop's IP on the RIO's
   network (`ip -4 addr`), call it LAPTOP.
2. Deploy the **bench** build (not Robuzz) of the same commit to the home roboRIO:
   `JAVA_HOME=<JDK 17> ./gradlew deploy`. Confirm the console prints the commit.
3. Preferences (Glass or Shuffleboard, `Preferences/`): `Spine/orinHost` = LAPTOP,
   `Spine/sessionEnabled` = **true**. Then Restart Robot Code.
4. Write down the DS and roboRIO times. Keep a notes file beside the logs.

## Steps
| # | Do | Expect (PASS) | FAIL means |
|---|---|---|---|
| 1 | Laptop: `ros2 launch spine_bringup bench.launch.py rio_address:=10.105.83.2 session:=true` | Within 5 s: `Spine/Orin/session/state` = 5 (LIVE) and the RIO's `/Spine/Session/rio` index 3 = 3 (LIVE). `VisionLink/poseRecvd` climbs. `Spine/Orin/sessionStarts` = 1, `sessionFailuresTotal` = 0. Laptop log: no RCLCPP error | The NT or ring path is broken: copy the `spine_stats` JSONL (`session` records) and stop |
| 2 | Watch 2 minutes | Still LIVE; `Spine/Orin/sessionFault` = 0; `Spine/Orin/ringUnwritten` = 0; `VisionLink/*ThreadAllocBytes` stop climbing (zero allocation on the link threads, as on 2026-12-03); `SpineBench/poseOutOfOrder` = 0 | allocation or ordering regression |
| 3 | **NT round trip (sets T_to):** for 60 s record `/Spine/Session/orin` index 2 (hb) and `/Spine/Session/rio` index 5 (echo_orin_hb), e.g. with AdvantageScope or `ros2 topic echo spine/session/rio_rx` on the laptop | The echo lags our hb by 0 to 2 counts (0.1 s each). Write down the largest lag | a lag above 3 counts: T_to = 0.5 s is too short; note it for Aiden |
| 4 | **Robot-program restart:** Restart Robot Code on the DS | Within 5 s of the program being back: LIVE again, with a new `/Spine/Session/rio` index 1 (rio_sid). `Spine/Orin/sessionRestartsRio` + 1. No DS warning except while the program was down | the restart path |
| 5 | **Node gone:** on the laptop, Ctrl-C the launch | Within 1 s (T_to 0.5 s plus one loop) the RIO row state goes to 4 (LOST) and poses stop being applied; after 10 s the DS shows the warning `Spine session: NODE_STALE (no Spine node heartbeat; poses not applied)` (the RIO's own fault waits T_fault, so a boot-order hiccup does not warn). `VisionLink/odomSent`, `rawSent` and `trigSent` **keep climbing** (a fault never stops the link) | a fault blocked the link: stop and ask |
| 6 | Relaunch as in step 1 | LIVE again within 5 s; the DS shows `Spine session: fault cleared` (or the next fault text) | recovery path |
| 7 | **TavSLAM not ready:** relaunch with the synthetic node reporting not ready: `ros2 launch spine_bringup bench.launch.py rio_address:=10.105.83.2 session:=true` after setting `fake_tavslam_ready: false` in a copy of `config/spine.yaml` passed as `params_file:=<copy>` | `Spine/Orin/session/state` stays 0 (NOT_READY); after 10 s `sessionFault` = 4 and the DS shows a `TAVSLAM_NOT_READY` warning; the RIO still sends every stream | the fault path |
| 8 | Back to the normal launch, wait 15 s | LIVE; the fault clears after 10 s of LIVE (T_stable) | fault clearing |
| 9 | **Driving unaffected (bench has no drivetrain):** enable teleop for 30 s, disable | Nothing in the session changes; no warning; trigger and odometry counters unchanged in rate | a session dependency on enable (forbidden, R17-5) |
| 10 | Copy the laptop `spine_logs/` and the roboRIO console log | `session` records in the JSONL show each state change above | - |

**Afterwards:** set `Spine/sessionEnabled` back to **false** and Restart Robot Code, so the home
roboRIO behaves as before.

## On the Orin (later, same steps)
Replace the laptop with the Orin inside the deployment image (Aiden's choice of container layout;
the Spine nodes and the synthetic node must share `/dev/shm`). Before step 1, also run the T4
measurements there: `python3 ros_ws/src/spine_bringup/scripts/measure_relay_hop.py --seconds 600`
(PASS: p99 <= 50 ms, the D1 tripwire) and `ros_ws/build/spine_link/bench_ring_hop --seconds 60`
(PASS: the 1 ms poll mode's p99 well under 5 ms, TavSLAM's budget). With TavSLAM itself, step 7
becomes "stop TavSLAM's process".

## What this check does not cover
A real TavSLAM consumer (not built), real cameras and the B5a timing margin (`session-handshake.md`
section 3), SystemCore, and Robuzz (no Robuzz changes were made; its copy of the library does not
have the session classes until it is re-synced, which is Aiden's call).
