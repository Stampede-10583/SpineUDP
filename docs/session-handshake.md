# Session handshake: design and as-built (built 2026-12-13, simulation only)

Status (2026-12-13, Aiden's work order of that day): **built and tested in simulation on PC-WSL**:
the C++ core in the companion, the shared-memory rings, the `spine_stats` NT relay, the RIO side in
the library and the bench (inert unless `Spine/sessionEnabled`), and an end-to-end `launch_testing`
run. **Nothing has run on a robot, an Orin or a roboRIO.** The as-built behaviour, where it differs
from the design below, is in section 15; the one later hardware check is in
[session-hardware-check.md](session-hardware-check.md).
Every timer and threshold is a PLACEHOLDER unless section 1 records Aiden's value (2026-12-09). Each claim is labelled READ (in code or an API, on this
PC), MEASURED (run on this PC, WSL) or UNVERIFIED.

This design replaces nothing that exists today. Streams 1 to 4 keep their layouts and behaviour; the
handshake runs over NetworkTables beside them. `docs/spine-link.md` section 5 ("no handshake on any
stream") stays true of the UDP streams.

## 1. What is decided, and by whom

| Id | Decision (Aiden) | What it means here |
|---|---|---|
| R17-5 (2026-11-30) | Triggers are not gated on enable. A NetworkTables session handshake replaces the enable marker | The pulser runs from program start to exit; a session start is a deliberate gap in the trigger train |
| R17-9 (2026-11-30) | The handshake code belongs to the Spine node, and the implementation lives in SpineUDP | The Orin-side state machine and the NT client are ours, not TavSLAM's |
| R17-10 (2026-11-30) | TavSLAM consumes a session signal from the Spine node and sends nothing without a live session | TavSLAM withholds on its own, in addition to our gates |
| R17-11 (2026-11-30) | No odometry-only poses; run only with vision | A session is useless without at least one camera locked |
| Ruling 6 (2026-12-05) | "the session goes live only after TavSLAM confirms it found the start trigger, with a timeout, back-off and an operator-visible fault" | A new state between our own match and LIVE (section 4), a back-off instead of a retry cap (section 5), a fault on NT and on the driver dashboard (section 6) |
| Ruling (2026-12-08) | k = 2 skipped pulses per start is fine | 2 frames lost per start (A10, section 3) |
| Ruling (2026-12-08) | The Orin's monotonic clock is allowed for liveness timers only | It times timeouts and back-off and never stamps data (section 10) |
| Ruling (2026-12-08) | Simulated tests are enough for the retry paths, plus one hardware check later | Section 12 |
| D5 (2026-12-09) | **Option B**: the state machine in the C++ core in the companion; NT through `spine_stats`; two ROS nodes. Move to A only if the relay hop's p99 exceeds 10 % of T_to (PC first, Orin later) | Section 8. The remaining open items are in section 16 |
| Ruling (2026-12-09) | Topic names, T_hb 0.1 s, T_to 0.5 s, T_confirm 1.0 s, back-off 1 s / 10 s accepted | Sections 5, 9; "stale timeout" read as T_to |
| Ruling (2026-12-09) | Faults: a visible warning on the Driver Station, never blocking driving or sampling | Section 6 |
| Ruling (2026-12-09) | The session rows (and Stream 4, triggers, fused pose) cross between the companion and TavSLAM as shared-memory SPSC rings, not ROS topics | Section 11; [shm-ring.md](shm-ring.md) |

Everything else is PROPOSED. TavSLAM's original proposal (2026-11-30, in its handover, kept outside
this repository) was the input; this design rewrites it as a Spine-node state machine with a TavSLAM
consumer interface, as its own review recommended.

## 2. The three parties

| Party | Runs | Owns |
|---|---|---|
| **RIO** (roboRIO 2 today, SystemCore later): the robot program | Java, main loop (20 ms) plus the existing trigger pulser thread | The RIO session id, the start gap and start trigger S, its own LIVE/LOST view, the Stream 2 apply gate |
| **Spine node** (Orin): the companion process, with `spine_stats` as its NT client (D5 = B) | C++ state machine core, ROS-free and unit-tested | The Orin session id, requests, the bit match of S against its own Stream 3 table, waiting for TavSLAM's confirmation, back-off, the fault, a gate in front of the Stream 2 sender |
| **TavSLAM** (Orin) | Its own process | Readiness and the camera mask, the "start trigger found" confirmation, a request for a new start; withholds poses unless the session is LIVE |

## 3. How a session starts (the deliberate gap)

1. The Spine node asks for a start (request number n) once the RIO is fresh and TavSLAM is ready.
2. The RIO's main loop sees the new request and hands it to the pulser thread through a volatile (no
   lock). The pulser skips exactly **k = 2** ticks: no pulse and no `recordTrigger`, so `triggerSeq`
   stays consecutive over the pulses actually fired. The next tick fires the start trigger S as an
   ordinary trigger. The existing pause test already pins that skipped ticks do not consume a
   `triggerSeq` (READ, `BenchTriggerPulser.setPaused`).
3. The pulser publishes (n, S, the exact 64 bits of S's stamp) to the main loop through a
   single-writer seqlock (two longs plus a counter, no allocation). `recordTrigger` already returns
   the `triggerSeq` it assigned (READ, `SpineUDP.java`). The main loop publishes the answer on NT
   only **after** S has fired.
4. The Spine node checks S against its own Stream 3 table: the stamp bits equal, and stamp(S) minus
   stamp(S-1) is at least (k + 0.5) trigger periods. That is the difference of two Spine stamps, so
   it is RIO time only.
5. The Spine node then waits for **TavSLAM's confirmation** that it found S in its camera frames
   (ruling 6). Only then is the session LIVE.

**Two gap thresholds, both passed by a 3-period gap:** the node's MATCHING check wants at least k + 0.5
= 2.5 periods; TavSLAM's trigger-side check wants at least 1.5 periods (TavSLAM review, 2026-12-06).
Noted so the two numbers are not a surprise later.

**Timing assumption (review finding B5a, UNVERIFIED, needs a measurement):** TavSLAM's frame matcher
ignores a camera frame that arrived before it first saw the Stream 3 packet carrying that trigger
(TavSLAM, READ in its code). So the landmark at S works only if the Stream 3 packet with S reaches the
Orin before the camera frame of S. In TavSLAM's simulated runs frames arrive about 9 ms after the
trigger (median), so the margin is that minus the RIO's pulse-to-send delay and the network time.
If it fails, every start ends in NO_LOCK: safe (back-off, then the fault), but the session never
goes LIVE. **To measure on hardware:** the time from pulse to Stream 3 send on the RIO, and frame
arrival against Stream 3 arrival on the Orin.

Why a gap of 2: a gap of 3 periods (50 ms at 60 Hz) can't be mistaken for one pulse a camera ignored
(2 periods). The cost is 2 frames lost per start (A10; accepted by Aiden, 2026-12-08).

**Interactions on the RIO (all READ in the bench pulser; the production pulser must copy them):**
- **D6 (minimum interval, delay rather than skip):** a skipped tick never calls `TriggerSpacing.fired`,
  so S comes 3 periods after the last pulse and is never delayed.
- **The trigger stall check** on the Orin fires after 0.5 s without a trigger (READ,
  `kDefaultThresholdS = 0.5`). A 50 ms gap is well below it.
- **Stream 3 restart detection** is not affected: `triggerSeq` keeps counting.
- **Enable:** not read anywhere in the handshake (R17-5). The RIO may report it as information only.

## 4. Spine node state machine

States, published as a number on NT:

| # | State | Meaning |
|---|---|---|
| 0 | NOT_READY | TavSLAM is not ready, or not running |
| 1 | WAIT_RIO | The RIO value is missing or stale |
| 2 | REQUESTING | Request n published; waiting for the RIO's answer |
| 3 | MATCHING | Answer received; checking S in our own Stream 3 table |
| 4 | CONFIRMING | **New (ruling 6).** S matched here; waiting for TavSLAM to confirm it found S |
| 5 | LIVE | Poses may flow (subject to the gates in section 7) |
| 6 | BACKOFF | **New (ruling 6, review finding B2/B3).** A start failed; waiting before the next request |

Transitions (event -> next state; "fail(why)" means failures + 1, then BACKOFF):

| From | Event | Next |
|---|---|---|
| any | TavSLAM not ready, or its heartbeat stale | NOT_READY |
| NOT_READY | TavSLAM ready | WAIT_RIO, or REQUESTING if the RIO is fresh |
| any but NOT_READY | RIO heartbeat stale, or NT disconnected | WAIT_RIO |
| any but NOT_READY | RIO session id changed (robot program restarted) | REQUESTING (a failure only if the session ended before T_stable, section 5) |
| any but NOT_READY | TavSLAM instance id changed (TavSLAM restarted) | REQUESTING (a failure only if the session ended before T_stable, section 5) |
| WAIT_RIO | RIO heartbeat seen to increase | REQUESTING (n + 1) |
| REQUESTING | valid answer: echoes our id, answers n, n was already published, S >= 0 | MATCHING |
| REQUESTING | no answer within T_req | fail(NO_ANSWER) |
| MATCHING | bits equal and the gap check passes | CONFIRMING; tell TavSLAM (n, S, bits) |
| MATCHING | bits differ, gap too short, or S has left our table | fail(BITS_MISMATCH / NO_GAP / TOO_OLD) |
| MATCHING, CONFIRMING | the RIO's answer changes or is withdrawn | fail(ANSWER_CHANGED) |
| CONFIRMING | TavSLAM reports FOUND for exactly our (orin_sid, n, S), and the stamp bits from its own table equal ours | LIVE; the RIO must report LIVE for this start within T_to |
| CONFIRMING | TavSLAM reports NOT_FOUND (decisive at once) or NO_LOCK | fail(NOT_FOUND / NO_LOCK) |
| CONFIRMING | no confirmation within T_confirm | fail(CONFIRM_TIMEOUT) |
| LIVE | the RIO has not reported LIVE for this start within T_to of our LIVE | fail(RIO_NOT_LIVE) |
| LIVE | the RIO reported LIVE for (our id, n, S, bits) and then stopped | REQUESTING (SESSION_DROPPED) |
| LIVE | our echoed heartbeat is older than T_to; an echo counts only if its echo_orin_sid equals the current orin_sid | REQUESTING (ECHO_TIMEOUT) |
| LIVE | TavSLAM raises `request_n` (no camera locked for 1 s, or its trigger numbering restarted) | REQUESTING (TAVSLAM_REQUEST) |
| LIVE | a Stream 3 restart (the RIO clock or `triggerSeq` restarted) | REQUESTING (STREAM3_RESTART) |
| BACKOFF | the back-off time has passed, and the per-minute cap allows a request | REQUESTING (n + 1) |

Every state has an exit, either a timer or an outside event. No transition reads the pose path.

- **The RIO's LIVE lags ours** by one NT hop and one 20 ms loop. So "the RIO no longer reports LIVE"
  means it reported LIVE for this start and then stopped. Its first LIVE report is due within T_to.
  Otherwise the node would leave LIVE as soon as it entered it.
- **Echoes are per start.** `orin_sid` is fresh for every start, so an echo of the previous id never
  keeps a session alive (review finding B5c).

**The two restart cases a single-process design missed (review finding B1):**
- **TavSLAM restarts while the node is LIVE:** its instance id changes, so the node asks for a new
  start, and the fresh TavSLAM gets a gap to lock on. Without this the new TavSLAM would never lock.
- **The node restarts while TavSLAM stays up:** the node has a new `node_instance` and draws a new Orin
  session id. TavSLAM sees its session go stale, then the new instance, and withholds until it is
  LIVE again. Its cameras are still locked, so the new gap only has to agree with them. The RIO
  sees the new id, drops the old session (stops applying Stream 2) and answers the new request with
  a new gap. This case needs a TavSLAM report that does not exist yet ("the landmark at S agreed with
  an already locked camera", section 11).

## 5. Back-off, caps and spacing (ruling 6; review findings B2, B3)

The original proposal capped NO_LOCK retries at 3 and then stayed LIVE without a lock forever (B2). A
systematic mismatch, for example stamp bits written differently from Stream 3, repeated a start at
the NT round-trip rate and lost a large share of frames (B3). Instead:

- **Back-off:** after the f-th consecutive failure, wait min(T_bo0 * 2^(f-1), T_bo_max) before the next
  request. T_bo0 = 1 s, T_bo_max = 10 s (Aiden, 2026-12-09).
- **A short session counts as a failure:** a session that ends before it has been LIVE for T_stable
  (PLACEHOLDER 10 s) adds 1 to the failure count, whatever ended it. This catches a session that
  flaps (LIVE, lock lost, new start, LIVE again) and a TavSLAM that crash-loops (TavSLAM review,
  2026-12-06).
- **Reset:** the failure count goes to 0 only when a session has stayed LIVE for T_stable. An id or
  instance change does not reset it.
- **Minimum spacing:** no two requests closer than T_bo0, whatever the reason.
- **Per-minute caps on both sides:** the node sends at most 6 requests a minute. The RIO independently
  answers at most 6 a minute in total (the Orin session id changes on every start, so a cap per id
  would cap nothing) and ignores the rest. Each answer costs 2 frames, so
  the worst case is 12 frames a minute, about 0.3 % at 60 Hz. PLACEHOLDER.
- **B6** (the gate never confirmed that frames were matched from S) is closed by ruling 6 itself:
  LIVE now requires TavSLAM's FOUND.

## 6. Operator-visible fault (ruling 6)

- **The node raises a fault** when any of these holds (all PLACEHOLDER):
  - the failure count reaches F = 3;
  - both sides are ready but the session has not been LIVE for T_fault = 10 s;
  - the starts in the last minute have reached the per-minute cap;
  - the RIO is fresh but TavSLAM has not been ready for T_fault (camera unplugged, TavSLAM process
    dead).

  It clears the fault after T_stable LIVE. Each fault carries its own code, so the operator sees
  which one.
- **On NT:** the node's value carries the fault code, the last failure reason and the failure count.
  `spine_stats` mirrors them under `Spine/Orin/session/*` with the other `Spine/Orin/*` counters.
- **On the RIO:** a visible warning on the Driver Station (Aiden, 2026-12-09): `DriverStation.reportWarning` on
  each fault change, because a WPILib `Alert` only publishes to dashboards over NT (READ, its 2026.2.1
  `Alert` classes call only `SmartDashboard.putData`, bytecode). Also a WPILib `Alert` (`set`, `setText`) such as "Spine session: no session for 10 s (CONFIRM_TIMEOUT
  x3)", and writes a marker to the raw log on every state change. The RIO also raises its own fault
  when the node's heartbeat is stale while the robot program runs, since a dead node can't report
  itself.
- A fault never stops the triggers, Stream 4 or the robot. It is information for the operator only.

## 7. Gates on poses (three layers)

1. **TavSLAM** sends nothing unless the session it reads is LIVE and the pose's trigger is S or later
   (R17-10).
2. **Spine node:** a check in front of the Stream 2 sender. It passes a pose only when the state is
   LIVE and its `controller_timestamp` equals, **bit for bit**, the stamp of a trigger with
   `triggerSeq` >= S in the node's own trigger table for the current Stream 3 run. TavSLAM echoes
   trigger stamps unchanged, so an exact match is always available. The table must hold a few
   hundred ms of triggers (the matching ring of section 4 is sized for that). The existing order gate
   stays as it is.
   - Why not "timestamp >= stamp(S)", as first drafted: a pose carries only its timestamp, so the node
     can't tell which RIO run it came from. After a RIO reboot the Spine clock starts again near 0,
     so any old-run stamp is larger than the new stamp(S) and would pass. A robot-program restart on
     the roboRIO keeps the clock running (CLAUDE.md); SystemCore is UNVERIFIED. Found in TavSLAM's
     review, 2026-12-06.
3. **RIO:** the robot project's Stream 2 drain loop (main thread) applies a pose only while its own
   view is LIVE and stamp(S) <= timestamp. The library already drops a pose stamped in the future or
   older than the max age (READ, `SpineUDP.java`), which bounds an old-run pose after a reboot but
   doesn't exclude it the way layer 2 does. The receive thread and the library are unchanged.

**Count every pose a gate drops, by reason**, on the node and on the RIO. Expected and harmless: the
poses the node sends between its own LIVE and the RIO's LIVE, which the RIO drops.

## 8. D5: where the Orin-side NT client lives (decided 2026-12-09: B)

The state machine core is the same in every option: a ROS-free C++ class in `spine_link` (like
`TriggerStallDetector`), with no allocation after configure and no exceptions, driven by events and
`advance(now)`, and tested with gtest.

| Option | How | For | Against |
|---|---|---|---|
| **A** | ntcore (C++) linked into the companion; core, Stream 3 table and Stream 2 gate in one process | No extra hop; heartbeat timing is direct | A new dependency on the Orin (allwpilib's ntcore built for aarch64, not in rosdep) |
| **B** | Core in the companion; the NT input and output done by `spine_stats` (already uses pyntcore 2026.2.2), relayed over two ROS topics | No new dependency | A Python process and a ROS hop on the heartbeat path, latency UNVERIFIED; if `spine_stats` dies the session drops |
| **C** | The whole state machine in `spine_stats` (Python) | Smallest change | The Stream 3 table and the Stream 2 gate are in the companion, so every check crosses ROS; not unit-testable in C++ |

**Decided (Aiden, 2026-12-09): B**, moving to **A** only if the relay hop's **p99** exceeds 10 % of T_to
(50 ms at T_to = 0.5 s), measured in the fake-RIO integration test on the PC first, then on the Orin. With a 0.1 s heartbeat and a 0.5 s timeout, the margin
TavSLAM computed was only 0.1 s before any extra hop. The two relay topics between `spine_stats` and the companion are not named yet.

## 9. NT topics and fields (PROPOSED)

Two NT4 topics of type `int[]` (int64 each). Not persistent, not retained. A whole value arrives
atomically.
- An `int[]` carries a full int64 bit pattern: Java's `IntegerArrayPublisher.set(long[])` and
  `IntegerArraySubscriber.get()` return `long[]` (READ, ntcore-java 2026.2.1). pyntcore 2026.2.2
  round-tripped NaN bit patterns and -1 exactly (MEASURED on this PC, one local instance, not over a
  network).
- Names (accepted by Aiden, 2026-12-09): `/Spine/Session/orin` (written by the Spine node) and
  `/Spine/Session/rio` (written by the robot program).

| idx | `/Spine/Session/orin` | `/Spine/Session/rio` |
|---|---|---|
| 0 | version = 1 | version = 1 |
| 1 | orin_sid (random, nonzero, drawn fresh for every start) | rio_sid (random, nonzero, one per robot-program start) |
| 2 | hb (+1 on a fixed grid) | hb (+1 on a fixed grid) |
| 3 | state (section 4) | rio_state: 0 WAIT_ORIN, 1 GAP_PENDING, 2 ANSWERED, 3 LIVE, 4 LOST |
| 4 | req_n (0 = none) | echo_orin_sid |
| 5 | echo_rio_sid | echo_orin_hb |
| 6 | echo_rio_hb | ans_n (0 = none) |
| 7 | tavslam_instance (0 = none) | start_seq S (-1 = none) |
| 8 | tavslam_cam_mask | start_bits (the float64 stamp of S as int64 bits, verbatim) |
| 9 | live_start_seq (-1 = none) | gap_k |
| 10 | live_start_bits | answers_last_minute |
| 11 | failures | fault (0 = none) |
| 12 | last_reason | enabled (information only; never read by any gate) |
| 13 | fault (0 = none) | |

The RIO moves from ANSWERED to LIVE when the node's value shows LIVE with its own rio_sid, ans_n, S and
start_bits. It goes to LOST when the node's heartbeat is older than T_to.

## 10. Clocks (flag for Aiden)

- All protocol time is still RIO time. S's stamp travels verbatim as int64 bits, and the gap check
  subtracts two Spine stamps.
- **Liveness timers on the Orin** (heartbeat freshness, T_req, T_confirm, back-off) need a clock, and
  the only one there is the Orin's monotonic clock. They are timeouts only: no Orin time is ever put
  in a stamp, a packet or a pose. CLAUDE.md forbids reading an Orin clock "for protocol time", and
  this is not protocol time, but it is the first Orin clock read in the Spine node. **Allowed by
  Aiden (2026-12-08) for liveness timers only**: it times timeouts and never stamps data.
- The RIO's timers use `SpineClock` on the main loop.

## 11. Interface with TavSLAM (TavSLAM's format, adopted)

TavSLAM wrote the local interface: `docs/SESSION_INTERFACE.md` in the TavSLAM repository (2026-12-04,
confirmation fields added 2026-12-06; not public). This design adopts it as PROPOSED; SpineUDP owns the
`.msg` files and the names. In short:

- **Transport changed (Aiden, 2026-12-09):** the two rows below now cross as fixed structs in two
  shared-memory SPSC rings (`/spine.session`, `/tavslam.session`; [shm-ring.md](shm-ring.md)), each
  written every 0.1 s and at once on a change; the consumer acts on the newest row. The companion
  mirrors both onto ROS for logging. The field lists below are unchanged. Neither carries a time.
  - `spine/session` (node to TavSLAM): `node_instance`, a counter, `live`, the ids, `session_n`
    (= our req_n), `start_seq`, `start_stamp` (float64, verbatim), `pause_k`,
    `for_tavslam_instance`, and echoes of TavSLAM's counter.
  - `tavslam/session_status` (TavSLAM to node): `tavslam_instance`, a counter, `ready`,
    `ready_cam_mask`, `locked_cam_mask`, `request_n` with a reason, and the confirmation
    (`matched_session_n`, `match_outcome`, `matched_orin_sid`, `matched_start_seq`,
    `matched_start_stamp`).
- **Order (ruling 6):** once the RIO has answered, the node publishes the pending start with `live` = 0.
  TavSLAM looks S up in its own trigger table and reports. The node sets `live` = 1 only on FOUND for
  the same start.
- **What FOUND means (TavSLAM, 2026-12-06):** S is in TavSLAM's own table with equal bits and a gap in
  front of it, AND at least one camera was aligned at that gap: it locked from the landmark at S, or
  it was already locked and the landmark agreed with it. A camera that merely stayed locked does not
  count. Outcomes are 0 pending, 1 FOUND, 2 NOT_FOUND, 3 NO_LOCK.
- **No epoch number:** the start is identified by (orin_sid, session_n, start_seq, stamp bits). The
  node and TavSLAM detect a robot-program restart by different rules, so their epoch counts need not
  agree.
- **A real second check:** `matched_start_stamp` comes from TavSLAM's own table, not echoed from our
  message, so the node compares those bits with its own.
- **Freshness:** a counter that rose within T_stale = 0.5 s on the receiver's own clock. The first
  message from a new instance only seeds the counter.
- **Not built yet on TavSLAM's side:** a report for "the landmark at S agreed with an already locked
  camera". It is needed for the node-restart case, where TavSLAM's cameras stay locked.
- Our earlier answers to its four questions (2026-12-04) stand: `orin_sid` is fresh for every start;
  `live` waits for the match; the core runs in the companion, published from a 0.1 s timer that the
  Stream 2 path only reads as a snapshot; int64 fields are fine.

## 12. Tests (review finding B4)

Retry and back-off paths can't be shown by replaying recorded logs, because the gaps are already in
the recorded trigger train. So:
- **C++ gtests** on the core with scripted event sequences: every transition, both restart cases,
  back-off growth and reset, the per-minute cap, every fault and its clearing, a flapping session
  and a crash-looping TavSLAM (both must raise the fault), the RIO's LIVE arriving late or never,
  an echo of a previous orin_sid, and the no-allocation rule.
- **C++ gtests on the node's pose gate:** an exact-bits pass, an old-run stamp after a simulated reboot
  (rejected), a stamp of a trigger before S (rejected), and drop counts by reason.
- **Java tests** with a fake clock: the pulser's skip-2-then-S with consecutive `triggerSeq`, the
  seqlock answer handoff, the RIO answer cap, and the RIO's LIVE/LOST and Alert.
- **Integration (`launch_testing`):** `fake_rio.py` grows an NT responder (pyntcore server) and a fake
  TavSLAM that confirms, refuses or stays silent.
- **Enough for the retry paths** (Aiden, 2026-12-08), **plus one hardware check later.**
- **On a robot, later:** TavSLAM's proposed acceptance tests become ours. None of this is on the Dec 11
  test sheet; Robuzz runs without a session that day.

## 13. TavSLAM's confirmation of the consumer contract (2026-12-13)

Asked by message (Spine -> tavslam-agent, 21:20 EST): rings, header, consumer rules, what a
session or epoch change means, the full-ring rule, the two row layouts, polling, the code to link.
TavSLAM answered every item OK **as fitting its design (SESSION_INTERFACE.md, PROPOSED); nothing on
its side is built and its consumer build is not ordered.** Changes it asked for, all adopted:
- `request_reason` 5 = RING_RESYNC (a ring resync or reopen: data lost between node and TavSLAM).
- Padding written as zero and ignored on read (SpineSessionRow bytes 2-3 and 82-83; TavslamStatusRow
  bytes 2-7; its message said 2-7 for both rows, but bytes 4-7 of SpineSessionRow are `state`).
- No echo fields in the status row: the node sees "TavSLAM hears me" in `consumer_hb` / `tail`.
- Lost counts per record type on RESYNC, and counters readable without attaching.
- Two outbound rings from TavSLAM (status from its liveness thread, poses from the estimator).
- It withholds poses on a stricter rule than ours (live = 1 AND `for_tavslam_instance` = its own AND
  its own FOUND AND trigger >= `start_seq` AND vision on that trigger): compatible.
- Poll delay: it wants well under 5 ms worst case (Stream 4 at 200/s; trigger-to-pose median near
  10 ms on the Orin).
- Deployment (same IPC namespace, `/dev/shm`, user): NOT YET, Aiden's call; it notes Bot A was
  planned as JetPack 7.2 **without** Isaac ROS, which differs from D6.

## 14. Measurements (T4, D1 tripwire)

All MEASURED on PC-WSL (16 cores, WSL2), 2026-12-13, so ROUGH for the Orin.
- **Relay hop, row 13 (the D1 tripwire hop):** NT4 -> `spine_stats` -> ROS and back, a real
  `spine_stats` process against a private NT4 server, 600 rows each way at 10 Hz:
  NT -> ROS p50 0.64, p99 1.52, max 2.03 ms; ROS -> NT p50 0.70, p99 1.33, max 1.96 ms.
  **p99 1.5 ms against 50 ms (10 % of T_to = 0.5 s): option B stays.**
  Harness: `ros_ws/src/spine_bringup/scripts/measure_relay_hop.py --seconds 60`.
- **Ring hop, rows 14 and 15** (and 7, 8): `bench_ring_hop`, two processes over a real shm ring,
  an 88 B session row every 100 ms for 60 s per mode (600 rows), consumer polling in each mode;
  microseconds; Intel Core 7 240H, 16 vCPU, load average 1-7:

  | Poll mode | one-way p50 / p99 / max | ping-pong (row 14 out, row 15 back) p50 / p99 / max |
  |---|---|---|
  | busy spin | 3 / 11 / 625 | 3 / 18 / 1374 |
  | sleep 0.1 ms | 73 / 183 / 405 | 160 / 361 / 459 |
  | **sleep 1 ms (the companion's `ring_poll_period_s`)** | **512 / 1196 / 1291** | **1110 / 2266 / 67739** (one WSL stall) |
  | sleep 10 ms | 5045 / 10060 / 10169 | 10114 / 10327 / 20205 |
  | sleep then spin | 1 / 11 / 668 | 4 / 33 / 4231 |

  **Chosen poll interval: 1 ms** (the companion's ring thread reads `/tavslam.session` and
  `/tavslam.pose` and runs the session tick every 1 ms). Added latency at p99: 1.2 ms one way,
  2.3 ms for a round trip: **about 2 % and 5 % of the 50 ms tripwire**, and under TavSLAM's 5 ms
  worst-case wish at p99. Polling alone does not break the rule. The 0.1 ms mode would cut it to
  0.2 ms at ten times the wake-ups; sleep-then-spin is the fallback if the Orin shows a worse tail.
  The companion first read `/tavslam.session` from its 0.1 s timer, which would have added up to
  100 ms (over the tripwire); that was changed to the 1 ms ring thread on 2026-12-13.
- **End to end (MEASURED, `test_session_integration`, 4 runs):** from the first request to LIVE
  in 0.2 to 0.5 s; a new LIVE 1 to 3 s after a robot-program restart (the 1 s back-off included).
  Before the fix below, the first start failed TOO_OLD in 5 of 6 checker runs, because the RIO
  answered with the first trigger of its run (no S-1 to check the gap against): safe (1 s back-off),
  but a lost second at every robot-program start. **Fixed on the RIO side (2026-12-13):** the
  pulser's start gate never begins a gap before the run's first trigger, so S always has an S-1
  (`SessionStartGate`, test `startNeverUsesTheRunsFirstTrigger`; the fake RIO does the same). The
  node's rule is unchanged.
- **To repeat on the Orin** (inside the deployment image, Spine nodes and nothing else heavy
  running, then again with TavSLAM running): `source ros_ws/scripts/env.sh`; `python3
  ros_ws/src/spine_bringup/scripts/measure_relay_hop.py --seconds 600`;
  `ros_ws/build/spine_link/bench_ring_hop --seconds 60 --mode all`. Record p99 and max. The tripwire
  is p99 > 50 ms on the relay hop; the ring poll must stay well under 5 ms at p99 (TavSLAM).

## 15. As built (2026-12-13)

**Where the code lives.** `spine_link`: `session_rows.hpp` (NT rows and the two shm rows),
`session_core.hpp/.cpp` (the state machine), `shm_ring.hpp` (the ring), `ring_records.hpp`
(record types, names, sizes, the FusedPose record), `ring_ports.hpp` (open/retry/heartbeat around a
ring), `shm_reference_consumer.hpp` (for TavSLAM); the companion wires them. `spine_stats`:
`session_relay.py`. `spine_interfaces`: `SessionRow.msg`, new `LinkStats` fields. RIO side:
`SessionRows` and `SessionResponder` in `SpineUDP.java`, the pulser hook in `BenchTriggerPulser`,
`SpineSessionClient` in the bench.

**Switches (all default off, so nothing changes today):** companion `shm_rings`, `session_enabled`,
`pose_source` (`ros` | `shm`), `ring_name_prefix`, `ring_poll_period_s`; RIO Preference
`Spine/sessionEnabled`. Required pairs (refused at start, review 2026-12-13): `session_enabled`
needs `shm_rings` (TavSLAM's status arrives only on the ring), and `pose_source: shm` needs
`session_enabled` (TavSLAM sends no pose without a LIVE session). Turning the gate on is Aiden's decision after the hardware check.

**What each timer does (Aiden asked, 2026-12-13):**
| Parameter | Value | Does |
|---|---|---|
| `session_t_hb_s` | 0.1 s (Aiden) | Heartbeat grid of both rows and both rings; the companion publishes the Orin row and the session ring row on it |
| `session_t_to_s` | 0.5 s (Aiden, PLACEHOLDER) | RIO heartbeat stale; the RIO's first LIVE report due; echo timeout in LIVE; ring heartbeats stale |
| `session_t_stale_s` | 0.5 s (PLACEHOLDER) | TavSLAM's status counter stale |
| `session_t_req_s` | 2 s (PLACEHOLDER) | Wait for the RIO's answer (and for S to arrive on Stream 3) |
| `session_t_confirm_s` | 1.0 s (Aiden) | Wait in CONFIRMING for TavSLAM's FOUND, then CONFIRM_TIMEOUT. **It does not reset anything** |
| `session_t_bo0_s`, `session_t_bo_max_s` | 1 s, 10 s (Aiden) | Back-off after the f-th consecutive failure: min(1 s x 2^(f-1), 10 s); also the minimum spacing of requests |
| `session_t_stable_s` | 10 s (PLACEHOLDER) | **LIVE this long resets the failure count (so the next back-off starts at 1 s again) and clears every session fault**; a session shorter than this counts as a failure |
| `session_t_fault_s` | 10 s (PLACEHOLDER) | No LIVE while both sides are ready, or the RIO fresh but TavSLAM not ready, for this long -> fault |
| `session_cap_per_minute` | 6 (PLACEHOLDER) | Requests per 60 s; reaching it raises CAP_REACHED |
| `session_fault_failures` | 3 (PLACEHOLDER) | Consecutive failures that raise FAILURES |
| `session_gap_k`, `session_trigger_period_s` | 2, 1/60 s | The node's gap check: ts(S) - ts(S-1) >= (k + 0.5) periods |
Tests pin both rules: the back-off reaches 10 s and stays, then restarts at 1 s after a LIVE of
T_stable; CONFIRM_TIMEOUT fires at exactly T_confirm.

**Where the code differs from sections 4-7** (the full list, A1-A14, is the header of
`session_core.hpp`):
- **A2:** a restart or a returning side during BACKOFF stays in BACKOFF until the deadline (the
  section 4 table said REQUESTING); otherwise a crash-looping peer could cut the back-off short.
- **A1:** a new `rio_sid` or `tavslam_instance` is counted as a restart, and its first row only seeds,
  so the node waits for a second row before requesting.
- **A6:** an S not yet received on Stream 3 is waited for until T_req (NO_ANSWER), not failed.
- **A8:** a Stream 3 restart during MATCHING or CONFIRMING abandons the attempt without a failure.
- **A5, changed 2026-12-14 after the hardware check:** a LOWER TavSLAM counter under the same
  instance id is a TavSLAM restart (a restarted TavSLAM that reused its id was ignored forever);
  an equal counter is still a duplicate.
- **A13:** `tavslam_cam_mask` (Orin row index 8) carries ready_cam_mask in bits 0-7 and
  locked_cam_mask in bits 8-15.
- Ring faults (RING_FULL 10, RING_STALE_CONSUMER 11, RING_VERSION 12, RING_STALE_PRODUCER 13) go into
  the Orin row's fault field when there is no session fault, so the RIO warns on them too.
- The Stream 2 gate (layer 2) runs before the order gate, so a gated pose never advances it, and a
  fault never closes it by itself (D4).
- **RIO side** (`SessionResponder`, `SessionStartGate`, `SessionStartHandoff` in `SpineUDP.java`;
  `SpineSessionClient` in the bench; all inert unless `Spine/sessionEnabled`): the pulser hands the
  main loop a request token, not n (the node may reuse n = 1 after its own restart), and a request is
  keyed by (orin_sid, req_n). Node freshness means its hb **changed**, so a restarted node counting
  from 1 is still fresh. The node going stale for T_to moves the RIO to LOST (poses not applied); its
  own fault **NODE_STALE = 20** is raised only after 10 s (T_fault), so boot order does not warn. The
  RIO mirrors the node's fault code, and on every fault change calls `DriverStation.reportWarning`
  and sets a WPILib `Alert` with the same text. `SpineBench/poseSessionGated` counts poses the RIO
  gate (layer 3) did not apply. The raw-log marker on each state change (section 6) belongs in the
  robot project (Robuzz) and is not built; Robuzz's copy of the library is not re-synced (Aiden's
  call).

## 16. Open for Aiden

1. Turning `session_enabled` / `Spine/sessionEnabled` on, after the hardware check.
2. T_stale, T_req, T_stable, the cap, F and T_fault: still PLACEHOLDERs (defaults above).
3. T_to waits on a measured NT round trip on the robot (the hardware check records it).
4. The deployment of the rings (one container, host processes, or two containers sharing IPC).
5. The flaky Robuzz logger test fix (work-order report, T5b) and the CAN median (T5c).
