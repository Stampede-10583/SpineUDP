# Shared-memory rings between the Spine companion and TavSLAM (BUILT on Spine's side 2026-12-13; TavSLAM's side not built)

Status (2026-12-13): **Spine's side is built and tested in simulation** (`spine_link/shm_ring.hpp`,
`ring_records.hpp`, `ring_ports.hpp`, `shm_reference_consumer.hpp`; the companion with `shm_rings: true`).
Aiden picked option 1 for a full ring (section 5) and ruled out an Orin arrival time in the slots
(section 7 item 1, D3). TavSLAM confirmed the consumer contract on 2026-12-13 as fitting its design
(not built; its answers in `session-handshake.md` section 13). Nothing has run on an Orin. Where this
page and the code differ, the code and `session-handshake.md` section 13 win; the differences are
listed in section 9 below. Labels: READ (in this repo, or an API, on this PC),
MEASURED (machine named), UNVERIFIED, ROUGH. Every size and timer is a PLACEHOLDER.

## 1. What Aiden decided (2026-12-09)
- Shared memory carries the high-rate data (Stream 4, triggers, fused pose) **and** the session rows,
  each as a single-producer, single-consumer (SPSC) ring.
- Each ring has a **session counter** in its header, so a restart on either side is detected, and a
  **version field**.
- **Full-queue rule, in Aiden's words:** "a full-queue rule that raises a fault and never drops
  samples". Section 5 says what a bounded ring can and cannot promise against that; the option is
  Aiden's pick.
- TavSLAM must confirm the consumer side.
- Logging, dashboards, diagnostics and the NetworkTables relay stay on the ROS side, fed by the
  companion.

## 2. Rings (one per producing thread and direction)
SPSC means one writing thread. The companion writes from two threads today: Streams 3 and 4 arrive
on the epoll receive thread (READ, `companion_node.cpp`), and the session core publishes from a
0.1 s timer (READ, `session-handshake.md` section 11). So:

| Ring (POSIX shm name) | Producer thread | Consumer | Records | Rate |
|---|---|---|---|---|
| `/spine.data` | companion receive thread | TavSLAM hot-path process | Stream 4 datagram; Stream 3 datagram | 200 + ~60 per s |
| `/spine.session` | companion ring thread | TavSLAM | session row (node to TavSLAM) | 10 per s + on change |
| `/tavslam.pose` | TavSLAM output thread | companion ring thread | fused pose | <= 1 per trigger |
| `/tavslam.session` | TavSLAM session thread | companion ring thread | session status row | 10 per s + on change |

If one TavSLAM thread produces both poses and status rows, those two may share one ring (TavSLAM's
call). Stream 1 stays ROS-only: TavSLAM ignores it today (READ, `interface-contract.md`).

## 3. Layout (version 1)
- **Header** (one 4 KiB page): `magic` (8 bytes, "SPINERNG"), `version` u32 = 1, `header_size`,
  `slot_size`, `capacity` (power of two); then, each on its own 64-byte cache line:
  - producer-owned: `producer_session` u64 (random, nonzero, drawn at every producer start),
    `epoch` u32 (raised after a full-ring recovery, section 5), `head` u64 (next record index),
    `producer_hb` u64 (raised every 0.1 s), `fault` u32, counters `written`, `unwritten`,
    `not_attached`;
  - consumer-owned: `consumer_session` u64 (random, nonzero, drawn at every consumer start),
    `consumer_hb` u64, `tail` u64 (next record to read).
- **Slot** (fixed `slot_size`, 384 B for the data ring): `type` u16, `len` u16, `epoch` u32,
  `producer_session` u64, `index` u64 (= its position, consecutive), then the payload.
- **Payloads (proposed; consumer-side, so TavSLAM confirms):**
  - Stream 3 and Stream 4: **the UDP datagram bytes verbatim** (88 B and 360 B). The wire format is
    already pinned by the golden vectors on both ends, so there is no second layout to keep in
    lockstep, stamps stay bit-exact, and the ring carries what TavSLAM's replay logs already hold.
  - Fused pose: a fixed little-endian struct of `FusedPose` (`controller_timestamp` f64,
    `trigger_seq` i64, x, y, theta f64, `valid` u8), 48 B.
  - Session rows: fixed structs of the fields in `session-handshake.md` section 11, layout written
    by SpineUDP (it owns the `.msg` files), with `static_assert`ed offsets.
- A C++20 header `spine_link/shm_ring.hpp`, ROS-free, shared by both ends: `std::atomic<uint64_t>`
  in shared memory (`static_assert(is_always_lock_free)`), release store of `head` after the slot
  is written, acquire load by the reader. No allocation after open; no locks.

## 4. Attach and restart (the session counters)
- **Each producer creates and owns its ring.** At start it opens the name (creating it if absent),
  checks `magic`, `version` and sizes, sets `producer_session` to 0, resets `head`, then writes a new
  `producer_session`.
- **A consumer attaches** by writing a new `consumer_session`, setting `tail = head`, and raising
  `consumer_hb` every 0.1 s. **Before the first attach** the producer writes nothing and counts
  `not_attached`. That is not a fault: it is the normal state while TavSLAM has not started, and the
  handshake already shows it (NOT_READY).
- **Attached, then the consumer heartbeat stops for T_to:** the producer stops writing, latches
  `fault = RING_STALE_CONSUMER` and counts every record it does not write in `unwritten`, the same
  accounting as a full ring. The fault clears when a consumer attaches again (a new
  `consumer_session`).
- **Producer restart:** the producer cannot reset `tail` (the consumer owns it), so after it resets
  `head` it treats the consumer as detached and writes nothing until the consumer resyncs. The
  consumer sees `producer_session` change, discards any slot whose `producer_session` or `epoch`
  differs from the header's, sets `tail = head` and writes a new `consumer_session`; the producer
  then counts it attached again. Fullness is always `head - tail` after that resync. A producer
  heartbeat older than T_to makes the consumer reopen the name (the producer may have recreated it).
- **Consumer restart:** the new consumer attaches as above (`tail = head`), so it starts with the next
  record; what the old consumer had not read is lost to it, and the restart itself is announced by
  the session handshake (a new TavSLAM instance).
- **Version mismatch:** the consumer refuses to attach and raises `RING_VERSION`.
- The heartbeats are timed on the Orin monotonic clock: liveness only, as ruled on 2026-12-08.

## 5. Full ring (Aiden picks)
The data ring's producer is the UDP receive thread. It cannot wait for space: while it waits the
kernel socket buffer fills and the kernel drops datagrams silently. With a bounded ring and a
consumer that stops reading, **some records cannot be delivered**. What the design can promise is
**no silent drop and no overwrite**: every record not delivered is counted and announced.
- **Option 1 (recommended):** on full, the producer stops writing, latches `fault = RING_FULL`, and
  counts each record it cannot write in `unwritten`. When the consumer has drained the ring, the
  producer raises `epoch` and resumes. The consumer sees the new epoch, resets its stream state and
  asks for a new session start. Cost: data between full and recovery is gone (counted), plus one
  session start (2 frames).
- **Option 2:** the receive thread blocks until space. Cost: the kernel then drops silently and
  uncounted (only in `/proc/net/snmp`), and Streams 1, 3 and 4 all stall together. Not recommended.
- **Option 3:** option 1 plus a larger spill buffer in the companion. It only postpones the same case.
- **Sizing (ROUGH):** 2048 slots x 384 B = 768 KiB holds about 7.8 s of data. A healthy consumer
  should never come near that, so a full ring means a stalled consumer, which is what the fault
  says.
- The session rings carry a fresh row every 0.1 s. The consumer acts on the newest row it has read,
  as TavSLAM's keep-last-1 topics did (TavSLAM to confirm). A full session ring follows the same
  option and raises the same fault (256 slots: about 5-8 s of the companion's 30-50 rows/s on
  `/spine.session`; ROUGH). Its rows are state, not
  events, so the next row after recovery replaces what was missed.

## 6. Faults and the ROS side
- `RING_FULL`, `RING_STALE_CONSUMER`, `RING_VERSION` and `RING_STALE` (producer heartbeat stale while attached) go to
  `/diagnostics` (ERROR), to `Spine/Orin/ring*` counters on NT, and on the RIO to a WPILib `Alert`
  **and** a `DriverStation.reportWarning`. A WPILib `Alert` only publishes to dashboards over NT: the
  2026.2.1 `Alert` classes call `SmartDashboard.putData` and no DriverStation report (READ, bytecode). **No fault blocks driving or sampling**
  (Aiden, decision 3).
- **The companion keeps the ROS side:** it still publishes `spine/odometry`, `spine/raw_odometry`,
  `spine/triggers`, stats, events and `/diagnostics`. It mirrors every pose and session row it
  reads from or writes to a ring onto ROS topics for logging (PROPOSED names: `spine/fused_pose_rx`,
  `spine/session`, `spine/session_status_rx`).
- **One pose source at a time:** a companion parameter `pose_source` = `shm` (production) or `ros`
  (bench, the synthetic node and `launch_testing`, unchanged). It is chosen at start; never both.

## 7. Open (Aiden or TavSLAM)
1. **Orin arrival time in the slot** (Aiden): TavSLAM's frame matcher compares when Stream 3 and a
   frame arrived (B5a), and its replay logs record arrival time. Today's ROS messages deliberately
   carry no Orin receive time (READ, `spine-link.md` section 3.1). The companion could write
   `arrival_ns` (CLOCK_MONOTONIC) into each data slot as diagnostic/order data, never as a stamp.
   That is outside the liveness-only ruling, so it needs Aiden's word. The alternative is for
   TavSLAM to read the clock when it dequeues, which adds the wake-up delay to its error.
2. Full-ring option (section 5): 1, 2 or 3.
3. **Wake-up** (ROUGH): the consumer waits on a shared futex word that the producer bumps per
   record, or polls. The futex needs no allocation; cross-process use on the Orin kernel is
   UNVERIFIED.
4. **Shared memory across processes needs a shared IPC namespace:** the Spine nodes and TavSLAM in
   the same Isaac ROS container, or `--ipc` shared or a shared `/dev/shm` mount, and the same user.
   Nothing written says which (UNVERIFIED).
5. **TavSLAM's first answers (tavslam-agent, 2026-12-09; UNVERIFIED, no commitment from Aiden):**
   - verbatim datagram bytes in the slot: **yes**, it is the format its replay already decodes;
   - act on the newest session row: **yes in principle**, if no session rule needs every row;
   - Orin arrival time stamped by the producer: **preferred**, since a dequeue stamp adds the
     consumer's scheduling delay to the frame-matcher comparison (input to item 1, not a ruling);
   - **not designed yet on its side:** the outbound thread count (its design points to two producers,
     so two outbound rings as in section 2), reacting to `epoch` or `producer_session`, the
     wake-up, the container layout, and a consumer heartbeat that keeps running when the estimator
     stalls.

## 8. Tests (when built)
gtests with two processes (fork): in-order delivery, both restarts, full ring -> fault and epoch,
version mismatch, consumer absent, a stale producer, a torn-slot check, and zero allocation after
open. The existing `launch_testing` path stays on `pose_source = ros`, and a fake TavSLAM consumer
covers `shm`.

## 9. As built (2026-12-13)
- **Header:** as section 3, plus `stale_events`, per-type cumulative `unwritten_by_type[8]` (types
  0-7; TavSLAM asked for per-type loss), and the snapshot fields a consumer needs to report an exact
  gap. `RingView::peek_counters()` reads every counter without attaching (TavSLAM's request).
- **Record types** (`ring_records.hpp`): 1 SpineSessionRow (88 B), 2 TavslamStatusRow (72 B),
  3 Stream 3 datagram (88 B), 4 Stream 4 datagram (360 B), 5 FusedPose (48 B). Slots: data 384 B x
  2048, session rows 120 B x 256 (the companion writes about 30-50 rows/s, ROUGH), poses 72 B x 256 (PLACEHOLDER capacities).
- **Full ring: option 1 (Aiden, 2026-12-13).** `read()` returns `kResync` with `lost` (exact for an
  epoch gap; a lower bound after a producer restart) and `lost_by_type`; a record after a resume is
  never delivered as if it followed the record before the full. `unwritten` is never reset.
- **`epoch` only rises** (a deviation from section 4: `begin()` keeps it), so a consumer still on an
  old producer session never sees a false epoch change; sessions are told apart by
  `producer_session`.
- **Stale consumer:** `RING_STALE_CONSUMER` with the same accounting as a full ring; it resumes (with
  an epoch bump) when the consumer heartbeat moves again and the ring has drained, or a new consumer
  attaches.
- **Torn slots:** release store of `head` after the slot, acquire load before reading; the producer
  reuses a slot only after an acquire load of `tail` past it. The slot header is checked only to
  reject old sessions or epochs and corruption.
- **Polling (v1):** one companion ring thread polls `/tavslam.session` and `/tavslam.pose` every
  `ring_poll_period_s` (1 ms) and runs the session tick; it is the only writer of `/spine.session`. Poll cost MEASURED in `session-handshake.md` section 14.
- **Names:** plain POSIX names under `/dev/shm`; `ring_name_prefix` (tests) gives private names.
  Nothing assumes one container: host processes or containers sharing IPC both work (UNVERIFIED on
  the Orin). The producer never unlinks on exit; a consumer sees the stale heartbeat and reopens.
- **Session ids must never repeat across restarts** (hardware check 2026-12-14): draw them from a
  non-deterministic source at every start, never from a configured seed. The reference consumer's
  `seed` defaults to 0 = random. As a second defence the ring never republishes the id already in
  the header (`detail::distinct_session`, both sides), so a restart stays visible even on a
  collision.
- **A dead producer** whose name is still in `/dev/shm`: both consumers keep `RING_STALE_PRODUCER`
  latched while it is still the same dead producer (no new session, heartbeat or record), and count
  no further gap (fixed after review, 2026-12-13). They differ in when they report the loss:
  - the companion's `ConsumerPort` (`ring_ports.hpp`) reports **one gap at once**, when it first
    sees the producer stale;
  - the `ReferenceConsumer` that TavSLAM links (`shm_reference_consumer.hpp`) reports **no gap at
    death**, and one `kResync` (`kProducerRestart`) when a new producer begins. Raising `request_n`
    while the companion is dead would help nobody, so this is intended.
