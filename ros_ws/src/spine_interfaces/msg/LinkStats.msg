# Orin-side Spine link counters, published by the companion about once per second on
# spine/stats. All counters are cumulative since the companion started.

builtin_interfaces/Time stamp  # Orin ROS time of this snapshot. Diagnostics only, never protocol time

# Stream 2 (poses to the RIO)
uint64 poses_sent
uint64 withheld_no_fix
uint64 withheld_bad_timestamp
uint64 withheld_stale
uint64 withheld_out_of_order
uint64 send_errors

# Stream 1 and Stream 3 (from the RIO)
uint64 odom_recvd
uint64 odom_seq_gaps     # missing Stream 1 seq values
uint64 trig_recvd        # Stream 3 packets received
uint64 triggers_missed   # triggerSeq values never seen (5+ Stream 3 packets lost in a row)
uint64 decode_errors     # wrong-length datagrams (any stream), or an inconsistent Stream 3 table

# Stream 4 (raw odometry from the RIO)
uint64 raw_recvd         # Stream 4 packets received
uint64 raw_seq_gaps      # missing Stream 4 seq values
uint64 raw_decode_errors # wrong-length Stream 4 datagrams (also counted in decode_errors)

# Trigger stall check (RIO time only): Stream 4 flowing but no trigger for over 0.5 s, or none ever
uint64 trig_stalls       # stall episodes, each counted once

# RIO restarts
uint64 rio_restarts
float64 last_restart_controller_timestamp  # RIO time of the first packet after the latest restart; NaN if none

# Session handshake (docs/session-handshake.md; all zero while session_enabled is false)
uint64 session_starts           # start requests published (req_n raised)
uint64 session_lives            # times the session went LIVE
uint64 session_failures_total   # failed starts and short sessions (each sent the core to BACKOFF)
uint64 session_restarts_rio     # RIO session id changed (robot program restarted)
uint64 session_restarts_tavslam # TavSLAM instance changed
uint64 withheld_session_not_live     # Stream 2 gate: session not LIVE
uint64 withheld_session_not_in_table # Stream 2 gate: stamp not a known trigger of this run
uint64 withheld_session_before_start # Stream 2 gate: trigger before the start trigger S
uint64 session_clock_backwards  # Orin monotonic clock went backwards (liveness timers only)

# Shared-memory rings to TavSLAM (docs/shm-ring.md)
uint64 ring_written      # records written to /spine.data and /spine.session
uint64 ring_unwritten    # records NOT written (full ring or stalled consumer); cumulative, never reset
uint64 ring_full_events  # transitions into RING_FULL
uint64 ring_not_attached # records skipped because no consumer had attached yet (not a fault)
uint64 ring_resyncs      # times the companion's consumer of /tavslam.* saw a producer restart or epoch
uint64 ring_records_skipped  # /tavslam.* records dropped unread: too long, unknown type or undecodable
uint32 session_state     # SessionCore state (0 NOT_READY .. 6 BACKOFF)
uint32 session_fault     # fault code shown to the operator (0 = none); ring faults included
