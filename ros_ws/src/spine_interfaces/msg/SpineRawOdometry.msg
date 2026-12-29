# One Stream 4 packet (RIO -> Orin): the raw sensors under Stream 1. Published on
# spine/raw_odometry by the companion. This is TavSLAM's only odometry input (decision R17-2).
#
# No header, on purpose (see SpineOdometry.msg). Every *_ts field is RIO time (s), carried in a
# float64 bit-for-bit; never convert it through builtin_interfaces/Time. Under the current
# tick-only rule the RIO sets every *_ts equal to sample_ts.
#
# This robot is fixed at 4 modules (decision D3, 2026-12-03): the per-module arrays have exactly 4
# slots, in YAGSL module-file order, and module_count is always 4. Units are the wire's (radians,
# metres, seconds); docs/spine-link.md has the full field contract.

int64 seq                    # Stream 4 packet sequence number; 0 after a robot-code restart
float64 sample_ts            # RIO time the tick read its signals
int64 status                 # bitfield: 0-3 drive OK, 8-11 steer OK, 16 gyro, 17 accel,
                             # 18 accum_z/yaw, 19 SystemCore IMU, 20 robot enabled; 21-63 zero
int32 module_count           # always 4

float64[4] drive_pos         # rad of wheel, cumulative, never wrapped; forward roll positive
float64[4] drive_vel         # rad/s of wheel
float64[4] drive_current     # A, signed torque-producing current; NaN if not sampled
float64[4] drive_ts          # s, stamp of drive_pos (drive_vel and drive_current share it)
float64[4] steer             # rad, (-pi, pi], CCW from above, 0 = rolling toward robot +x
float64[4] steer_ts          # s

float64[3] gyro              # rad/s, robot frame (x forward, y left, z up)
float64 gyro_ts              # s, stamp of gyro z
float64[3] accel             # m/s^2, gravity included
float64 accel_ts             # s
float64 accum_z              # rad, unwrapped
float64 yaw                  # rad, unwrapped; fallback only
float64 yaw_ts               # s (accum_z shares it)

float64[3] sc_gyro           # SystemCore IMU, rad/s; NaN when not implemented
float64[3] sc_accel          # SystemCore IMU, m/s^2, gravity included; NaN when not implemented
float64 sc_ts                # s; NaN when not implemented
