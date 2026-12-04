// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import frc.lib.SpineUDP.SpineUDP.OdometrySample;
import frc.lib.SpineUDP.SpineUDP.RawOdometrySample;
import frc.lib.SpineUDP.SpineUDP.RawOdometrySource;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;

/**
 * Stream 4 source for the bench RIO: the raw sensors a four-module swerve would report while
 * driving the same figure-eight as {@link SyntheticOdometrySource}.
 *
 * <p>Every value is derived from that source's closed-form path, so Streams 1 and 4 agree:
 *
 * <ul>
 *   <li>Each module's velocity is the chassis velocity plus {@code omega x r} at the module's
 *       position. {@code steer} is its direction (held while the module is nearly stopped, as a
 *       real module would), {@code drive_vel} its speed over the wheel radius, and {@code drive_pos}
 *       the cumulative integral of {@code drive_vel}. No module flipping is simulated: wheel speed
 *       is never negative.
 *   <li>{@code drive_current} is a simple model: a friction term plus a term proportional to the
 *       wheel's acceleration.
 *   <li>{@code gyro_z = omega}; {@code gyro_x = gyro_y = 0} (the floor is flat).
 *   <li>The accelerometer reads the chassis acceleration rotated into the robot frame, plus
 *       {@code +9.80665} on z.
 *   <li>{@code yaw} and {@code accum_z} are the unwrapped heading.
 *   <li>The SystemCore IMU block stays NaN with its status bit clear.
 * </ul>
 *
 * <h2>Stamps</h2>
 *
 * <p>{@link StampMode#TICK_ONLY}, the default, is the wire contract: every {@code _ts} is {@code
 * sample_ts}. {@link StampMode#TIERED} is opt-in test stimulus only, for the consumer's
 * de-duplication: Tier 2 values ({@code drive_current}, {@code gyro_x/y}, accelerometer, {@code
 * accum_z}/{@code yaw}) change only every second tick, and {@code accel_ts}/{@code yaw_ts} hold the
 * tick at which their value last changed. All stamps are still {@link SpineClock} tick times.
 *
 * <p>Both modes keep the consumer's invariants: {@link SpineClock} is read once per tick as {@code
 * sample_ts}; every {@code _ts <= sample_ts}; each {@code _ts} is non-decreasing. Only the
 * labelled {@link RawFaults#requestBackwardStamp()} fault breaks them, on purpose.
 *
 * <h2>Threads</h2>
 *
 * <p>{@link #fill} and {@link #fillAt} run on the odometry thread only and keep thread-confined
 * state. The main thread talks to it only through volatile setters ({@link #setRobotEnabled}) and
 * the {@link RawFaults} holder. Allocation-free per tick.
 */
public final class SyntheticRawOdometrySource implements RawOdometrySource {
  /** What the {@code _ts} fields hold. */
  public enum StampMode {
    /** Every {@code _ts} equals {@code sample_ts}: the wire contract. */
    TICK_ONLY,
    /** Tier 2 values and stamps update every second tick: consumer test stimulus only. */
    TIERED
  }

  /** Module count; Stream 4 is fixed at four modules for this robot. */
  public static final int kModules = VisionLinkProtocol.RAW_ROBOT_MODULE_COUNT;

  /** Module positions from the robot center, metres, in front-left, front-right, back-left, back-right order. */
  static final double[] kModX = {0.3, 0.3, -0.3, -0.3};

  static final double[] kModY = {0.3, -0.3, 0.3, -0.3};

  /** Wheel radius, metres (a 4 in wheel). */
  static final double kWheelRadius = 0.0508;

  static final double kGravity = 9.80665;

  /** Accelerometer rail: 2 g, the Pigeon's encoded range. */
  static final double kAccelRail = 2.0 * kGravity;

  private static final double kFrictionAmps = 1.5;
  private static final double kAmpsPerRadPerSec2 = 0.05;
  private static final double kHoldSteerBelowMps = 1e-3;

  private final SyntheticOdometrySource m_path;
  private final StampMode m_stampMode;
  private final RawFaults m_faults;

  private volatile boolean m_robotEnabled;

  // Odometry-thread state.
  private final OdometrySample m_pose = new OdometrySample();
  private final double[] m_accel = new double[3];
  private final double[] m_drivePos = new double[kModules];
  private final double[] m_driveOffset = new double[kModules];
  private final double[] m_lastWheelSpeed = new double[kModules];
  private final double[] m_lastSteer = new double[kModules];
  private final double[] m_current = new double[kModules];
  private final double[] m_driveTs = new double[kModules];
  private final double[] m_steerTs = new double[kModules];
  private double m_gyroX;
  private double m_gyroY;
  private double m_accelX;
  private double m_accelY;
  private double m_accelZ;
  private double m_accumZ;
  private double m_yaw;
  private double m_accelTs = Double.NaN;
  private double m_yawTs = Double.NaN;
  private double m_lastT = Double.NaN;
  private long m_tick;
  private long m_rng;
  private int m_resetsSeen;
  private int m_backwardSeen;
  private long m_staleTicks;

  /**
   * Creates a tick-only source following {@code path}, with no faults.
   *
   * @param path the Stream 1 source whose path this one reports the sensors of
   */
  public SyntheticRawOdometrySource(SyntheticOdometrySource path) {
    this(path, StampMode.TICK_ONLY, new RawFaults(), 10583L);
  }

  /**
   * Creates a source.
   *
   * @param path the Stream 1 source whose path this one reports the sensors of
   * @param stampMode what the {@code _ts} fields hold
   * @param faults fault-injection settings, written by the main thread
   * @param seed seed for the fault RNG; nonzero
   */
  public SyntheticRawOdometrySource(
      SyntheticOdometrySource path, StampMode stampMode, RawFaults faults, long seed) {
    m_path = path;
    m_stampMode = stampMode;
    m_faults = faults;
    m_rng = seed != 0 ? seed : 0x9E3779B97F4A7C15L;
    java.util.Arrays.fill(m_lastSteer, Double.NaN);
    java.util.Arrays.fill(m_driveTs, Double.NaN);
    java.util.Arrays.fill(m_steerTs, Double.NaN);
  }

  /**
   * Sets the robot-enabled status bit. Called from the main thread (e.g. robotPeriodic), so the
   * odometry thread never calls DriverStation, which takes a lock.
   *
   * @param enabled whether the robot is enabled
   */
  public void setRobotEnabled(boolean enabled) {
    m_robotEnabled = enabled;
  }

  /**
   * Returns the fault-injection settings this source reads.
   *
   * @return the faults holder
   */
  public RawFaults getFaults() {
    return m_faults;
  }

  @Override
  public boolean fill(RawOdometrySample dest) {
    return fillAt(SpineClock.now(), dest);
  }

  @Override
  public long getStaleTickCount() {
    return m_staleTicks;
  }

  /**
   * Fills {@code dest} as the tick at controller time {@code sampleTs} would. Odometry thread only;
   * successive calls must pass non-decreasing times.
   *
   * @param sampleTs the tick's single clock read, in seconds
   * @param dest sample to overwrite
   * @return false if a skip-tick fault fired (state still advances), true otherwise
   */
  public boolean fillAt(double sampleTs, RawOdometrySample dest) {
    final RawFaults f = m_faults;
    final double dt = Double.isNaN(m_lastT) ? 0.0 : sampleTs - m_lastT;
    m_lastT = sampleTs;
    final boolean tier2Tick = m_stampMode == StampMode.TICK_ONLY || (m_tick & 1L) == 0;
    m_tick++;

    m_path.fillAt(sampleTs, m_pose);
    m_path.accelAt(sampleTs, m_accel);
    final double th = m_pose.theta;
    final double c = Math.cos(th);
    final double s = Math.sin(th);
    // Chassis velocity and acceleration in the robot frame. The robot-frame acceleration of the
    // center is R(-th) * a_odom; the rotating-frame terms cancel for a point at the origin.
    final double vxr = c * m_pose.vx + s * m_pose.vy;
    final double vyr = -s * m_pose.vx + c * m_pose.vy;
    final double omega = m_pose.omega;

    final int stuckMask = f.stuckDriveMask;
    final int nanCurrentMask = f.nanCurrentMask;
    final int resets = f.resetRequests;
    final int resetModule = f.resetModule;
    final boolean resetNow = resets != m_resetsSeen;
    m_resetsSeen = resets;
    final int backward = f.backwardRequests;
    final boolean backwardNow = backward != m_backwardSeen;
    m_backwardSeen = backward;

    final double prevDriveTs0 = m_driveTs[0];
    long status = 0;
    boolean anyStuck = false;
    for (int i = 0; i < kModules; i++) {
      double vmx = vxr - omega * kModY[i];
      double vmy = vyr + omega * kModX[i];
      double speed = Math.hypot(vmx, vmy);
      double wheelVel = speed / kWheelRadius;
      // Integrate the true wheel angle regardless of faults, so a stuck signal resumes in place.
      m_drivePos[i] += wheelVel * dt;
      if (speed > kHoldSteerBelowMps || Double.isNaN(m_lastSteer[i])) {
        m_lastSteer[i] = Math.atan2(vmy, vmx);
      }
      double wheelAccel = dt > 0 ? (wheelVel - m_lastWheelSpeed[i]) / dt : 0.0;
      m_lastWheelSpeed[i] = wheelVel;
      if (tier2Tick) {
        m_current[i] = kFrictionAmps + kAmpsPerRadPerSec2 * wheelAccel;
      }

      long driveBit = VisionLinkProtocol.rawStatusDriveOk(i);
      long steerBit = VisionLinkProtocol.rawStatusSteerOk(i);
      boolean driveOk = (f.clearDriveMask & (1 << i)) == 0;
      boolean steerOk = (f.clearSteerMask & (1 << i)) == 0;

      if (resetNow && resetModule == i) {
        // The encoder's source reset: the reported position jumps back to 0 and the drive bit
        // clears for this tick, so the consumer re-anchors instead of seeing a huge slip.
        m_driveOffset[i] = -m_drivePos[i];
        driveOk = false;
      }

      if ((stuckMask & (1 << i)) != 0) {
        // Frozen: value and stamp repeat; the sample keeps last tick's drive fields.
        anyStuck = true;
      } else {
        dest.drivePos[i] = m_drivePos[i] + m_driveOffset[i];
        dest.driveVel[i] = wheelVel;
        dest.driveCurrent[i] = (nanCurrentMask & (1 << i)) != 0 ? Double.NaN : m_current[i];
        m_driveTs[i] = sampleTs;
        dest.driveTs[i] = sampleTs;
      }
      dest.steer[i] = m_lastSteer[i];
      m_steerTs[i] = sampleTs;
      dest.steerTs[i] = sampleTs;

      if (driveOk) {
        status |= driveBit;
      }
      if (steerOk) {
        status |= steerBit;
      }
    }

    if (backwardNow && !Double.isNaN(prevDriveTs0)) {
      // INVARIANT-BREAKING test fault: module 0's drive stamp lands 5 ms before the previous
      // tick's stamp, i.e. it goes backwards, for one tick.
      dest.driveTs[0] = prevDriveTs0 - 0.005;
    }

    // Pigeon.
    if (tier2Tick) {
      m_gyroX = 0.0;
      m_gyroY = 0.0;
      double axr = c * m_accel[0] + s * m_accel[1];
      double ayr = -s * m_accel[0] + c * m_accel[1];
      m_accelX = f.accelRail ? kAccelRail : axr;
      m_accelY = ayr;
      m_accelZ = kGravity;
      m_accelTs = sampleTs;
      double heading = m_path.headingUnwrappedAt(sampleTs);
      m_accumZ = heading;
      m_yaw = heading;
      m_yawTs = sampleTs;
    }
    dest.gyroX = m_gyroX;
    dest.gyroY = m_gyroY;
    dest.gyroZ = omega;
    dest.gyroTs = sampleTs;
    dest.accelX = m_accelX;
    dest.accelY = m_accelY;
    dest.accelZ = m_accelZ;
    dest.accelTs = m_accelTs;
    dest.accumZ = m_accumZ;
    dest.yaw = m_yaw;
    dest.yawTs = m_yawTs;
    if (!f.clearImuBits) {
      status |=
          VisionLinkProtocol.RAW_STATUS_GYRO_OK
              | VisionLinkProtocol.RAW_STATUS_ACCEL_OK
              | VisionLinkProtocol.RAW_STATUS_YAW_OK;
    }
    // SystemCore IMU block: left NaN, bit 19 clear.

    int forced = f.forceEnabled;
    boolean enabled = forced < 0 ? m_robotEnabled : forced > 0;
    if (enabled) {
      status |= VisionLinkProtocol.RAW_STATUS_ENABLED;
    }

    dest.sampleTs = sampleTs;
    dest.status = status;
    if (anyStuck) {
      m_staleTicks++;
    }

    double skipP = f.skipProbability;
    return !(skipP > 0 && nextUnit() < skipP);
  }

  /** Returns a uniform double in [0, 1) from a xorshift64 generator. Allocation-free. */
  private double nextUnit() {
    long x = m_rng;
    x ^= x << 13;
    x ^= x >>> 7;
    x ^= x << 17;
    m_rng = x;
    return (x >>> 11) * 0x1.0p-53;
  }

  /**
   * Fault-injection settings for {@link SyntheticRawOdometrySource}. Written by the main thread
   * (e.g. from NetworkTables), read by the odometry thread; all fields volatile, nothing
   * allocates. Everything defaults to off.
   *
   * <p>One-shot faults use a request counter that only the main thread increments, so the two
   * threads never write the same field.
   */
  public static final class RawFaults {
    /** Probability of skipping a tick (fill returns false; no sequence number is used up). */
    public volatile double skipProbability;

    /** Bit i set: module i's drive status bit is cleared (values keep flowing). */
    public volatile int clearDriveMask;

    /** Bit i set: module i's steer status bit is cleared (values keep flowing). */
    public volatile int clearSteerMask;

    /** Bit i set: module i's drive_current is NaN. */
    public volatile int nanCurrentMask;

    /** Bit i set: module i's drive value and stamp freeze (a stuck signal). */
    public volatile int stuckDriveMask;

    /** True: accel_x reads the +2 g rail. */
    public volatile boolean accelRail;

    /** True: the gyro, accel and yaw status bits are cleared. */
    public volatile boolean clearImuBits;

    /** -1 follow {@link #setRobotEnabled}; 0 force disabled; 1 force enabled. */
    public volatile int forceEnabled = -1;

    volatile int resetModule = -1;
    volatile int resetRequests;
    volatile int backwardRequests;

    /**
     * Requests one encoder reset on {@code module}: its drive_pos jumps to 0 and its drive bit
     * clears for that tick. Main thread only.
     *
     * @param module module index, 0 through 3
     */
    public void requestEncoderReset(int module) {
      resetModule = module;
      resetRequests = resetRequests + 1;
    }

    /**
     * Requests one tick where module 0's drive_ts steps backwards. This deliberately breaks the
     * consumer's stamp invariant, to exercise its chain-break path. Main thread only.
     */
    public void requestBackwardStamp() {
      backwardRequests = backwardRequests + 1;
    }
  }
}
