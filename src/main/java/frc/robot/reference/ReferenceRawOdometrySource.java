// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.reference;

import frc.lib.SpineUDP.SpineUDP.RawOdometrySample;
import frc.lib.SpineUDP.SpineUDP.RawOdometrySource;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;

/**
 * Reference production Stream 4 sampler: composes per-module {@link DriveSignals} and {@link
 * SteerSignals} plus one {@link ImuSignals} into a {@link RawOdometrySample} every tick.
 *
 * <p><b>Vendor-neutral.</b> It has no vendor imports, so it compiles without vendordeps (D7). The
 * vendor adapters that implement the seams around YAGSL device handles are in {@code
 * docs/reference/}, not compiled. Copy this class, the seams and {@link CanRates} into the robot
 * project; it isn't wired into the bench.
 *
 * <p><b>Reading model.</b> A vendor getter returns the newest CAN frame cached in memory. So at
 * startup, after YAGSL has configured the devices, the main thread calls {@link
 * #applyUpdateRates()} to raise the frame rates ({@link CanRates}). From then on the odometry
 * thread calls {@link #fill} at 200 Hz; each tick refreshes every seam individually, never waits
 * for a frame, then reads {@link SpineClock} once as {@code sample_ts}. Reading the clock after
 * the refreshes means every value was captured before {@code sample_ts}.
 *
 * <p><b>What it owns:</b>
 *
 * <ul>
 *   <li><b>Stamps</b>, by a {@link StampMode} fixed at construction. {@link StampMode#TICK_ONLY}
 *       (the default and the current contract, D2) sets every {@code _ts} to {@code sample_ts}.
 *   <li><b>Status bits</b> from each seam's status code; bit 19 (SystemCore IMU) clear; bit 20 from
 *       {@link #setRobotEnabled}; bits 21-63 zero.
 *   <li><b>NaN until the first value.</b> A vendor getter returns some number (often 0.0) before
 *       its first frame, so "no value has ever existed" can't be read from the value. Each signal
 *       group stays NaN until the first tick its status is OK; after that the latest value is sent
 *       verbatim, even while its bit is 0.
 *   <li><b>Encoder resets:</b> a module's drive bit is cleared for the one tick where {@link
 *       DriveSignals#resetOccurred()} is true. An optional jump check can also clear it; it is off
 *       by default, because a false positive makes the consumer re-anchor and lose real motion.
 *   <li><b>Stale signals</b> (optional, {@link #setStaleTickLimits}): a group's bit is cleared
 *       while its seam has reported no fresh frame for the limit. Off by default; only seams with
 *       a real {@code fresh()} can go stale.
 *   <li><b>Heading resets:</b> the yaw bit (bit 18, which covers {@code yaw} and {@code accum_z})
 *       is cleared for the one tick where {@link ImuSignals#yawResetOccurred()} is true.
 *   <li><b>Steer wrapping</b> to (-pi, pi].
 *   <li>The SystemCore IMU block: all NaN (not implemented).
 * </ul>
 *
 * <p>Allocation-free per tick; the enabled flag is a volatile written by the main thread, so the
 * odometry thread never calls {@code DriverStation}.
 */
public final class ReferenceRawOdometrySource implements RawOdometrySource {
  /** How each {@code _ts} is set. Fixed at construction; there is no runtime switch. */
  public enum StampMode {
    /** Every {@code _ts} equals {@code sample_ts}. The wire contract today (D2). */
    TICK_ONLY,
    /**
     * OPEN, Aiden's decision: each group's {@code _ts} is the {@code sample_ts} of the tick where
     * its signal's current frame first appeared, so a held value keeps its old stamp. Stamps stay
     * SpineClock time. Needs adapters whose {@code fresh()} is real; with the default {@code
     * fresh()} it behaves like {@link #TICK_ONLY}.
     */
    FIRST_SIGHT
  }

  private static final double kTwoPi = 2.0 * Math.PI;

  private final DriveSignals[] m_drives;
  private final SteerSignals[] m_steers;
  private final ImuSignals m_imu;
  private final StampMode m_mode;
  private final double m_resetJumpRad;
  private final int m_n;

  private volatile boolean m_enabled;
  private volatile long m_lastStatus;

  // Odometry-thread state.
  private final boolean[] m_driveSeen;
  private final boolean[] m_steerSeen;
  private final double[] m_driveTs;
  private final double[] m_steerTs;
  private final double[] m_lastDrivePos;
  private boolean m_gyroSeen;
  private boolean m_accelSeen;
  private boolean m_yawSeen;
  private double m_gyroTs = Double.NaN;
  private double m_accelTs = Double.NaN;
  private double m_yawTs = Double.NaN;

  private long m_staleTicks;
  private long m_resetTicks;
  private volatile long m_yawResetTicks;
  private volatile long m_staleClears;
  // Stale limits, in ticks without a fresh frame; 0 = off. Set before start, read on the tick.
  private int m_tier1StaleTicks;
  private int m_tier2StaleTicks;
  private final int[] m_driveSince;
  private final int[] m_steerSince;
  private int m_gyroSince;
  private int m_accelSince;
  private int m_yawSince;

  /**
   * Creates a tick-only sampler with the jump check off.
   *
   * @param drives drive seams, in YAGSL module-file order
   * @param steers steer seams, same order
   * @param imu the Pigeon 2 seam
   */
  public ReferenceRawOdometrySource(
      DriveSignals[] drives, SteerSignals[] steers, ImuSignals imu) {
    this(drives, steers, imu, StampMode.TICK_ONLY, Double.POSITIVE_INFINITY);
  }

  /**
   * Creates a sampler.
   *
   * @param drives drive seams, in YAGSL module-file order
   * @param steers steer seams, same order
   * @param imu the Pigeon 2 seam
   * @param mode how stamps are set; {@link StampMode#TICK_ONLY} unless Aiden decides otherwise
   * @param resetJumpRad clear a drive bit when {@code drive_pos} moves more than this between two
   *     ticks, in wheel radians; {@code Double.POSITIVE_INFINITY} turns the check off. If used,
   *     size it from the top wheel speed times the slowest frame period, not the 5 ms tick, since a
   *     held frame catches up in one step
   */
  public ReferenceRawOdometrySource(
      DriveSignals[] drives,
      SteerSignals[] steers,
      ImuSignals imu,
      StampMode mode,
      double resetJumpRad) {
    if (drives.length != steers.length
        || drives.length < 1
        || drives.length > VisionLinkProtocol.RAW_MAX_MODULES) {
      throw new IllegalArgumentException(
          "need 1.." + VisionLinkProtocol.RAW_MAX_MODULES + " drive and steer seams, equal counts");
    }
    if (imu == null || mode == null || !(resetJumpRad > 0.0)) {
      throw new IllegalArgumentException("imu and mode are required; resetJumpRad must be > 0");
    }
    m_drives = drives.clone();
    m_steers = steers.clone();
    m_imu = imu;
    m_mode = mode;
    m_resetJumpRad = resetJumpRad;
    m_n = drives.length;
    m_driveSeen = new boolean[m_n];
    m_steerSeen = new boolean[m_n];
    m_driveTs = new double[m_n];
    m_steerTs = new double[m_n];
    m_lastDrivePos = new double[m_n];
    m_driveSince = new int[m_n];
    m_steerSince = new int[m_n];
    java.util.Arrays.fill(m_driveTs, Double.NaN);
    java.util.Arrays.fill(m_steerTs, Double.NaN);
    java.util.Arrays.fill(m_lastDrivePos, Double.NaN);
  }

  /**
   * Sets every seam's vendor update rates to the {@link CanRates} tiers. Main thread, once, after
   * YAGSL has configured the devices and before {@code OdometrySender.start}.
   */
  public void applyUpdateRates() {
    applyUpdateRates(CanRates.kTier1Hz, CanRates.kTier2Hz);
  }

  /**
   * Same as {@link #applyUpdateRates()} with explicit rates, for stepping bus load up (for example
   * Tier 2 at {@link CanRates#kTier2FallbackHz}). Main thread, once, at startup.
   *
   * @param tier1Hz Tier 1 rate, Hz
   * @param tier2Hz Tier 2 rate, Hz
   */
  public void applyUpdateRates(double tier1Hz, double tier2Hz) {
    for (int i = 0; i < m_n; i++) {
      m_drives[i].applyUpdateRates(tier1Hz, tier2Hz);
      m_steers[i].applyUpdateRates(tier1Hz, tier2Hz);
    }
    m_imu.applyUpdateRates(tier1Hz, tier2Hz);
  }

  /**
   * Sets the robot-enabled status bit. Call from the main loop with {@code
   * DriverStation.isEnabled()}.
   *
   * @param enabled whether the robot is enabled
   */
  public void setRobotEnabled(boolean enabled) {
    m_enabled = enabled;
  }

  /** @return the stamp mode this sampler was built with */
  public StampMode getStampMode() {
    return m_mode;
  }

  /** {@inheritDoc} Refreshes every seam, then reads {@link SpineClock} once. Never skips. */
  @Override
  public boolean fill(RawOdometrySample dest) {
    refreshAll();
    assemble(SpineClock.now(), dest);
    return true;
  }

  /**
   * Same as {@link #fill} with a given {@code sample_ts}, for tests. Odometry thread.
   *
   * @param sampleTs the tick's {@link SpineClock} time
   * @param dest the sample to fill
   * @return always true
   */
  public boolean fillAt(double sampleTs, RawOdometrySample dest) {
    refreshAll();
    assemble(sampleTs, dest);
    return true;
  }

  /**
   * {@inheritDoc} Counts ticks where no signal group reported a new frame. Always 0 with
   * adapters that don't implement {@code fresh()}.
   */
  @Override
  public long getStaleTickCount() {
    return m_staleTicks;
  }

  /**
   * Returns the status word of the most recent tick, for telemetry from another thread (for
   * example to see which signals have never come up OK).
   *
   * @return the last Stream 4 status bitfield
   */
  public long getLastStatus() {
    return m_lastStatus;
  }

  /** @return ticks on which some module's drive bit was cleared for a reset or a jump */
  public long getResetTickCount() {
    return m_resetTicks;
  }

  /**
   * Clears a group's status bit once its seam has reported no fresh frame for this many ticks.
   * Tier 1 covers drive, steer and gyro; Tier 2 covers accel and yaw (with accum_z). 0 turns a
   * tier off (the default). Only seams with a real {@code fresh()} can go stale: the default {@code
   * fresh()} is always true, so REV seams, which have no new-frame indication, are never cleared by
   * this check. Call before the sender starts.
   *
   * @param tier1Ticks limit for drive, steer and gyro, or 0
   * @param tier2Ticks limit for accel and yaw, or 0
   */
  public void setStaleTickLimits(int tier1Ticks, int tier2Ticks) {
    if (tier1Ticks < 0 || tier2Ticks < 0) {
      throw new IllegalArgumentException("stale limits must be >= 0");
    }
    m_tier1StaleTicks = tier1Ticks;
    m_tier2StaleTicks = tier2Ticks;
  }

  /** @return group-ticks on which a bit was cleared because its signal was stale */
  public long getStaleClearCount() {
    return m_staleClears;
  }

  /** Ticks since the last fresh frame, saturating. */
  private static int since(int previous, boolean fresh) {
    return fresh ? 0 : (previous == Integer.MAX_VALUE ? previous : previous + 1);
  }

  /** True when the limit is on and the group has gone that many ticks without a fresh frame. */
  private static boolean stale(int since, int limit) {
    return limit > 0 && since >= limit;
  }

  /** @return ticks on which the yaw bit was cleared for a heading reset */
  public long getYawResetTickCount() {
    return m_yawResetTicks;
  }

  private void refreshAll() {
    for (int i = 0; i < m_n; i++) {
      m_drives[i].refresh();
      m_steers[i].refresh();
    }
    m_imu.refresh();
  }

  private double stamp(double previous, boolean fresh, boolean firstValue, double sampleTs) {
    if (m_mode == StampMode.TICK_ONLY || fresh || firstValue || Double.isNaN(previous)) {
      return sampleTs;
    }
    return previous;
  }

  private void assemble(double sampleTs, RawOdometrySample s) {
    if (s.moduleCount() != m_n) {
      throw new IllegalArgumentException("sample has the wrong module count");
    }
    long status = 0;
    boolean anyFresh = false;
    boolean anyReset = false;
    long staleClears = 0;
    s.sampleTs = sampleTs;

    for (int i = 0; i < m_n; i++) {
      // Drive: position owns the stamp; velocity and current share it.
      final DriveSignals d = m_drives[i];
      final boolean dOk = d.ok();
      final boolean dFirst = dOk && !m_driveSeen[i];
      if (dFirst) {
        m_driveSeen[i] = true;
      }
      if (m_driveSeen[i]) {
        final double pos = d.positionRad();
        final boolean jumped =
            !dFirst
                && !Double.isNaN(m_lastDrivePos[i])
                && Math.abs(pos - m_lastDrivePos[i]) > m_resetJumpRad;
        final boolean reset = d.resetOccurred() || jumped;
        final boolean fresh = d.fresh();
        anyFresh |= fresh;
        s.drivePos[i] = pos;
        s.driveVel[i] = d.velocityRadPerSec();
        s.driveCurrent[i] = d.torqueCurrentAmps();
        m_driveTs[i] = stamp(m_driveTs[i], fresh, dFirst, sampleTs);
        m_lastDrivePos[i] = pos;
        m_driveSince[i] = since(m_driveSince[i], fresh || dFirst);
        final boolean dStale = stale(m_driveSince[i], m_tier1StaleTicks);
        if (dOk && !reset && !dStale) {
          status |= VisionLinkProtocol.rawStatusDriveOk(i);
        }
        staleClears += dOk && dStale ? 1 : 0;
        anyReset |= reset;
      } else {
        s.drivePos[i] = Double.NaN;
        s.driveVel[i] = Double.NaN;
        s.driveCurrent[i] = Double.NaN;
      }
      s.driveTs[i] = m_mode == StampMode.TICK_ONLY ? sampleTs : m_driveTs[i];

      // Steer.
      final SteerSignals st = m_steers[i];
      final boolean sOk = st.ok();
      final boolean sFirst = sOk && !m_steerSeen[i];
      if (sFirst) {
        m_steerSeen[i] = true;
      }
      if (m_steerSeen[i]) {
        final boolean fresh = st.fresh();
        anyFresh |= fresh;
        s.steer[i] = wrapToPi(st.angleRad());
        m_steerTs[i] = stamp(m_steerTs[i], fresh, sFirst, sampleTs);
        m_steerSince[i] = since(m_steerSince[i], fresh || sFirst);
        final boolean sStale = stale(m_steerSince[i], m_tier1StaleTicks);
        staleClears += sOk && sStale ? 1 : 0;
        if (sOk && !sStale) {
          status |= VisionLinkProtocol.rawStatusSteerOk(i);
        }
      } else {
        s.steer[i] = Double.NaN;
      }
      s.steerTs[i] = m_mode == StampMode.TICK_ONLY ? sampleTs : m_steerTs[i];
    }

    // Pigeon: three groups, each with its own bit and stamp.
    final ImuSignals imu = m_imu;
    final boolean gOk = imu.gyroOk();
    final boolean gFirst = gOk && !m_gyroSeen;
    if (gFirst) {
      m_gyroSeen = true;
    }
    if (m_gyroSeen) {
      final boolean fresh = imu.gyroFresh();
      anyFresh |= fresh;
      s.gyroX = imu.gyroX();
      s.gyroY = imu.gyroY();
      s.gyroZ = imu.gyroZ();
      m_gyroTs = stamp(m_gyroTs, fresh, gFirst, sampleTs);
      m_gyroSince = since(m_gyroSince, fresh || gFirst);
      final boolean gStale = stale(m_gyroSince, m_tier1StaleTicks);
      staleClears += gOk && gStale ? 1 : 0;
      if (gOk && !gStale) {
        status |= VisionLinkProtocol.RAW_STATUS_GYRO_OK;
      }
    } else {
      s.gyroX = Double.NaN;
      s.gyroY = Double.NaN;
      s.gyroZ = Double.NaN;
    }
    s.gyroTs = m_mode == StampMode.TICK_ONLY ? sampleTs : m_gyroTs;

    final boolean aOk = imu.accelOk();
    final boolean aFirst = aOk && !m_accelSeen;
    if (aFirst) {
      m_accelSeen = true;
    }
    if (m_accelSeen) {
      final boolean fresh = imu.accelFresh();
      anyFresh |= fresh;
      s.accelX = imu.accelX();
      s.accelY = imu.accelY();
      s.accelZ = imu.accelZ();
      m_accelTs = stamp(m_accelTs, fresh, aFirst, sampleTs);
      m_accelSince = since(m_accelSince, fresh || aFirst);
      final boolean aStale = stale(m_accelSince, m_tier2StaleTicks);
      staleClears += aOk && aStale ? 1 : 0;
      if (aOk && !aStale) {
        status |= VisionLinkProtocol.RAW_STATUS_ACCEL_OK;
      }
    } else {
      s.accelX = Double.NaN;
      s.accelY = Double.NaN;
      s.accelZ = Double.NaN;
    }
    s.accelTs = m_mode == StampMode.TICK_ONLY ? sampleTs : m_accelTs;

    final boolean yOk = imu.yawOk();
    final boolean yFirst = yOk && !m_yawSeen;
    if (yFirst) {
      m_yawSeen = true;
    }
    if (m_yawSeen) {
      final boolean fresh = imu.yawFresh();
      anyFresh |= fresh;
      final boolean yReset = imu.yawResetOccurred();
      s.accumZ = imu.accumZRad();
      s.yaw = imu.yawRad();
      m_yawTs = stamp(m_yawTs, fresh, yFirst, sampleTs);
      if (yReset) {
        m_yawResetTicks++;
      }
      m_yawSince = since(m_yawSince, fresh || yFirst);
      final boolean yStale = stale(m_yawSince, m_tier2StaleTicks);
      staleClears += yOk && yStale ? 1 : 0;
      if (yOk && !yReset && !yStale) {
        status |= VisionLinkProtocol.RAW_STATUS_YAW_OK;
      }
    } else {
      s.accumZ = Double.NaN;
      s.yaw = Double.NaN;
    }
    s.yawTs = m_mode == StampMode.TICK_ONLY ? sampleTs : m_yawTs;

    // SystemCore IMU: not implemented; all NaN with bit 19 clear.
    s.scGx = Double.NaN;
    s.scGy = Double.NaN;
    s.scGz = Double.NaN;
    s.scAx = Double.NaN;
    s.scAy = Double.NaN;
    s.scAz = Double.NaN;
    s.scTs = Double.NaN;

    if (m_enabled) {
      status |= VisionLinkProtocol.RAW_STATUS_ENABLED;
    }
    s.status = status;
    m_lastStatus = status;

    if (!anyFresh) {
      m_staleTicks++;
    }
    if (anyReset) {
      m_resetTicks++;
    }
    if (staleClears != 0) {
      m_staleClears += staleClears;
    }
  }

  /**
   * Wraps an angle to (-pi, pi]. NaN and infinities give NaN.
   *
   * @param a angle, rad
   * @return the same angle in (-pi, pi]
   */
  static double wrapToPi(double a) {
    double r = a % kTwoPi;
    if (r <= -Math.PI) {
      r += kTwoPi;
    } else if (r > Math.PI) {
      r -= kTwoPi;
    }
    return r;
  }
}
