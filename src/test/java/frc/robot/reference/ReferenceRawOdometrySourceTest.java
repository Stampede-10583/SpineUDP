package frc.robot.reference;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.lib.SpineUDP.SpineUDP.RawOdometrySample;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;
import frc.robot.reference.ReferenceRawOdometrySource.StampMode;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * The reference sampler against fake vendor seams. Each fake holds its value like a cached CAN
 * frame that only changes every {@code period} ticks, which is how a real getter behaves when the
 * frame rate is below the 200 Hz tick.
 */
class ReferenceRawOdometrySourceTest {
  private static final int N = 4;
  private static final double DT = 0.005;
  private static final long ALL_GOOD =
      0xFL
          | (0xFL << 8)
          | VisionLinkProtocol.RAW_STATUS_GYRO_OK
          | VisionLinkProtocol.RAW_STATUS_ACCEL_OK
          | VisionLinkProtocol.RAW_STATUS_YAW_OK;

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  /** A cached frame that updates every {@code period} refreshes. */
  static class Frame {
    final int period;
    int refreshes;
    int frames;
    boolean fresh;
    boolean ok = true;
    boolean reportsFresh = true;
    boolean dead; // the device stopped sending: no new frames, the getter repeats its last value

    Frame(int period) {
      this.period = period;
    }

    public void refresh() {
      fresh = !dead && refreshes % period == 0;
      if (fresh) {
        frames++;
      }
      refreshes++;
    }

    public boolean fresh() {
      return reportsFresh ? fresh : false;
    }
  }

  static final class FakeDrive extends Frame implements DriveSignals {
    final int module;
    double jump;
    boolean resetNext;
    boolean resetNow;
    double rate1 = Double.NaN;
    double rate2 = Double.NaN;

    FakeDrive(int module, int period) {
      super(period);
      this.module = module;
    }

    @Override
    public void refresh() {
      super.refresh();
      resetNow = fresh && resetNext;
      if (resetNow) {
        resetNext = false;
      }
    }

    @Override
    public double positionRad() {
      return ok ? 0.5 * frames + module + jump : 0.0;
    }

    @Override
    public double velocityRadPerSec() {
      return ok ? 10.0 + module : 0.0;
    }

    @Override
    public double torqueCurrentAmps() {
      return ok ? 1.5 : 0.0;
    }

    @Override
    public boolean ok() {
      return ok;
    }

    @Override
    public boolean resetOccurred() {
      return resetNow;
    }

    @Override
    public boolean fresh() {
      return super.fresh();
    }

    @Override
    public void applyUpdateRates(double tier1Hz, double tier2Hz) {
      rate1 = tier1Hz;
      rate2 = tier2Hz;
    }
  }

  static final class FakeSteer extends Frame implements SteerSignals {
    double angle = 0.25;
    double rate1 = Double.NaN;

    FakeSteer(int period) {
      super(period);
    }

    @Override
    public double angleRad() {
      return angle;
    }

    @Override
    public boolean ok() {
      return ok;
    }

    @Override
    public boolean fresh() {
      return super.fresh();
    }

    @Override
    public void applyUpdateRates(double tier1Hz, double tier2Hz) {
      rate1 = tier1Hz;
    }
  }

  static final class FakeImu implements ImuSignals {
    final Frame gyro;
    final Frame accel;
    final Frame yaw;
    double rate1 = Double.NaN;
    double rate2 = Double.NaN;
    boolean yawResetNext;
    boolean yawReset;

    FakeImu(int gyroPeriod, int accelPeriod, int yawPeriod) {
      gyro = new Frame(gyroPeriod);
      accel = new Frame(accelPeriod);
      yaw = new Frame(yawPeriod);
    }

    @Override
    public void refresh() {
      gyro.refresh();
      accel.refresh();
      yaw.refresh();
      yawReset = yawResetNext;
      yawResetNext = false;
    }

    @Override
    public boolean yawResetOccurred() {
      return yawReset;
    }

    @Override
    public double gyroX() {
      return 0.01;
    }

    @Override
    public double gyroY() {
      return -0.02;
    }

    @Override
    public double gyroZ() {
      return 0.001 * gyro.frames;
    }

    @Override
    public boolean gyroOk() {
      return gyro.ok;
    }

    @Override
    public double accelX() {
      return 0.1;
    }

    @Override
    public double accelY() {
      return 0.2;
    }

    @Override
    public double accelZ() {
      return 9.80665;
    }

    @Override
    public boolean accelOk() {
      return accel.ok;
    }

    @Override
    public double accumZRad() {
      return 0.002 * yaw.frames;
    }

    @Override
    public double yawRad() {
      return 0.002 * yaw.frames;
    }

    @Override
    public boolean yawOk() {
      return yaw.ok;
    }

    @Override
    public boolean gyroFresh() {
      return gyro.fresh();
    }

    @Override
    public boolean accelFresh() {
      return accel.fresh();
    }

    @Override
    public boolean yawFresh() {
      return yaw.fresh();
    }

    @Override
    public void applyUpdateRates(double tier1Hz, double tier2Hz) {
      rate1 = tier1Hz;
      rate2 = tier2Hz;
    }
  }

  /** A robot whose Tier 1 frames come every {@code t1} ticks and Tier 2 every {@code t2}. */
  static final class Rig {
    final FakeDrive[] drives = new FakeDrive[N];
    final FakeSteer[] steers = new FakeSteer[N];
    final FakeImu imu;

    Rig(int t1, int t2) {
      for (int i = 0; i < N; i++) {
        drives[i] = new FakeDrive(i, t1);
        steers[i] = new FakeSteer(t1);
      }
      imu = new FakeImu(t1, t2, t2);
    }

    ReferenceRawOdometrySource source(StampMode mode, double jump) {
      return new ReferenceRawOdometrySource(drives, steers, imu, mode, jump);
    }

    ReferenceRawOdometrySource source() {
      return new ReferenceRawOdometrySource(drives, steers, imu);
    }
  }

  private static double[] stamps(RawOdometrySample s) {
    double[] out = new double[2 * N + 3];
    for (int i = 0; i < N; i++) {
      out[2 * i] = s.driveTs[i];
      out[2 * i + 1] = s.steerTs[i];
    }
    out[2 * N] = s.gyroTs;
    out[2 * N + 1] = s.accelTs;
    out[2 * N + 2] = s.yawTs;
    return out;
  }

  /** D2: tick-only puts sample_ts in every _ts, bit for bit, even when no frame is new. */
  @Test
  void tickOnlyStampsEverySignalWithSampleTs() {
    Rig rig = new Rig(4, 10);
    for (FakeDrive d : rig.drives) {
      d.reportsFresh = false;
    }
    ReferenceRawOdometrySource src = rig.source();
    assertSame(StampMode.TICK_ONLY, src.getStampMode());
    RawOdometrySample s = new RawOdometrySample(N);
    double t0 = 1000.0;
    for (int k = 0; k < 200; k++) {
      double t = t0 + k * DT;
      assertTrue(src.fillAt(t, s));
      assertEquals(Double.doubleToRawLongBits(t), Double.doubleToRawLongBits(s.sampleTs));
      for (double ts : stamps(s)) {
        assertEquals(Double.doubleToRawLongBits(t), Double.doubleToRawLongBits(ts));
      }
    }
  }

  /**
   * First-sight stamping, with Tier 1 frames at 200, 100 and 50 Hz against the 200 Hz tick: each
   * stamp is the tick where its frame first appeared, and TavSLAM's invariants hold (_ts at most
   * sample_ts, each _ts non-decreasing).
   */
  @Test
  void firstSightStampsTheTickWhereEachFrameAppeared() {
    for (int t1 : new int[] {1, 2, 4}) {
      Rig rig = new Rig(t1, 2 * t1);
      ReferenceRawOdometrySource src = rig.source(StampMode.FIRST_SIGHT, Double.POSITIVE_INFINITY);
      RawOdometrySample s = new RawOdometrySample(N);
      double t0 = 500.0;
      double[] prev = null;
      double lastDriveFrameTick = Double.NaN;
      for (int k = 0; k < 400; k++) {
        double t = t0 + k * DT;
        src.fillAt(t, s);
        double[] ts = stamps(s);
        for (int j = 0; j < ts.length; j++) {
          assertTrue(ts[j] <= s.sampleTs, "stamp after sample_ts");
          if (prev != null) {
            assertTrue(ts[j] >= prev[j], "stamp went backwards");
          }
        }
        prev = ts;
        if (k % t1 == 0) {
          lastDriveFrameTick = t;
        }
        assertEquals(lastDriveFrameTick, s.driveTs[0], "t1=" + t1 + " k=" + k);
        assertEquals(t0 + (k - k % (2 * t1)) * DT, s.accelTs, "t1=" + t1 + " k=" + k);
      }
    }
  }

  /** A tick where no group reports a new frame counts as stale; the default fresh() never does. */
  @Test
  void staleTicksCountTicksWithNoNewFrame() {
    Rig rig = new Rig(4, 4);
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    for (int k = 0; k < 400; k++) {
      src.fillAt(10.0 + k * DT, s);
    }
    assertEquals(300, src.getStaleTickCount());
  }

  /**
   * Before a signal's first OK status its value is NaN (a getter's 0.0 is not a value). After that
   * the latest value is sent verbatim even while the status is bad, with the bit clear.
   */
  @Test
  void valuesAreNanUntilTheFirstOkStatusThenAlwaysSent() {
    Rig rig = new Rig(1, 1);
    rig.drives[2].ok = false;
    rig.steers[3].ok = false;
    rig.imu.accel.ok = false;
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    src.fillAt(1.0, s);
    assertTrue(Double.isNaN(s.drivePos[2]));
    assertTrue(Double.isNaN(s.driveVel[2]));
    assertTrue(Double.isNaN(s.driveCurrent[2]));
    assertTrue(Double.isNaN(s.steer[3]));
    assertTrue(Double.isNaN(s.accelX) && Double.isNaN(s.accelY) && Double.isNaN(s.accelZ));
    assertFalse(Double.isNaN(s.drivePos[1]));
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusDriveOk(2));
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusSteerOk(3));
    assertEquals(0L, s.status & VisionLinkProtocol.RAW_STATUS_ACCEL_OK);

    rig.drives[2].ok = true;
    rig.steers[3].ok = true;
    rig.imu.accel.ok = true;
    src.fillAt(1.005, s);
    assertEquals(ALL_GOOD, s.status);

    // Bad status after a value existed: value still sent, bit clear.
    rig.drives[2].ok = false;
    src.fillAt(1.010, s);
    assertFalse(Double.isNaN(s.drivePos[2]));
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusDriveOk(2));
  }

  /** A vendor-reported reset clears that module's drive bit for exactly one tick. */
  @Test
  void resetClearsTheDriveBitForExactlyOneTick() {
    Rig rig = new Rig(1, 1);
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    double t = 2.0;
    for (int k = 0; k < 10; k++) {
      src.fillAt(t += DT, s);
      assertEquals(ALL_GOOD, s.status);
    }
    rig.drives[1].resetNext = true;
    rig.drives[1].jump = -50.0;
    src.fillAt(t += DT, s);
    assertEquals(ALL_GOOD & ~VisionLinkProtocol.rawStatusDriveOk(1), s.status);
    src.fillAt(t += DT, s);
    assertEquals(ALL_GOOD, s.status);
    assertEquals(1, src.getResetTickCount());
  }

  /** A heading reset clears the yaw bit (yaw and accum_z) for exactly one tick; values still sent. */
  @Test
  void headingResetClearsTheYawBitForExactlyOneTick() {
    Rig rig = new Rig(1, 1);
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    double t = 4.0;
    for (int k = 0; k < 10; k++) {
      src.fillAt(t += DT, s);
      assertEquals(ALL_GOOD, s.status);
    }
    rig.imu.yawResetNext = true;
    src.fillAt(t += DT, s);
    assertEquals(ALL_GOOD & ~VisionLinkProtocol.RAW_STATUS_YAW_OK, s.status);
    assertFalse(Double.isNaN(s.yaw));
    assertFalse(Double.isNaN(s.accumZ));
    src.fillAt(t += DT, s);
    assertEquals(ALL_GOOD, s.status);
    assertEquals(1, src.getYawResetTickCount());
    assertEquals(0, src.getResetTickCount());
  }

  /**
   * Stale limits: off by default; when on, a group whose frames stop has its bit cleared from the
   * limit-th tick without a fresh frame, keeps sending its last value, and recovers on the next
   * frame. Signals at their normal frame rate never trip it.
   */
  @Test
  void staleLimitClearsTheBitOfAGroupWhoseFramesStop() {
    Rig rig = new Rig(1, 2);
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    double t = 5.0;
    rig.imu.gyro.dead = true;
    for (int k = 0; k < 20; k++) {
      src.fillAt(t += DT, s); // off by default: never cleared
    }
    assertEquals(ALL_GOOD, s.status);
    assertEquals(0, src.getStaleClearCount());

    rig = new Rig(1, 2);
    src = rig.source();
    src.setStaleTickLimits(3, 5);
    for (int k = 0; k < 40; k++) {
      src.fillAt(t += DT, s);
      assertEquals(ALL_GOOD, s.status, "normal rates must not trip the limit, tick " + k);
    }
    rig.imu.gyro.dead = true;
    rig.steers[2].dead = true;
    double lastGz = s.gyroZ;
    for (int k = 1; k <= 6; k++) {
      src.fillAt(t += DT, s);
      long expect =
          k < 3
              ? ALL_GOOD
              : ALL_GOOD
                  & ~VisionLinkProtocol.RAW_STATUS_GYRO_OK
                  & ~VisionLinkProtocol.rawStatusSteerOk(2);
      assertEquals(expect, s.status, "stale tick " + k);
      assertEquals(lastGz, s.gyroZ, 0.0); // the held value is still sent
    }
    assertEquals(8, src.getStaleClearCount());
    rig.imu.gyro.dead = false;
    rig.steers[2].dead = false;
    src.fillAt(t += DT, s);
    assertEquals(ALL_GOOD, s.status);
  }

  /** The jump check is off by default; when on, a jump clears the bit for one tick. */
  @Test
  void jumpCheckIsOffByDefaultAndClearsOneTickWhenOn() {
    for (boolean on : new boolean[] {false, true}) {
      Rig rig = new Rig(1, 1);
      ReferenceRawOdometrySource src =
          on ? rig.source(StampMode.TICK_ONLY, 5.0) : rig.source();
      RawOdometrySample s = new RawOdometrySample(N);
      double t = 3.0;
      for (int k = 0; k < 5; k++) {
        src.fillAt(t += DT, s);
      }
      rig.drives[0].jump = 100.0; // no vendor reset flag
      src.fillAt(t += DT, s);
      long expect = on ? ALL_GOOD & ~VisionLinkProtocol.rawStatusDriveOk(0) : ALL_GOOD;
      assertEquals(expect, s.status, "jump check on=" + on);
      src.fillAt(t += DT, s);
      assertEquals(ALL_GOOD, s.status);
    }
  }

  @Test
  void steerIsWrappedToMinusPiExclusivePiInclusive() {
    assertEquals(Math.PI, ReferenceRawOdometrySource.wrapToPi(Math.PI));
    assertEquals(Math.PI, ReferenceRawOdometrySource.wrapToPi(-Math.PI));
    assertEquals(Math.PI, ReferenceRawOdometrySource.wrapToPi(3 * Math.PI), 1e-12);
    assertEquals(Math.PI, ReferenceRawOdometrySource.wrapToPi(-3 * Math.PI), 1e-12);
    assertEquals(0.1, ReferenceRawOdometrySource.wrapToPi(0.1 + 2 * Math.PI), 1e-12);
    assertEquals(-0.1, ReferenceRawOdometrySource.wrapToPi(-0.1 - 4 * Math.PI), 1e-12);
    assertEquals(0.0, ReferenceRawOdometrySource.wrapToPi(0.0));
    assertTrue(Double.isNaN(ReferenceRawOdometrySource.wrapToPi(Double.NaN)));

    Rig rig = new Rig(1, 1);
    rig.steers[0].angle = 7.0;
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    src.fillAt(4.0, s);
    assertEquals(7.0 - 2 * Math.PI, s.steer[0], 1e-12);
  }

  /** Enabled is bit 20, the SystemCore IMU block is NaN with bit 19 clear, bits 21-63 stay zero. */
  @Test
  void statusBitsAndSystemCoreBlock() {
    Rig rig = new Rig(1, 1);
    ReferenceRawOdometrySource src = rig.source();
    RawOdometrySample s = new RawOdometrySample(N);
    src.fillAt(5.0, s);
    assertEquals(ALL_GOOD, s.status);
    src.setRobotEnabled(true);
    src.fillAt(5.005, s);
    assertEquals(ALL_GOOD | VisionLinkProtocol.RAW_STATUS_ENABLED, s.status);
    assertEquals(s.status, src.getLastStatus());
    assertEquals(0L, s.status & VisionLinkProtocol.RAW_STATUS_RESERVED_MASK);
    assertEquals(0L, s.status & VisionLinkProtocol.RAW_STATUS_SCIMU_OK);
    for (double v : new double[] {s.scGx, s.scGy, s.scGz, s.scAx, s.scAy, s.scAz, s.scTs}) {
      assertTrue(Double.isNaN(v));
    }
    assertEquals(9.80665, s.accelZ);
    assertEquals(11.0, s.driveVel[1]);
  }

  @Test
  void applyUpdateRatesPassesTheTiers() {
    Rig rig = new Rig(1, 1);
    rig.source().applyUpdateRates();
    for (int i = 0; i < N; i++) {
      assertEquals(CanRates.kTier1Hz, rig.drives[i].rate1);
      assertEquals(CanRates.kTier2Hz, rig.drives[i].rate2);
      assertEquals(CanRates.kTier1Hz, rig.steers[i].rate1);
    }
    assertEquals(CanRates.kTier1Hz, rig.imu.rate1);
    assertEquals(CanRates.kTier2Hz, rig.imu.rate2);
  }

  @Test
  void constructorRejectsMismatchedSeams() {
    Rig rig = new Rig(1, 1);
    assertThrows(
        IllegalArgumentException.class,
        () -> new ReferenceRawOdometrySource(rig.drives, new SteerSignals[3], rig.imu));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ReferenceRawOdometrySource(rig.drives, rig.steers, null));
    assertThrows(
        IllegalArgumentException.class,
        () -> rig.source(StampMode.TICK_ONLY, 0.0));
    assertThrows(IllegalArgumentException.class, () -> rig.source().fillAt(1.0, new RawOdometrySample(3)));
  }

  /** The odometry thread calls fill every 5 ms; it must allocate nothing once warm. */
  @Test
  void fillDoesNotAllocate() {
    com.sun.management.ThreadMXBean mx =
        (com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean();
    mx.setThreadAllocatedMemoryEnabled(true);
    for (StampMode mode : StampMode.values()) {
      Rig rig = new Rig(2, 4);
      ReferenceRawOdometrySource src = rig.source(mode, 5.0);
      src.setRobotEnabled(true);
      RawOdometrySample s = new RawOdometrySample(N);
      for (int k = 0; k < 200_000; k++) {
        src.fill(s);
      }
      long tid = Thread.currentThread().getId();
      long before = mx.getThreadAllocatedBytes(tid);
      for (int k = 0; k < 100_000; k++) {
        src.fill(s);
      }
      long delta = mx.getThreadAllocatedBytes(tid) - before;
      assertEquals(0L, delta, mode + ": fill allocated " + delta + " B over 100k ticks");
      assertTrue(s.sampleTs <= SpineClock.now());
    }
  }
}
