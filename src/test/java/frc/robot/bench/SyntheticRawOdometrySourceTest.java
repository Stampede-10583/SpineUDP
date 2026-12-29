package frc.robot.bench;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.lib.SpineUDP.SpineUDP.OdometrySample;
import frc.lib.SpineUDP.SpineUDP.RawOdometrySample;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;
import frc.robot.bench.SyntheticRawOdometrySource.RawFaults;
import frc.robot.bench.SyntheticRawOdometrySource.StampMode;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class SyntheticRawOdometrySourceTest {
  private static final int N = SyntheticRawOdometrySource.kModules;
  private static final double DT = 0.005;
  private static final long ALL_GOOD =
      0xFL | (0xFL << 8)
          | VisionLinkProtocol.RAW_STATUS_GYRO_OK
          | VisionLinkProtocol.RAW_STATUS_ACCEL_OK
          | VisionLinkProtocol.RAW_STATUS_YAW_OK;

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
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

  /**
   * The consumer's invariants (handover 2.4), in both stamp modes: sample_ts rises every tick,
   * every _ts is at most sample_ts, and no _ts ever goes backwards. Tick-only additionally sets
   * every _ts to sample_ts exactly.
   */
  @Test
  void stampInvariantsHoldInBothModes() {
    for (StampMode mode : StampMode.values()) {
      SyntheticOdometrySource path = new SyntheticOdometrySource();
      SyntheticRawOdometrySource src = new SyntheticRawOdometrySource(path, mode, new RawFaults(), 1);
      RawOdometrySample s = new RawOdometrySample(N);
      double t0 = SpineClock.now();
      double prevSample = Double.NEGATIVE_INFINITY;
      double[] prev = null;
      for (int k = 0; k < 5000; k++) {
        double t = t0 + k * DT;
        assertTrue(src.fillAt(t, s));
        assertEquals(t, s.sampleTs);
        assertTrue(s.sampleTs > prevSample);
        prevSample = s.sampleTs;
        double[] now = stamps(s);
        for (int j = 0; j < now.length; j++) {
          assertTrue(now[j] <= s.sampleTs, mode + " stamp " + j + " ahead of sample_ts");
          if (prev != null) {
            assertTrue(now[j] >= prev[j], mode + " stamp " + j + " went backwards at tick " + k);
          }
          if (mode == StampMode.TICK_ONLY) {
            assertEquals(s.sampleTs, now[j], "tick-only stamp " + j);
          }
        }
        prev = now;
        assertEquals(ALL_GOOD, s.status, "every bit good, enabled clear, reserved zero");
        assertEquals(0L, s.status & VisionLinkProtocol.RAW_STATUS_RESERVED_MASK);
        assertTrue(Double.isNaN(s.scTs) && Double.isNaN(s.scGx) && Double.isNaN(s.scAz));
      }
    }
  }

  /** Each module's wheel vector is the chassis velocity plus omega x r, and gyro_z is omega. */
  @Test
  void modulesAgreeWithStream1() {
    SyntheticOdometrySource path = new SyntheticOdometrySource();
    SyntheticRawOdometrySource src = new SyntheticRawOdometrySource(path);
    RawOdometrySample s = new RawOdometrySample(N);
    OdometrySample p = new OdometrySample();
    double t0 = SpineClock.now();
    double[] lastPos = new double[N];
    double[] lastVel = new double[N];
    for (int k = 0; k < 4000; k++) {
      double t = t0 + k * DT;
      src.fillAt(t, s);
      path.fillAt(t, p);
      double c = Math.cos(p.theta);
      double sn = Math.sin(p.theta);
      double vxr = c * p.vx + sn * p.vy;
      double vyr = -sn * p.vx + c * p.vy;
      assertEquals(p.omega, s.gyroZ, 1e-12);
      assertEquals(9.80665, s.accelZ, 0);
      for (int i = 0; i < N; i++) {
        double speed = s.driveVel[i] * SyntheticRawOdometrySource.kWheelRadius;
        double vmx = vxr - p.omega * SyntheticRawOdometrySource.kModY[i];
        double vmy = vyr + p.omega * SyntheticRawOdometrySource.kModX[i];
        assertEquals(vmx, speed * Math.cos(s.steer[i]), 1e-9, "module " + i + " vx at tick " + k);
        assertEquals(vmy, speed * Math.sin(s.steer[i]), 1e-9, "module " + i + " vy at tick " + k);
        assertTrue(s.steer[i] > -Math.PI && s.steer[i] <= Math.PI);
        if (k > 0) {
          // drive_pos is the integral of drive_vel (rectangle rule on this tick's velocity).
          assertEquals(s.driveVel[i] * DT, s.drivePos[i] - lastPos[i], 1e-9);
        }
        lastPos[i] = s.drivePos[i];
        lastVel[i] = s.driveVel[i];
      }
    }
  }

  /** Tiered stimulus: Tier 2 values change only every second tick, and their stamps hold with them. */
  @Test
  void tieredModeHoldsTier2ValuesAndStamps() {
    SyntheticRawOdometrySource src =
        new SyntheticRawOdometrySource(new SyntheticOdometrySource(), StampMode.TIERED, new RawFaults(), 1);
    RawOdometrySample s = new RawOdometrySample(N);
    double t0 = SpineClock.now() + 1.0; // the path is moving here, so values change every update
    src.fillAt(t0, s);
    double accelTs = s.accelTs;
    double accelY = s.accelY;
    double current = s.driveCurrent[0];
    src.fillAt(t0 + DT, s); // odd tick: Tier 2 held
    assertEquals(accelTs, s.accelTs);
    assertEquals(accelY, s.accelY);
    assertEquals(current, s.driveCurrent[0]);
    assertEquals(t0 + DT, s.driveTs[0], "drive_ts follows drive_pos at 200 Hz");
    assertEquals(t0 + DT, s.gyroTs, "gyro_ts follows gyro_z at 200 Hz");
    src.fillAt(t0 + 2 * DT, s); // even tick: Tier 2 updates
    assertEquals(t0 + 2 * DT, s.accelTs);
    assertEquals(t0 + 2 * DT, s.yawTs);
  }

  @Test
  void faultsProduceTheirDocumentedEffect() {
    RawFaults f = new RawFaults();
    SyntheticRawOdometrySource src = new SyntheticRawOdometrySource(new SyntheticOdometrySource(), StampMode.TICK_ONLY, f, 7);
    RawOdometrySample s = new RawOdometrySample(N);
    double t = SpineClock.now() + 2.0;
    src.fillAt(t, s);

    f.clearDriveMask = 0b0010;
    f.clearSteerMask = 0b0100;
    src.fillAt(t += DT, s);
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusDriveOk(1));
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusSteerOk(2));
    assertEquals(ALL_GOOD & ~VisionLinkProtocol.rawStatusDriveOk(1) & ~VisionLinkProtocol.rawStatusSteerOk(2), s.status);
    f.clearDriveMask = 0;
    f.clearSteerMask = 0;

    f.nanCurrentMask = 0b1000;
    src.fillAt(t += DT, s);
    assertTrue(Double.isNaN(s.driveCurrent[3]));
    assertFalse(Double.isNaN(s.driveCurrent[2]));
    f.nanCurrentMask = 0;

    f.accelRail = true;
    src.fillAt(t += DT, s);
    assertEquals(2 * 9.80665, s.accelX);
    f.accelRail = false;

    f.clearImuBits = true;
    src.fillAt(t += DT, s);
    assertEquals(0L, s.status & (VisionLinkProtocol.RAW_STATUS_GYRO_OK | VisionLinkProtocol.RAW_STATUS_ACCEL_OK | VisionLinkProtocol.RAW_STATUS_YAW_OK));
    f.clearImuBits = false;

    f.forceEnabled = 1;
    src.fillAt(t += DT, s);
    assertEquals(VisionLinkProtocol.RAW_STATUS_ENABLED, s.status & VisionLinkProtocol.RAW_STATUS_ENABLED);
    f.forceEnabled = -1;
    src.setRobotEnabled(false);
    src.fillAt(t += DT, s);
    assertEquals(0L, s.status & VisionLinkProtocol.RAW_STATUS_ENABLED);
    src.setRobotEnabled(true);
    src.fillAt(t += DT, s);
    assertEquals(VisionLinkProtocol.RAW_STATUS_ENABLED, s.status & VisionLinkProtocol.RAW_STATUS_ENABLED);

    // Encoder reset: module 2's position jumps to ~0 and its drive bit clears for exactly one tick.
    for (int k = 0; k < 400; k++) {
      src.fillAt(t += DT, s); // drive two seconds so the wheel has turned
    }
    double before = s.drivePos[2];
    assertTrue(Math.abs(before) > 1.0, "the wheel should have turned by now");
    f.requestEncoderReset(2);
    src.fillAt(t += DT, s);
    assertEquals(0L, s.status & VisionLinkProtocol.rawStatusDriveOk(2));
    assertEquals(0.0, s.drivePos[2], 1e-12);
    src.fillAt(t += DT, s);
    assertEquals(VisionLinkProtocol.rawStatusDriveOk(2), s.status & VisionLinkProtocol.rawStatusDriveOk(2));
    assertTrue(Math.abs(s.drivePos[2]) < 0.1, "position continues from the new zero");

    // Stuck signal: value and stamp freeze while set, then resume at the true position.
    f.stuckDriveMask = 0b0001;
    double stuckPos = s.drivePos[0];
    double stuckTs = s.driveTs[0];
    long staleBefore = src.getStaleTickCount();
    src.fillAt(t += DT, s);
    src.fillAt(t += DT, s);
    assertEquals(stuckPos, s.drivePos[0]);
    assertEquals(stuckTs, s.driveTs[0]);
    assertEquals(staleBefore + 2, src.getStaleTickCount());
    f.stuckDriveMask = 0;
    src.fillAt(t += DT, s);
    assertEquals(t, s.driveTs[0]);

    // Invariant-breaking backward stamp: one tick only, module 0's drive_ts steps back 5 ms.
    double lastTs = s.driveTs[0];
    f.requestBackwardStamp();
    src.fillAt(t += DT, s);
    assertEquals(lastTs - 0.005, s.driveTs[0], 1e-12);
    assertTrue(s.driveTs[0] < lastTs, "the stamp must actually go backwards");
    src.fillAt(t += DT, s);
    assertEquals(t, s.driveTs[0]);

    // Skip: fill returns false at roughly the requested rate.
    f.skipProbability = 0.5;
    int skipped = 0;
    for (int k = 0; k < 2000; k++) {
      if (!src.fillAt(t += DT, s)) {
        skipped++;
      }
    }
    assertTrue(skipped > 850 && skipped < 1150, "skips: " + skipped);
  }

  /** The odometry thread calls fill every 5 ms; it must allocate nothing once warm. */
  @Test
  void fillDoesNotAllocate() {
    com.sun.management.ThreadMXBean mx =
        (com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean();
    mx.setThreadAllocatedMemoryEnabled(true);
    RawFaults f = new RawFaults();
    f.skipProbability = 0.1;
    f.nanCurrentMask = 1;
    SyntheticRawOdometrySource src = new SyntheticRawOdometrySource(new SyntheticOdometrySource(), StampMode.TIERED, f, 3);
    RawOdometrySample s = new RawOdometrySample(N);
    double t = SpineClock.now();
    for (int k = 0; k < 200_000; k++) {
      src.fillAt(t += DT, s);
    }
    long tid = Thread.currentThread().getId();
    long before = mx.getThreadAllocatedBytes(tid);
    for (int k = 0; k < 100_000; k++) {
      src.fillAt(t += DT, s);
    }
    long delta = mx.getThreadAllocatedBytes(tid) - before;
    assertEquals(0L, delta, "fill allocated " + delta + " B over 100k ticks");
  }
}
