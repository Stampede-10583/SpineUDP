// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.clocktest;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;

class ClockTestTest {
  /** A primary clock stepped by hand: each read advances by {@code readCost}. */
  static final class FakePrimary implements ClockTest.PrimaryClock {
    double t;
    final double readCost;

    FakePrimary(double start, double readCost) {
      t = start;
      this.readCost = readCost;
    }

    @Override
    public double now() {
      double v = t;
      t += readCost;
      return v;
    }
  }

  /**
   * A second clock = offset + (1 + drift) * primary, read at the midpoint of the bracket, with a
   * signal captured {@code age} before the read.
   */
  static final class FakeSecond implements SecondClock {
    final FakePrimary p;
    final double offset;
    final double drift;
    final double age;
    double last;

    FakeSecond(FakePrimary p, double offset, double driftPpm, double age) {
      this.p = p;
      this.offset = offset;
      this.drift = driftPpm * 1e-6;
      this.age = age;
    }

    @Override
    public String name() {
      return "fake";
    }

    @Override
    public double nowSeconds() {
      // The fake primary already advanced by one read cost after t0; the true midpoint of the
      // bracket is half a read cost before the next primary read.
      last = offset + (1 + drift) * (p.t - 0.5 * p.readCost);
      return last;
    }

    @Override
    public int signalCount() {
      return 2;
    }

    @Override
    public String signalName(int i) {
      return i == 0 ? "gz" : "yaw";
    }

    @Override
    public double signalTimestampSeconds(int i) {
      return last - (i == 0 ? age : 2 * age);
    }
  }

  @Test
  void recoversAKnownOffsetDriftAndCaptureAge() {
    FakePrimary p = new FakePrimary(1000.0, 4e-6);
    FakeSecond s = new FakeSecond(p, 0.125, 20.0, 0.0075);
    final int n = 120_000;
    ClockTest test = new ClockTest(p, s, n, 0.005);
    for (int i = 0; i < n; i++) {
      test.sampleOnce(i);
      p.t += 0.005; // the time between samples
    }
    ClockTest.Report r = ClockTest.analyze(raw(test, 0), raw(test, 1), raw(test, 2), test.signalSamples(), test.signalNames(), n);
    System.out.println("fake clock test: " + r);
    assertEquals(n, r.n);
    assertEquals(20.0, r.driftPpm, 1e-3);
    assertEquals(4e-6, r.bracketP50, 1e-9);
    assertTrue(r.residualRms < 1e-9, "a pure line leaves no residual: " + r.residualRms);
    // offset at the start is 0.125 + drift * 1000 s
    assertEquals(0.125 + 20e-6 * 1000.0, r.offsetMin, 1e-9);
    assertEquals(2, r.ages.length);
    assertEquals("gz", r.ages[0].name);
    assertEquals(n, r.ages[0].n);
    assertEquals(0.0075, r.ages[0].p50, 1e-9);
    assertEquals(0.015, r.ages[1].p50, 1e-9);
  }

  @Test
  void noSignalGivesNoCaptureAge() {
    FakePrimary p = new FakePrimary(5.0, 1e-6);
    SecondClock s =
        new SecondClock() {
          @Override
          public String name() {
            return "plain";
          }

          @Override
          public double nowSeconds() {
            return p.t + 3.0;
          }
        };
    ClockTest test = new ClockTest(p, s, 10, 0.005);
    for (int i = 0; i < 10; i++) {
      test.sampleOnce(i);
    }
    ClockTest.Report r = ClockTest.analyze(raw(test, 0), raw(test, 1), raw(test, 2), test.signalSamples(), test.signalNames(), 10);
    assertEquals(0, r.ages.length);
  }

  /** A real run on the monotonic clock, short: the thread samples, reports and writes the CSV. */
  @Test
  void runsOnItsThreadAndWritesTheCsv() throws Exception {
    Path file = Files.createTempFile("clocktest", ".csv");
    ClockTest test = new ClockTest(new MonotonicSecondClock(), 0.5, 0.005);
    java.util.concurrent.CountDownLatch done = new java.util.concurrent.CountDownLatch(1);
    test.start(
        t -> {
          try {
            t.writeCsv(file);
          } catch (java.io.IOException e) {
            throw new RuntimeException(e);
          }
          done.countDown();
        });
    assertTrue(done.await(10, java.util.concurrent.TimeUnit.SECONDS));
    ClockTest.Report r = test.getReport();
    assertNotNull(r);
    System.out.println("monotonic vs SpineClock (PC sim, 0.5 s): " + r);
    List<String> lines = Files.readAllLines(file);
    assertEquals("t0_spine_s,second_s,t1_spine_s", lines.get(2)); // the monotonic clock has no signals
    assertEquals(test.getCount() + 3, lines.size());
    assertTrue(r.bracketMax >= 0.0);
    Files.deleteIfExists(file);
  }

  private static double[] raw(ClockTest t, int which) {
    return t.samples(which);
  }
}
