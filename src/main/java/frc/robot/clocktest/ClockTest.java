// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.clocktest;

import frc.lib.SpineUDP.SpineUDP.SpineClock;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Consumer;

/**
 * The clock test (deliverable 2b, D2: built, run on a robot only when Aiden says): how a second
 * clock (Phoenix's, or the Linux monotonic clock) relates to SpineClock, the link's only clock.
 *
 * <p><b>Sampling.</b> A plain daemon thread, not a link thread and not a {@code
 * HalPeriodicThread}, wakes about every {@code period} and records one bracketed read:
 *
 * <ol>
 *   <li>{@link SecondClock#refreshSignal()} (outside the bracket);
 *   <li>{@code t0 = SpineClock}, then {@code c = second clock}, then {@code t1 = SpineClock};
 *   <li>each signal's capture time on the second clock, if it has any.
 * </ol>
 *
 * Every sample goes into preallocated arrays, so a 10-minute run at 5 ms (120 000 samples, about 5
 * MB with three signals) allocates nothing while it runs.
 *
 * <p><b>Report</b> ({@link Report}), computed once at the end, on this thread:
 *
 * <ul>
 *   <li>offset = {@code c - (t0 + t1) / 2}: min, p50, p99, max;
 *   <li>bracket = {@code t1 - t0} (the read's own uncertainty): p50, p99, max;
 *   <li>drift: the least-squares slope of offset against SpineClock, in ppm, and the RMS and max of
 *       the residual after removing that line;
 *   <li>capture age = {@code c - signal capture time}, per signal: min, p50, p99, max. For Phoenix
 *       on CAN 2.0 this is how old the newest frame is when it is read. The CSV keeps every sample,
 *       since the delay is a per-run constant plus frame-phase jitter (TavSLAM, 2026-12-05).
 * </ul>
 *
 * <p>It never touches the link: nothing it measures is sent, and the one-clock rule stands.
 */
public final class ClockTest {
  /** The primary clock; SpineClock on the robot, a fake in tests. */
  public interface PrimaryClock {
    /** @return the current time, s */
    double now();
  }

  private final PrimaryClock m_primary;
  private final SecondClock m_second;
  private final long m_periodNanos;
  private final double[] m_t0;
  private final double[] m_c;
  private final double[] m_t1;
  private final double[][] m_sig; // [signal][sample]
  private final String[] m_sigNames;
  private volatile int m_count;
  private volatile long m_startDelayNanos;
  private volatile boolean m_stop;
  private volatile Report m_report;
  private Thread m_thread;

  /**
   * A clock test against SpineClock.
   *
   * @param second the clock to compare
   * @param durationSeconds how long to sample (600 for the standard 10-minute run)
   * @param periodSeconds time between samples (0.005)
   */
  public ClockTest(SecondClock second, double durationSeconds, double periodSeconds) {
    this(SpineClock::now, second, (int) Math.ceil(durationSeconds / periodSeconds), periodSeconds);
  }

  /**
   * @param primary the primary clock
   * @param second the clock to compare
   * @param capacity samples to take
   * @param periodSeconds time between samples
   */
  public ClockTest(PrimaryClock primary, SecondClock second, int capacity, double periodSeconds) {
    if (capacity < 3 || !(periodSeconds > 0.0)) {
      throw new IllegalArgumentException("need at least 3 samples and a positive period");
    }
    m_primary = primary;
    m_second = second;
    m_periodNanos = (long) (periodSeconds * 1e9);
    m_t0 = new double[capacity];
    m_c = new double[capacity];
    m_t1 = new double[capacity];
    final int signals = second.signalCount();
    m_sig = new double[signals][capacity];
    m_sigNames = new String[signals];
    for (int k = 0; k < signals; k++) {
      m_sigNames[k] = second.signalName(k);
    }
  }

  /**
   * Starts sampling on its own daemon thread.
   *
   * @param onDone called on that thread once the report exists (write the CSV, publish); may be
   *     null
   */
  public synchronized void start(Consumer<ClockTest> onDone) {
    if (m_thread != null) {
      throw new IllegalStateException("already started");
    }
    m_thread =
        new Thread(
            () -> {
              runToEnd();
              if (onDone != null) {
                onDone.accept(this);
              }
            },
            "spine-clocktest");
    m_thread.setDaemon(true);
    m_thread.start();
  }

  /**
   * Waits this long after {@link #start} before the first sample, so a run can begin after the
   * robot has warmed up. Call before {@link #start}.
   *
   * @param seconds the delay, s (0 = none)
   */
  public void setStartDelaySeconds(double seconds) {
    m_startDelayNanos = (long) (Math.max(0.0, seconds) * 1e9);
  }

  /** Takes every sample, pacing by {@code period}, then computes the report. */
  void runToEnd() {
    long delay = m_startDelayNanos;
    final long until = System.nanoTime() + delay; // pacing only; no sample uses this clock
    while (delay > 0 && !m_stop) {
      LockSupport.parkNanos(Math.min(delay, 100_000_000L));
      delay = until - System.nanoTime();
    }
    final int cap = m_t0.length;
    for (int i = 0; i < cap && !m_stop; i++) {
      sampleOnce(i);
      LockSupport.parkNanos(m_periodNanos);
    }
    m_report = analyze(m_t0, m_c, m_t1, m_sig, m_sigNames, m_count);
  }

  /** Records sample {@code i}. */
  void sampleOnce(int i) {
    m_second.refreshSignal();
    final double t0 = m_primary.now();
    final double c = m_second.nowSeconds();
    final double t1 = m_primary.now();
    m_t0[i] = t0;
    m_c[i] = c;
    m_t1[i] = t1;
    for (int k = 0; k < m_sig.length; k++) {
      m_sig[k][i] = m_second.signalTimestampSeconds(k);
    }
    m_count = i + 1;
  }

  /** For tests: 0 = t0, 1 = second clock, 2 = t1. */
  double[] samples(int which) {
    return which == 0 ? m_t0 : which == 1 ? m_c : m_t1;
  }

  /** For tests: the signal capture times, [signal][sample]. */
  double[][] signalSamples() {
    return m_sig;
  }

  /** For tests: the signal names. */
  String[] signalNames() {
    return m_sigNames;
  }

  /** Ends sampling early; the report covers what was taken. */
  public void stop() {
    m_stop = true;
  }

  /** @return samples taken so far */
  public int getCount() {
    return m_count;
  }

  /** @return the report, or null until sampling has ended */
  public Report getReport() {
    return m_report;
  }

  /** @return the second clock's name */
  public String getSecondClockName() {
    return m_second.name();
  }

  /** Capture-age statistics of one signal, s. */
  public static final class AgeStats {
    public final String name;
    public final int n;
    public final double min;
    public final double p50;
    public final double p99;
    public final double max;

    AgeStats(String name, int n, double[] q) {
      this.name = name;
      this.n = n;
      min = q[0];
      p50 = q[1];
      p99 = q[2];
      max = q[3];
    }

    @Override
    public String toString() {
      return String.format(
          Locale.ROOT, "%s n=%d min=%.3f p50=%.3f p99=%.3f max=%.3f", name, n, min * 1e3, p50 * 1e3, p99 * 1e3, max * 1e3);
    }
  }

  /** The numbers the clock test produces. All times in seconds unless named otherwise. */
  public static final class Report {
    public final int n;
    public final double offsetMin;
    public final double offsetP50;
    public final double offsetP99;
    public final double offsetMax;
    public final double bracketP50;
    public final double bracketP99;
    public final double bracketMax;
    public final double driftPpm;
    public final double residualRms;
    public final double residualMaxAbs;
    /** One entry per signal of the second clock, in its order. */
    public final AgeStats[] ages;

    Report(int n, double[] o, double[] b, double driftPpm, double rms, double rmax, AgeStats[] ages) {
      this.n = n;
      offsetMin = o[0];
      offsetP50 = o[1];
      offsetP99 = o[2];
      offsetMax = o[3];
      bracketP50 = b[1];
      bracketP99 = b[2];
      bracketMax = b[3];
      this.driftPpm = driftPpm;
      residualRms = rms;
      residualMaxAbs = rmax;
      this.ages = ages;
    }

    @Override
    public String toString() {
      StringBuilder a = new StringBuilder();
      for (AgeStats st : ages) {
        a.append(a.length() == 0 ? "" : "; ").append(st);
      }
      return String.format(
              Locale.ROOT,
              "n=%d offset[s] min=%.9f p50=%.9f p99=%.9f max=%.9f; bracket[us] p50=%.1f p99=%.1f max=%.1f;"
                  + " drift=%.3f ppm, residual rms=%.1f us max=%.1f us; capture age[ms]: ",
              n,
              offsetMin,
              offsetP50,
              offsetP99,
              offsetMax,
              bracketP50 * 1e6,
              bracketP99 * 1e6,
              bracketMax * 1e6,
              driftPpm,
              residualRms * 1e6,
              residualMaxAbs * 1e6)
          + (ages.length == 0 ? "none" : a.toString());
    }
  }

  /** min, p50, p99, max of the first n values (sorted copy); NaN for an empty set. */
  private static double[] summary(double[] v, int n) {
    if (n == 0) {
      return new double[] {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    }
    double[] s = Arrays.copyOf(v, n);
    Arrays.sort(s);
    return new double[] {s[0], s[(int) ((n - 1) * 0.5)], s[(int) ((n - 1) * 0.99)], s[n - 1]};
  }

  /**
   * Computes the report from raw samples.
   *
   * @param t0 SpineClock before each read
   * @param c the second clock
   * @param t1 SpineClock after each read
   * @param sig signal capture times on the second clock, [signal][sample] (NaN where none)
   * @param names the signal names
   * @param n samples to use
   * @return the report
   */
  public static Report analyze(double[] t0, double[] c, double[] t1, double[][] sig, String[] names, int n) {
    double[] off = new double[n];
    double[] br = new double[n];
    double[] mid = new double[n];
    for (int i = 0; i < n; i++) {
      mid[i] = 0.5 * (t0[i] + t1[i]);
      off[i] = c[i] - mid[i];
      br[i] = t1[i] - t0[i];
    }
    AgeStats[] ages = new AgeStats[sig.length];
    for (int k = 0; k < sig.length; k++) {
      double[] age = new double[n];
      int ageN = 0;
      for (int i = 0; i < n; i++) {
        if (!Double.isNaN(sig[k][i])) {
          age[ageN++] = c[i] - sig[k][i];
        }
      }
      ages[k] = new AgeStats(names[k], ageN, summary(age, ageN));
    }
    // Least-squares line offset = a + b * (mid - mid[0]); centred sums for accuracy.
    double mx = 0;
    double my = 0;
    for (int i = 0; i < n; i++) {
      mx += mid[i] - mid[0];
      my += off[i];
    }
    mx /= n;
    my /= n;
    double sxx = 0;
    double sxy = 0;
    for (int i = 0; i < n; i++) {
      double dx = mid[i] - mid[0] - mx;
      sxx += dx * dx;
      sxy += dx * (off[i] - my);
    }
    double slope = sxx > 0 ? sxy / sxx : Double.NaN;
    double ss = 0;
    double rmax = 0;
    for (int i = 0; i < n; i++) {
      double r = off[i] - (my + slope * (mid[i] - mid[0] - mx));
      ss += r * r;
      rmax = Math.max(rmax, Math.abs(r));
    }
    return new Report(
        n, summary(off, n), summary(br, n), slope * 1e6, Math.sqrt(ss / n), rmax, ages);
  }

  /**
   * Writes every sample as CSV: {@code t0_spine_s,second_s,t1_spine_s}, then one {@code
   * <signal>_ts_s} column per signal (its capture time on the second clock; age = second_s minus
   * it), with a header naming the second clock and the report. Values are printed with 17 significant digits, so they round-trip.
   *
   * @param file where to write
   * @throws IOException if the write fails
   */
  public void writeCsv(Path file) throws IOException {
    final int n = m_count;
    try (PrintWriter w = new PrintWriter(Files.newBufferedWriter(file, StandardCharsets.US_ASCII))) {
      w.println("# spine clock test; second clock = " + m_second.name());
      if (m_report != null) {
        w.println("# " + m_report);
      }
      StringBuilder head = new StringBuilder("t0_spine_s,second_s,t1_spine_s");
      for (String name : m_sigNames) {
        head.append(',').append(name).append("_ts_s");
      }
      w.println(head);
      for (int i = 0; i < n; i++) {
        w.printf(Locale.ROOT, "%.17g,%.17g,%.17g", m_t0[i], m_c[i], m_t1[i]);
        for (double[] sig : m_sig) {
          w.printf(Locale.ROOT, ",%.17g", sig[i]);
        }
        w.println();
      }
    }
  }
}
