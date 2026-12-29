// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.clocktest;

/**
 * The clock the clock test compares with SpineClock (deliverable 2b, decision D2). Vendor-free: the
 * Phoenix implementation lives in the robot project (Robuzz: {@code PhoenixSecondClock}), and the
 * bench has {@link MonotonicSecondClock}.
 *
 * <p>A second clock may carry signals (for Phoenix: Pigeon gyro_z, accel and yaw), each with the
 * second-clock time its latest frame was captured. The test records {@code capture age = now -
 * capture time} per signal and per sample.
 *
 * <p>Nothing here ever reaches the link: the clock test is a measurement, and D2 keeps vendor
 * timestamps off the wire.
 */
public interface SecondClock {
  /** @return a short name for reports and the CSV header */
  String name();

  /** Refreshes the signals, before the bracketed read. Default: nothing. */
  default void refreshSignal() {}

  /** @return the second clock's current time, s */
  double nowSeconds();

  /** @return how many signals carry a capture time (0 by default) */
  default int signalCount() {
    return 0;
  }

  /**
   * @param i the signal, 0..{@link #signalCount()}-1
   * @return its name, for reports and the CSV header (ASCII, no commas)
   */
  default String signalName(int i) {
    return "signal" + i;
  }

  /**
   * @param i the signal
   * @return the second-clock time its latest frame was captured, s, or NaN if unknown
   */
  default double signalTimestampSeconds(int i) {
    return Double.NaN;
  }
}
