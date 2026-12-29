// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.reference;

/**
 * The absolute steer angle of one swerve module, as {@link ReferenceRawOdometrySource} reads it.
 *
 * <p>From the absolute sensor (a CANcoder, or a magnetic encoder read through the Spark Max), not
 * the steer motor's relative encoder. The threading, allocation and raw-value rules of {@link
 * DriveSignals} apply.
 */
public interface SteerSignals {
  /** Refreshes the steer signal from the vendor's cached frame. Odometry thread. */
  void refresh();

  /**
   * Returns the steer angle from the last {@link #refresh}, after the module's offset and
   * inversion: CCW positive seen from above, 0 = wheel rolling toward robot +x. Any range; the
   * sampler wraps it to (-pi, pi].
   *
   * @return steer angle, rad
   */
  double angleRad();

  /**
   * Returns whether the vendor's status code for the steer signal was OK at the last {@link
   * #refresh}. The status code only; staleness is the sampler's job (see fresh()).
   *
   * @return whether the steer signal is OK
   */
  boolean ok();

  /**
   * Returns whether the steer signal received a new frame since the previous {@link #refresh}. See
   * {@link DriveSignals#fresh()}.
   *
   * @return whether the steer frame is new
   */
  default boolean fresh() {
    return true;
  }

  /**
   * Sets the steer signal's vendor update rate to {@code tier1Hz}. Main thread, once, after YAGSL
   * has configured the device.
   *
   * @param tier1Hz Tier 1 rate, Hz
   * @param tier2Hz Tier 2 rate, Hz (unused by the steer signal)
   */
  void applyUpdateRates(double tier1Hz, double tier2Hz);
}
