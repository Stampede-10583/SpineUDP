// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.reference;

/**
 * CAN frame rates for the Stream 4 signals (TavSLAM's tiers, adopted by Aiden on 2026-12-04).
 *
 * <p>A vendor getter returns the newest frame cached in memory, so reading faster than a signal's
 * frame rate only repeats the value. The sampler reads every 5 ms; these rates decide how often
 * the value underneath actually changes. Measure bus load before enabling everything.
 *
 * <ul>
 *   <li><b>Tier 1</b>, never cut: {@code drive_pos}, {@code drive_vel}, the steer absolute angle,
 *       {@code gyro_z}.
 *   <li><b>Tier 2</b>: {@code drive_current}, {@code gyro_x}, {@code gyro_y}, accel x/y/z, {@code
 *       accum_z}, {@code yaw}. If bus load is too high, drop this to {@link #kTier2FallbackHz}
 *       first.
 * </ul>
 *
 * <p>Nothing above 200 Hz: fresher values are not worth double the bus load, and Stream 4 can't
 * send them faster.
 */
public final class CanRates {
  private CanRates() {}

  /** Tier 1 frame rate, Hz. Matches the 200 Hz Stream 4 tick. */
  public static final double kTier1Hz = 200.0;

  /** Tier 2 frame rate, Hz. */
  public static final double kTier2Hz = 100.0;

  /** Tier 2 rate to fall back to if measured bus load is too high, Hz. Tier 1 is never cut. */
  public static final double kTier2FallbackHz = 50.0;
}
