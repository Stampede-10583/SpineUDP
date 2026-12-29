// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.reference;

/**
 * The drive-motor signals of one swerve module, as {@link ReferenceRawOdometrySource} reads them.
 *
 * <p>A vendor adapter implements this around a device handle taken once from YAGSL (for example a
 * Phoenix TalonFX; see {@code docs/reference/}). Contract:
 *
 * <ul>
 *   <li><b>Threads.</b> {@link #applyUpdateRates} runs once on the main thread at startup, after
 *       YAGSL has configured the device. Everything else runs on the odometry thread only.
 *   <li><b>No allocation and no blocking</b> in {@link #refresh} or any getter. Refresh each
 *       vendor signal individually (never Phoenix {@code refreshAll}); never wait for a frame.
 *   <li><b>Wire units and signs.</b> Wheel radians after gear reduction and motor inversion,
 *       forward roll positive; no wheel radius and no coupling compensation.
 *   <li><b>Raw values.</b> No latency-compensated getters, no averaging, no filtering.
 * </ul>
 */
public interface DriveSignals {
  /** Refreshes this module's drive signals from the vendor's cached frames. Odometry thread. */
  void refresh();

  /**
   * Returns the cumulative wheel angle from the last {@link #refresh}.
   *
   * @return wheel angle, rad, never wrapped
   */
  double positionRad();

  /**
   * Returns the wheel velocity from the last {@link #refresh}.
   *
   * @return wheel angular velocity, rad/s
   */
  double velocityRadPerSec();

  /**
   * Returns the signed torque-producing current from the last {@link #refresh}.
   *
   * @return current, A, or NaN if the adapter doesn't sample it
   */
  double torqueCurrentAmps();

  /**
   * Returns whether the vendor's status code for the position signal was OK at the last {@link
   * #refresh}. The status code only; staleness is the sampler's job (see fresh()).
   *
   * @return whether the position signal is OK
   */
  boolean ok();

  /**
   * Returns whether the position returned by the last {@link #refresh} is the first one after the
   * source reset (a Phoenix position reset, a motor power cycle). It must be true on exactly that
   * tick: if the vendor reports the reset in a different frame from the jumped position, the
   * adapter latches the flag until the jumped position arrives. The default is no reset detection.
   *
   * @return whether the position just jumped because its source reset
   */
  default boolean resetOccurred() {
    return false;
  }

  /**
   * Returns whether the position signal received a new frame since the previous {@link #refresh}.
   * Used only for first-sight stamping (an open decision of Aiden's) and the stale-tick count;
   * tick-only stamping ignores it. The default, true, means "unknown: treat every tick as new".
   *
   * @return whether the position frame is new
   */
  default boolean fresh() {
    return true;
  }

  /**
   * Sets the vendor update rates of these signals on the device. Main thread, once, after YAGSL
   * has configured the device. Position and velocity at {@code tier1Hz}, current at {@code
   * tier2Hz}.
   *
   * @param tier1Hz Tier 1 rate, Hz
   * @param tier2Hz Tier 2 rate, Hz
   */
  void applyUpdateRates(double tier1Hz, double tier2Hz);
}
