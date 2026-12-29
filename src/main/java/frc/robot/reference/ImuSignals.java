// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.reference;

/**
 * The Pigeon 2 signals, as {@link ReferenceRawOdometrySource} reads them, in three groups that each
 * have their own status bit and stamp: gyro (stamped by {@code gyro_z}), accel, and yaw ({@code
 * accum_z} and {@code yaw}).
 *
 * <p>Wire units: rad/s, m/s^2 including gravity (G x 9.80665; do not subtract gravity), rad
 * unwrapped. Robot frame: x forward, y left, z up, CCW positive about z; this needs a correct
 * mount pose on the device. The threading, allocation and raw-value rules of {@link DriveSignals}
 * apply.
 */
public interface ImuSignals {
  /** Refreshes every IMU signal from the vendor's cached frames. Odometry thread. */
  void refresh();

  /** @return angular velocity about robot x, rad/s */
  double gyroX();

  /** @return angular velocity about robot y, rad/s */
  double gyroY();

  /** @return angular velocity about robot z, rad/s, CCW positive */
  double gyroZ();

  /** @return whether the gyro signals' status codes are OK */
  boolean gyroOk();

  /** @return acceleration along robot x, m/s^2, gravity included */
  double accelX();

  /** @return acceleration along robot y, m/s^2, gravity included */
  double accelY();

  /** @return acceleration along robot z, m/s^2, gravity included */
  double accelZ();

  /** @return whether the accelerometer signals' status codes are OK */
  boolean accelOk();

  /** @return accumulated rotation about z, rad, unwrapped, as reported */
  double accumZRad();

  /** @return fused yaw, rad, unwrapped. Fallback only for the consumer */
  double yawRad();

  /** @return whether the accum_z and yaw status codes are OK */
  boolean yawOk();

  /** @return whether {@code gyro_z} received a new frame since the previous refresh */
  /**
   * True on the refresh where a heading reset (for example {@code Pigeon2.setYaw} after a
   * zero-heading button) first shows up in {@link #yawRad()}. The sampler clears the yaw bit
   * (which also covers {@code accum_z}) on that tick, as it does the drive bit for an encoder
   * reset. Valid only after {@link #refresh()}.
   *
   * @return whether the yaw values jumped because of a reset on this refresh
   */
  default boolean yawResetOccurred() {
    return false;
  }

  default boolean gyroFresh() {
    return true;
  }

  /** @return whether the accelerometer received a new frame since the previous refresh */
  default boolean accelFresh() {
    return true;
  }

  /** @return whether {@code yaw} received a new frame since the previous refresh */
  default boolean yawFresh() {
    return true;
  }

  /**
   * Sets the vendor update rates on the device: {@code gyro_z} at {@code tier1Hz}; the other
   * gyro axes, accel, accum_z and yaw at {@code tier2Hz}. Main thread, once, at startup.
   *
   * @param tier1Hz Tier 1 rate, Hz
   * @param tier2Hz Tier 2 rate, Hz
   */
  void applyUpdateRates(double tier1Hz, double tier2Hz);
}
