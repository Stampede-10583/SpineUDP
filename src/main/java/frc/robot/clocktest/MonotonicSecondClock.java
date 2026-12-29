// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.clocktest;

/**
 * The JVM's monotonic clock ({@code System.nanoTime()}, CLOCK_MONOTONIC on Linux) as a second
 * clock, for running the clock test on a bare roboRIO with no vendor device (Rig A). It measures
 * how the FPGA timebase behind SpineClock relates to the Linux monotonic clock. Never used by the
 * link.
 */
public final class MonotonicSecondClock implements SecondClock {
  @Override
  public String name() {
    return "nanoTime";
  }

  @Override
  public double nowSeconds() {
    return System.nanoTime() * 1e-9;
  }
}
