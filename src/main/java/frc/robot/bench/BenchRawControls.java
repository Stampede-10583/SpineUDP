// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.IntegerEntry;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.bench.SyntheticRawOdometrySource.RawFaults;

/**
 * Main-thread controls for the bench's Stream 4 source and trigger pulser, driven from
 * NetworkTables so faults can be injected from Glass or AdvantageScope while the link runs.
 *
 * <p>Once per robot loop it copies the Driver Station enabled state into the raw source (so the
 * odometry thread never calls {@code DriverStation}), and copies these entries under {@code
 * <benchTable>/} into the source's {@link RawFaults} and the pulser:
 *
 * <ul>
 *   <li>{@code rawFault/skipProbability} (double): chance of skipping a Stream 4 tick;
 *   <li>{@code rawFault/clearDriveMask}, {@code clearSteerMask} (int): status bits to clear, bit i
 *       = module i;
 *   <li>{@code rawFault/nanCurrentMask} (int): modules whose drive_current is NaN;
 *   <li>{@code rawFault/stuckDriveMask} (int): modules whose drive value and stamp freeze;
 *   <li>{@code rawFault/accelRail} (bool): accel_x at the +2 g rail;
 *   <li>{@code rawFault/clearImuBits} (bool): gyro, accel and yaw bits cleared;
 *   <li>{@code rawFault/forceEnabled} (int): -1 follow the DS, 0 force disabled, 1 force enabled;
 *   <li>{@code rawFault/encoderResetModule} (int): set to a module index for one encoder reset;
 *       it reads back -1 once taken;
 *   <li>{@code rawFault/backwardStamp} (bool): set true for one invariant-breaking backward stamp;
 *       it reads back false once taken;
 *   <li>{@code pausePulser} (bool): stop recording triggers, to exercise the Orin's stall check.
 * </ul>
 *
 * <p>It also publishes {@code trigDelayed}: how many triggers were delayed to keep the minimum
 * trigger interval (D6).
 *
 * <p>Every fault defaults to off. Bench only; nothing here belongs in a robot project.
 */
public final class BenchRawControls extends SubsystemBase {
  private final SyntheticRawOdometrySource m_raw;
  private final RawFaults m_faults;
  private final BenchTriggerPulser m_pulser;

  private final DoubleEntry m_skipProbability;
  private final IntegerEntry m_clearDriveMask;
  private final IntegerEntry m_clearSteerMask;
  private final IntegerEntry m_nanCurrentMask;
  private final IntegerEntry m_stuckDriveMask;
  private final BooleanEntry m_accelRail;
  private final BooleanEntry m_clearImuBits;
  private final IntegerEntry m_forceEnabled;
  private final IntegerEntry m_encoderResetModule;
  private final BooleanEntry m_backwardStamp;
  private final BooleanEntry m_pausePulser;
  private final IntegerPublisher m_trigDelayed;

  /**
   * @param raw the Stream 4 source to control
   * @param pulser the trigger pulser to control
   * @param tableName the bench NetworkTables table
   */
  public BenchRawControls(SyntheticRawOdometrySource raw, BenchTriggerPulser pulser, String tableName) {
    m_raw = raw;
    m_faults = raw.getFaults();
    m_pulser = pulser;
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    NetworkTable f = table.getSubTable("rawFault");
    m_skipProbability = f.getDoubleTopic("skipProbability").getEntry(0.0);
    m_clearDriveMask = f.getIntegerTopic("clearDriveMask").getEntry(0);
    m_clearSteerMask = f.getIntegerTopic("clearSteerMask").getEntry(0);
    m_nanCurrentMask = f.getIntegerTopic("nanCurrentMask").getEntry(0);
    m_stuckDriveMask = f.getIntegerTopic("stuckDriveMask").getEntry(0);
    m_accelRail = f.getBooleanTopic("accelRail").getEntry(false);
    m_clearImuBits = f.getBooleanTopic("clearImuBits").getEntry(false);
    m_forceEnabled = f.getIntegerTopic("forceEnabled").getEntry(-1);
    m_encoderResetModule = f.getIntegerTopic("encoderResetModule").getEntry(-1);
    m_backwardStamp = f.getBooleanTopic("backwardStamp").getEntry(false);
    m_pausePulser = table.getBooleanTopic("pausePulser").getEntry(false);
    m_trigDelayed = table.getIntegerTopic("trigDelayed").publish();

    // Publish the defaults so every control shows up for editing.
    m_skipProbability.set(0.0);
    m_clearDriveMask.set(0);
    m_clearSteerMask.set(0);
    m_nanCurrentMask.set(0);
    m_stuckDriveMask.set(0);
    m_accelRail.set(false);
    m_clearImuBits.set(false);
    m_forceEnabled.set(-1);
    m_encoderResetModule.set(-1);
    m_backwardStamp.set(false);
    m_pausePulser.set(false);
  }

  @Override
  public void periodic() {
    m_raw.setRobotEnabled(DriverStation.isEnabled());

    m_faults.skipProbability = m_skipProbability.get();
    m_faults.clearDriveMask = (int) m_clearDriveMask.get();
    m_faults.clearSteerMask = (int) m_clearSteerMask.get();
    m_faults.nanCurrentMask = (int) m_nanCurrentMask.get();
    m_faults.stuckDriveMask = (int) m_stuckDriveMask.get();
    m_faults.accelRail = m_accelRail.get();
    m_faults.clearImuBits = m_clearImuBits.get();
    m_faults.forceEnabled = (int) m_forceEnabled.get();

    long reset = m_encoderResetModule.get();
    if (reset >= 0 && reset < SyntheticRawOdometrySource.kModules) {
      m_faults.requestEncoderReset((int) reset);
      m_encoderResetModule.set(-1);
    }
    if (m_backwardStamp.get()) {
      m_faults.requestBackwardStamp();
      m_backwardStamp.set(false);
    }

    m_pulser.setPaused(m_pausePulser.get());
    m_trigDelayed.set(m_pulser.getDelayedPulseCount());
  }
}
