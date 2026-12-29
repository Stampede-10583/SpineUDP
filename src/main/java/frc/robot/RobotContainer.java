// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.networktables.NetworkTableInstance;
import frc.lib.SpineUDP.SpineUDP;
import frc.lib.SpineUDP.SpineUDP.OdometrySender;
import frc.lib.SpineUDP.SpineUDP.TriggerTableSender;
import frc.lib.SpineUDP.SpineUDP.VisionPoseReceiver;
import frc.robot.Constants.VisionLinkConstants;
import frc.robot.bench.BenchRawControls;
import frc.robot.bench.BenchTriggerPulser;
import frc.robot.bench.SpineBenchSubsystem;
import frc.robot.bench.SpineSessionClient;
import frc.robot.clocktest.ClockTestRunner;
import frc.robot.clocktest.MonotonicSecondClock;
import frc.robot.bench.SyntheticOdometrySource;
import frc.robot.bench.SyntheticRawOdometrySource;

/**
 * Wires the bench RIO: the Spine link driven by synthetic producers, with no drivetrain.
 *
 * <p>Streams 1, 3 and 4 go to the host from {@link VisionLinkConstants#orinHost()}; Stream 2 is
 * received on all interfaces and monitored by {@link SpineBenchSubsystem}. {@link
 * BenchRawControls} exposes Stream 4 fault injection and a trigger pause over NetworkTables.
 *
 * <p>The session handshake ({@link SpineSessionClient}) is built only when the {@code
 * Spine/sessionEnabled} Preference is on; otherwise the pulser gets no hook and the bench no gate.
 */
public class RobotContainer {
  private VisionPoseReceiver m_poseReceiver;
  private TriggerTableSender m_triggerSender;
  private BenchTriggerPulser m_pulser;
  private OdometrySender m_odometrySender;
  private SyntheticOdometrySource m_odometrySource;
  private SyntheticRawOdometrySource m_rawSource;
  private SpineBenchSubsystem m_bench;
  private BenchRawControls m_rawControls;
  private SpineSessionClient m_session; // null unless Spine/sessionEnabled

  /** Builds and starts the bench. */
  public RobotContainer() {
    startVisionLink();
    // Clock test (2b), off unless the Spine/clockTest Preference is true. On a bare roboRIO the
    // second clock is the Linux monotonic clock; the Phoenix version lives in the robot project.
    ClockTestRunner.startIfEnabled(new MonotonicSecondClock());
  }

  /**
   * Creates the link and starts it, consumers before producers: the Stream 2 receiver, the Stream
   * 3 sender, the trigger pulser that feeds it, then the odometry sender for Streams 1 and 4.
   */
  private void startVisionLink() {
    String host = VisionLinkConstants.orinHost();
    SpineUDP.Config config = VisionLinkConstants.kLinkConfig(host);
    System.out.println("[SpineBench] Orin host " + host);

    m_poseReceiver = new VisionPoseReceiver(config);
    m_triggerSender = new TriggerTableSender(config);
    m_session =
        SpineSessionClient.createIfEnabled(
            VisionLinkConstants.sessionEnabled(), NetworkTableInstance.getDefault());
    if (m_session != null) {
      System.out.println(
          "[SpineBench] session handshake on (" + VisionLinkConstants.kSessionEnabledPrefKey + ")");
    }
    m_pulser =
        new BenchTriggerPulser(
            m_triggerSender,
            VisionLinkConstants.kTriggerRateHz,
            VisionLinkConstants.kTriggerDioChannel,
            VisionLinkConstants.kTriggerPulseSeconds,
            VisionLinkConstants.kTriggerActiveLow,
            VisionLinkConstants.kTriggerMinIntervalSeconds,
            m_session != null ? m_session.pulserHook() : null);
    m_odometrySender = new OdometrySender(config);
    m_odometrySource = new SyntheticOdometrySource();
    m_rawSource = new SyntheticRawOdometrySource(m_odometrySource);
    m_bench =
        new SpineBenchSubsystem(
            m_poseReceiver, m_odometrySource, VisionLinkConstants.kBenchTable, m_session);
    m_rawControls =
        new BenchRawControls(m_rawSource, m_pulser, VisionLinkConstants.kBenchTable);

    m_poseReceiver.start();
    m_triggerSender.start();
    m_pulser.start();
    m_odometrySender.start(m_odometrySource, m_rawSource);
  }
}
