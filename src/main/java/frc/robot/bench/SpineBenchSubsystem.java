// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.SpineUDP.SpineUDP.OdometrySample;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.VisionPoseReceiver;
import java.util.function.ObjIntConsumer;

/**
 * The bench RIO's Stream 2 consumer, standing in for the pose estimator of a real robot.
 *
 * <p>Once per robot loop it drains the {@link VisionPoseReceiver} and publishes, under the bench
 * NetworkTables table:
 *
 * <ul>
 *   <li>{@code visionPose}: the latest Stream 2 pose as {@code [x, y, theta]};
 *   <li>{@code visionPoseAgeSec}: controller time now minus that pose's timestamp (-1 before the
 *       first pose);
 *   <li>{@code visionPosesSeen}: Stream 2 poses drained so far;
 *   <li>{@code poseOutOfOrder}: poses whose timestamp was {@code <=} the newest one already seen.
 *       This is the RIO-side end-to-end check of the Orin's ordering guarantee and should stay 0;
 *   <li>{@code odomPose}: the synthetic Stream 1 pose at this instant, as {@code [x, y, theta]},
 *       for side-by-side viewing in AdvantageScope or Glass.
 * </ul>
 *
 * <p>Allocation-free per loop: the drain consumer is held in a field, the arrays are preallocated,
 * and no {@code Pose2d} is built.
 *
 * <p><b>Session handshake</b>: with a {@link SpineSessionClient} (only when the {@code
 * Spine/sessionEnabled} Preference is on) each loop first steps the client, then applies only the
 * poses its responder allows (LIVE and stamped at or after S, design section 7 layer 3) and counts
 * the rest in {@code poseSessionGated}. Without a client (null) every pose is applied as before
 * and no {@code poseSessionGated} topic exists.
 */
public final class SpineBenchSubsystem extends SubsystemBase {
  private final VisionPoseReceiver m_receiver;
  private final SyntheticOdometrySource m_odometry;
  private final ObjIntConsumer<VisionPoseReceiver.PoseView> m_onPose = this::onPose;

  private final DoubleArrayPublisher m_visionPosePub;
  private final DoublePublisher m_visionAgePub;
  private final IntegerPublisher m_posesSeenPub;
  private final IntegerPublisher m_outOfOrderPub;
  private final DoubleArrayPublisher m_odomPosePub;
  private final SpineSessionClient m_session; // null: no session handshake
  private final IntegerPublisher m_sessionGatedPub; // null without a session

  private final double[] m_visionPose = new double[3];
  private final double[] m_odomPose = new double[3];
  private final OdometrySample m_odomSample = new OdometrySample();

  private boolean m_haveVision;
  private double m_newestTimestamp;
  private long m_posesSeen;
  private long m_outOfOrder;
  private long m_sessionGated;

  /**
   * @param receiver the Stream 2 receiver to drain; started by the caller
   * @param odometry the synthetic Stream 1 source, evaluated here for telemetry only
   * @param tableName NetworkTables table to publish under
   */
  public SpineBenchSubsystem(
      VisionPoseReceiver receiver, SyntheticOdometrySource odometry, String tableName) {
    this(receiver, odometry, tableName, null);
  }

  /**
   * @param receiver the Stream 2 receiver to drain; started by the caller
   * @param odometry the synthetic Stream 1 source, evaluated here for telemetry only
   * @param tableName NetworkTables table to publish under
   * @param session the session client, or null for no session handshake
   */
  public SpineBenchSubsystem(
      VisionPoseReceiver receiver,
      SyntheticOdometrySource odometry,
      String tableName,
      SpineSessionClient session) {
    m_receiver = receiver;
    m_session = session;
    m_odometry = odometry;
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    m_visionPosePub = table.getDoubleArrayTopic("visionPose").publish();
    m_visionAgePub = table.getDoubleTopic("visionPoseAgeSec").publish();
    m_posesSeenPub = table.getIntegerTopic("visionPosesSeen").publish();
    m_outOfOrderPub = table.getIntegerTopic("poseOutOfOrder").publish();
    m_odomPosePub = table.getDoubleArrayTopic("odomPose").publish();
    m_sessionGatedPub =
        session != null ? table.getIntegerTopic("poseSessionGated").publish() : null;
  }

  @Override
  public void periodic() {
    if (m_session != null) {
      m_session.periodic();
    }
    if (m_receiver.readPackets() > 0) {
      m_receiver.forEachPacket(m_onPose);
    }
    double now = SpineClock.now();

    if (m_haveVision) {
      m_visionPosePub.set(m_visionPose);
      m_visionAgePub.set(now - m_newestTimestamp);
    } else {
      m_visionAgePub.set(-1.0);
    }
    m_posesSeenPub.set(m_posesSeen);
    m_outOfOrderPub.set(m_outOfOrder);
    if (m_sessionGatedPub != null) {
      m_sessionGatedPub.set(m_sessionGated);
    }

    m_odometry.fillAt(now, m_odomSample);
    m_odomPose[0] = m_odomSample.x;
    m_odomPose[1] = m_odomSample.y;
    m_odomPose[2] = m_odomSample.theta;
    m_odomPosePub.set(m_odomPose);
  }

  private void onPose(VisionPoseReceiver.PoseView pose, int index) {
    applyPose(pose.getTimestamp(), pose.getX(), pose.getY(), pose.getTheta());
  }

  /** One drained pose. Package-private for tests; otherwise only the drain calls it. */
  void applyPose(double ts, double x, double y, double theta) {
    if (m_session != null && !m_session.responder().allowsPose(ts)) {
      m_sessionGated++; // not LIVE, or stamped before S: not applied
      return;
    }
    if (m_haveVision && ts <= m_newestTimestamp) {
      m_outOfOrder++;
    } else {
      m_newestTimestamp = ts;
    }
    m_haveVision = true;
    m_posesSeen++;
    m_visionPose[0] = x;
    m_visionPose[1] = y;
    m_visionPose[2] = theta;
  }

  /** @return poses applied so far (the bench's stand-in for the estimator) */
  public long getPosesSeen() {
    return m_posesSeen;
  }

  /** @return poses the session gate did not apply */
  public long getSessionGatedCount() {
    return m_sessionGated;
  }

  /** @return the latest applied pose's x */
  double getLastX() {
    return m_visionPose[0];
  }

  /**
   * Returns how many Stream 2 poses arrived with a timestamp at or before the newest one seen.
   *
   * @return the out-of-order count
   */
  public long getOutOfOrderCount() {
    return m_outOfOrder;
  }
}
