// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.IntegerArraySubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.SpineUDP.SpineUDP.SessionConfig;
import frc.lib.SpineUDP.SpineUDP.SessionResponder;
import frc.lib.SpineUDP.SpineUDP.SessionRows;
import frc.lib.SpineUDP.SpineUDP.SessionStartGate;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import java.util.function.Consumer;

/**
 * The robot program's end of the session handshake over NetworkTables (docs/session-handshake.md
 * sections 3, 6 and 9). Built only when the {@code Spine/sessionEnabled} Preference is on; when it
 * is off nothing here exists, so no session topic is published and nothing changes.
 *
 * <p>Once per robot loop ({@link #periodic()}, called by {@link SpineBenchSubsystem} before it
 * drains Stream 2) it reads {@code /Spine/Session/orin}, steps the {@link SessionResponder} with
 * {@link SpineClock} time, and publishes {@code /Spine/Session/rio} whenever the row changed
 * (send-all, 10 ms period, flushed at once).
 *
 * <p>On every fault change it reports a Driver Station warning and sets a WPILib {@link Alert}
 * with the same text. In the robot program the warning goes through an {@link AsyncWarner}, so
 * {@code DriverStation.reportWarning}'s stack walk runs on its own thread, not in the main loop
 * (hardware check 2026-12-14: the first warning of a run stalled the loop for 53-95 ms). The Alert
 * and the warning texts are exercised once at construction, so their first use is not mid-match. A fault is information only: it never touches driving, odometry, the
 * pulser's enable or Stream 4.
 *
 * <p>Main thread only. The responder allocates nothing; NT's {@code get()} allocates one array
 * per changed node row (about 10 per second), and a warning builds its text once per fault change.
 * No link thread is involved.
 */
public final class SpineSessionClient {
  private static final long[] kWarmFaults = {
    SessionRows.FAULT_NONE, SessionRows.FAULT_FAILURES, SessionRows.FAULT_NO_SESSION,
    SessionRows.FAULT_CAP_REACHED, SessionRows.FAULT_TAVSLAM_NOT_READY, SessionRows.FAULT_RING_FULL,
    SessionRows.FAULT_RING_STALE_CONSUMER, SessionRows.FAULT_RING_VERSION,
    SessionRows.FAULT_RING_STALE_PRODUCER, SessionRows.FAULT_NODE_STALE
  };

  private final SessionResponder m_responder;
  private final NetworkTableInstance m_nt;
  private final IntegerArraySubscriber m_orinSub;
  private final IntegerArrayPublisher m_rioPub;
  private final Alert m_alert;
  private final Consumer<String> m_warn;

  private long m_lastChange = -1;
  private long[] m_orinRow;
  private String m_lastWarning = "";
  private AsyncWarner m_closeWarner;

  /**
   * Builds the client only when the handshake is on.
   *
   * @param enabled the {@code Spine/sessionEnabled} Preference
   * @param nt the NetworkTables instance
   * @return the client, or null when off (then nothing is published and nothing changes)
   */
  public static SpineSessionClient createIfEnabled(boolean enabled, NetworkTableInstance nt) {
    return enabled ? create(nt) : null;
  }

  /**
   * Builds the client with Driver Station warnings and a random session id.
   *
   * @param nt the NetworkTables instance
   * @return the client
   */
  public static SpineSessionClient create(NetworkTableInstance nt) {
    AsyncWarner warner =
        new AsyncWarner(text -> DriverStation.reportWarning(text, false), "SpineSessionWarn");
    SpineSessionClient client =
        new SpineSessionClient(new SessionResponder(SessionConfig.DEFAULT), nt, warner);
    client.m_closeWarner = warner;
    return client;
  }

  /**
   * @param responder the state machine
   * @param nt the NetworkTables instance
   * @param warn receives each fault-change warning (the Driver Station in the robot program)
   */
  public SpineSessionClient(
      SessionResponder responder, NetworkTableInstance nt, Consumer<String> warn) {
    m_responder = responder;
    m_nt = nt;
    m_warn = warn;
    m_orinSub =
        nt.getIntegerArrayTopic(SessionRows.ORIN_TOPIC)
            .subscribe(new long[0], PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
    m_rioPub =
        nt.getIntegerArrayTopic(SessionRows.RIO_TOPIC)
            .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
    m_alert = new Alert("Spine session", Alert.AlertType.kWarning);
    warmUp();
  }

  /**
   * Runs the warning path once without showing anything: builds every warning text, and sets the
   * Alert active then inactive in the same call (dashboards read alerts only in the next
   * SmartDashboard update, so they never see it). Class loading and first-use linking then happen
   * at robot start, not at the first fault.
   */
  private void warmUp() {
    for (long fault : kWarmFaults) {
      warningText(fault, 0, 0);
    }
    m_alert.setText("Spine session");
    m_alert.set(true);
    m_alert.set(false);
  }

  /** One robot loop: read the node row, step the responder, publish, warn on a fault change. */
  public void periodic() {
    // Only fetch the array when it changed (get() allocates a fresh array).
    long change = m_orinSub.getLastChange();
    if (change != m_lastChange) {
      m_lastChange = change;
      m_orinRow = m_orinSub.get();
    }
    m_responder.setEnabledInfo(DriverStation.isEnabled());
    m_responder.update(m_orinRow, SpineClock.now());

    if (m_responder.takeChanged()) {
      m_rioPub.set(m_responder.row());
      m_nt.flush();
    }
    if (m_responder.faultChangedSinceLastCheck()) {
      long fault = m_responder.fault();
      String text = warningText(fault, m_responder.nodeLastReason(), m_responder.nodeFailures());
      m_lastWarning = text;
      m_warn.accept(text);
      m_alert.setText(text);
      m_alert.set(fault != SessionRows.FAULT_NONE);
    }
  }

  /**
   * Builds the operator text for a fault.
   *
   * @param fault the fault code
   * @param lastReason the node's last failure reason
   * @param failures the node's failure count
   * @return the warning text
   */
  static String warningText(long fault, long lastReason, long failures) {
    if (fault == SessionRows.FAULT_NONE) {
      return "Spine session: fault cleared";
    }
    if (fault == SessionRows.FAULT_NODE_STALE) {
      return "Spine session: NODE_STALE (no Spine node heartbeat; poses not applied)";
    }
    return "Spine session: "
        + SessionRows.faultName(fault)
        + " (last reason "
        + SessionRows.reasonName(lastReason)
        + ", failures "
        + failures
        + ")";
  }

  /** @return the responder, for the pose gate */
  public SessionResponder responder() {
    return m_responder;
  }

  /** @return the pulser hook */
  public SessionStartGate pulserHook() {
    return m_responder.pulserHook();
  }

  /** @return true when warnings go through an {@link AsyncWarner} (the robot program), for tests */
  boolean warnsAsync() {
    return m_closeWarner != null;
  }

  /** @return the Alert, for tests */
  Alert alert() {
    return m_alert;
  }

  /** @return the last warning text, "" before the first */
  String lastWarning() {
    return m_lastWarning;
  }

  /** Releases the topics, the Alert and the warning thread. */
  public void close() {
    m_orinSub.close();
    m_rioPub.close();
    m_alert.close();
    if (m_closeWarner != null) {
      m_closeWarner.close();
    }
  }
}
