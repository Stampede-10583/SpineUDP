package frc.robot.bench;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.IntegerArraySubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Preferences;
import frc.lib.SpineUDP.SpineUDP.OdometrySender;
import frc.lib.SpineUDP.SpineUDP.SessionConfig;
import frc.lib.SpineUDP.SpineUDP.SessionResponder;
import frc.lib.SpineUDP.SpineUDP.SessionRows;
import frc.lib.SpineUDP.SpineUDP.SessionStartGate;
import frc.lib.SpineUDP.SpineUDP.TriggerTableSender;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;
import frc.lib.SpineUDP.SpineUDP.VisionPoseReceiver;
import frc.robot.Constants.VisionLinkConstants;
import java.net.InetSocketAddress;
import java.nio.ByteBuffer;
import java.nio.channels.DatagramChannel;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** The bench end of the session handshake: pulser hook, NT client, pose gate, and the off switch. */
class SpineSessionClientTest {
  private static final long kOrinSid = 0x77L;
  private static final String kStats = "SessionTestStats";

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  private static TriggerTableSender newSender() throws Exception {
    return new TriggerTableSender(VisionLinkConstants.kLinkConfig("127.0.0.1"));
  }

  private static long[] nodeRow(long hb, long state, long reqN) {
    long[] row = new long[SessionRows.ORIN_LENGTH];
    row[SessionRows.ORIN_VERSION] = 1;
    row[SessionRows.ORIN_SID] = kOrinSid;
    row[SessionRows.ORIN_HB] = hb;
    row[SessionRows.ORIN_STATE] = state;
    row[SessionRows.ORIN_REQ_N] = reqN;
    row[SessionRows.ORIN_LIVE_START_SEQ] = -1;
    return row;
  }

  /**
   * Spine/sessionEnabled false (the default): no client, no session topic, the pulser never skips,
   * every pose is applied and no poseSessionGated topic exists. Enabled, the client publishes.
   */
  @Test
  void sessionDisabledKeepsTheBenchExactlyAsToday() throws Exception {
    Preferences.remove(VisionLinkConstants.kSessionEnabledPrefKey);
    assertFalse(VisionLinkConstants.sessionEnabled(), "the default must be off");
    assertTrue(Preferences.containsKey(VisionLinkConstants.kSessionEnabledPrefKey));
    assertFalse(Preferences.getBoolean(VisionLinkConstants.kSessionEnabledPrefKey, true));

    NetworkTableInstance inst = NetworkTableInstance.create();
    try {
      SpineSessionClient off =
          SpineSessionClient.createIfEnabled(VisionLinkConstants.sessionEnabled(), inst);
      assertNull(off);
      assertFalse(inst.getTopic(SessionRows.RIO_TOPIC).exists());
      assertEquals(0, inst.getTopicInfo("/Spine/Session").length);

      SpineSessionClient on = SpineSessionClient.createIfEnabled(true, inst);
      assertNotNull(on);
      assertTrue(on.warnsAsync(), "the robot program must warn off the main loop");
      assertFalse(on.alert().get(), "the warm-up must leave the Alert inactive");
      on.periodic();
      assertTrue(inst.getTopic(SessionRows.RIO_TOPIC).exists(), "contrast: on publishes");
      on.close();
    } finally {
      inst.close();
    }

    try (TriggerTableSender sender = newSender();
        VisionPoseReceiver rx = new VisionPoseReceiver(0, 64, 1 << 16, 1.5, kStats, 1.0)) {
      BenchTriggerPulser pulser = new BenchTriggerPulser(sender, 60.0, -1, 100e-6, true, 0.0, null);
      long seq0 = sender.getRing().getNextTriggerSeq();
      for (int i = 0; i < 10; i++) {
        pulser.tick();
      }
      assertEquals(seq0 + 10, sender.getRing().getNextTriggerSeq(), "no tick skipped");

      SpineBenchSubsystem bench =
          new SpineBenchSubsystem(rx, new SyntheticOdometrySource(), "SessionOffBench", null);
      double[] stamps = {-1.0, 0.0, 5.0, 4.0, Double.NaN, 1e9};
      for (double ts : stamps) {
        bench.applyPose(ts, ts, 2.0, 3.0);
      }
      bench.periodic();
      assertEquals(stamps.length, bench.getPosesSeen(), "every pose applied");
      assertEquals(0, bench.getSessionGatedCount());
      assertFalse(
          NetworkTableInstance.getDefault().getTopic("/SessionOffBench/poseSessionGated").exists());
    }
  }

  /**
   * Enabled, end to end over a local NT instance: request, two skipped ticks, S, the answer on
   * /Spine/Session/rio, LIVE; poses gated until LIVE and before S, and counted.
   */
  @Test
  void sessionEnabledAnswersOverNtAndGatesPosesUntilLive() throws Exception {
    NetworkTableInstance inst = NetworkTableInstance.create();
    IntegerArrayPublisher nodePub = inst.getIntegerArrayTopic(SessionRows.ORIN_TOPIC).publish();
    IntegerArraySubscriber rioSub =
        inst.getIntegerArrayTopic(SessionRows.RIO_TOPIC).subscribe(new long[0]);
    SpineSessionClient client =
        new SpineSessionClient(new SessionResponder(SessionConfig.DEFAULT, 77), inst, w -> {});
    SessionResponder r = client.responder();
    try (TriggerTableSender sender = newSender();
        VisionPoseReceiver rx = new VisionPoseReceiver(0, 64, 1 << 16, 1.5, kStats, 1.0)) {
      SpineBenchSubsystem bench =
          new SpineBenchSubsystem(rx, new SyntheticOdometrySource(), "SessionOnBench", client);
      BenchTriggerPulser pulser =
          new BenchTriggerPulser(sender, 60.0, -1, 100e-6, true, 0.0, client.pulserHook());

      pulser.tick(); // the run's first trigger: a start never uses it as S (S needs an S-1)
      nodePub.set(nodeRow(1, SessionRows.NODE_NOT_READY, 0));
      bench.periodic();
      nodePub.set(nodeRow(2, SessionRows.NODE_REQUESTING, 1));
      bench.periodic();
      assertEquals(SessionRows.RIO_GAP_PENDING, r.state());
      assertEquals(SessionRows.RIO_GAP_PENDING, rioSub.get()[SessionRows.RIO_STATE]);
      assertEquals(r.rioSid(), rioSub.get()[SessionRows.RIO_SID]);

      long seq0 = sender.getRing().getNextTriggerSeq();
      pulser.tick();
      pulser.tick();
      assertEquals(seq0, sender.getRing().getNextTriggerSeq(), "two ticks skipped");
      pulser.tick();
      assertEquals(seq0 + 1, sender.getRing().getNextTriggerSeq());
      ByteBuffer table = VisionLinkProtocol.allocate(VisionLinkProtocol.TRIG_SIZE);
      sender.getRing().writeInto(table, 0, 0);
      double stampS = table.getDouble(VisionLinkProtocol.trigOffTimestamp(0));

      nodePub.set(nodeRow(3, SessionRows.NODE_MATCHING, 1));
      bench.periodic();
      assertEquals(SessionRows.RIO_ANSWERED, r.state());
      long[] rio = rioSub.get();
      assertEquals(1, rio[SessionRows.RIO_ANS_N]);
      assertEquals(seq0, rio[SessionRows.RIO_START_SEQ]);
      assertEquals(Double.doubleToRawLongBits(stampS), rio[SessionRows.RIO_START_BITS]);
      assertEquals(kOrinSid, rio[SessionRows.RIO_ECHO_ORIN_SID]);

      bench.applyPose(stampS, 1.0, 2.0, 3.0);
      assertEquals(0, bench.getPosesSeen(), "applied before LIVE");
      assertEquals(1, bench.getSessionGatedCount());

      long[] live = nodeRow(4, SessionRows.NODE_LIVE, 1);
      live[SessionRows.ORIN_ECHO_RIO_SID] = r.rioSid();
      live[SessionRows.ORIN_LIVE_START_SEQ] = seq0;
      live[SessionRows.ORIN_LIVE_START_BITS] = Double.doubleToRawLongBits(stampS);
      nodePub.set(live);
      bench.periodic();
      assertEquals(SessionRows.RIO_LIVE, r.state());
      assertEquals(SessionRows.RIO_LIVE, rioSub.get()[SessionRows.RIO_STATE]);

      bench.applyPose(stampS, 7.0, 2.0, 3.0);
      assertEquals(1, bench.getPosesSeen());
      assertEquals(7.0, bench.getLastX());
      bench.applyPose(Math.nextDown(stampS), 8.0, 2.0, 3.0);
      assertEquals(1, bench.getPosesSeen(), "a pose before S applied");
      assertEquals(2, bench.getSessionGatedCount());
      bench.periodic();
      try (IntegerSubscriber gated =
          NetworkTableInstance.getDefault()
              .getIntegerTopic("/SessionOnBench/poseSessionGated")
              .subscribe(-1)) {
        assertEquals(2, gated.get());
      }
    } finally {
      client.close();
      nodePub.close();
      rioSub.close();
      inst.close();
    }
  }

  /** Each fault change gives one Driver Station warning and sets the Alert to the same text. */
  @Test
  void faultChangeReportsAWarningAndSetsTheAlert() {
    NetworkTableInstance inst = NetworkTableInstance.create();
    IntegerArrayPublisher nodePub = inst.getIntegerArrayTopic(SessionRows.ORIN_TOPIC).publish();
    List<String> warnings = new ArrayList<>();
    SpineSessionClient client =
        new SpineSessionClient(new SessionResponder(SessionConfig.DEFAULT, 3), inst, warnings::add);
    try {
      assertFalse(client.alert().get(), "the warm-up must leave the Alert inactive");
      assertTrue(warnings.isEmpty(), "the warm-up must not warn");
      nodePub.set(nodeRow(1, SessionRows.NODE_NOT_READY, 0));
      client.periodic();
      long[] row = nodeRow(2, SessionRows.NODE_BACKOFF, 0);
      row[SessionRows.ORIN_FAULT] = SessionRows.FAULT_NO_SESSION;
      row[SessionRows.ORIN_FAILURES] = 3;
      row[SessionRows.ORIN_LAST_REASON] = 8;
      nodePub.set(row);
      client.periodic();
      String text = "Spine session: NO_SESSION (last reason CONFIRM_TIMEOUT, failures 3)";
      assertEquals(List.of(text), warnings);
      Alert alert = client.alert();
      assertTrue(alert.get());
      assertEquals(text, alert.getText());
      assertEquals(Alert.AlertType.kWarning, alert.getType());

      row[SessionRows.ORIN_HB] = 3; // same fault again: no new warning
      nodePub.set(row);
      client.periodic();
      assertEquals(1, warnings.size());

      row[SessionRows.ORIN_HB] = 4;
      row[SessionRows.ORIN_FAULT] = SessionRows.FAULT_NONE;
      nodePub.set(row);
      client.periodic();
      assertEquals(2, warnings.size());
      assertEquals("Spine session: fault cleared", warnings.get(1));
      assertFalse(alert.get());
      assertTrue(
          SpineSessionClient.warningText(SessionRows.FAULT_NODE_STALE, 0, 0).contains("NODE_STALE"));
    } finally {
      client.close();
      nodePub.close();
      inst.close();
    }
  }

  /**
   * The pulser skips exactly k = 2 ticks, then fires S; triggerSeq stays consecutive and a skipped
   * tick does no minimum-interval (D6) bookkeeping.
   */
  @Test
  void pulserSkipsTwoThenFiresSWithConsecutiveTriggerSeq() throws Exception {
    SessionResponder r = new SessionResponder(SessionConfig.DEFAULT, 5);
    SessionStartGate gate = r.pulserHook();
    try (TriggerTableSender sender = newSender()) {
      BenchTriggerPulser pulser = new BenchTriggerPulser(sender, 60.0, -1, 100e-6, true, 0.005, gate);
      pulser.tick();
      long seq0 = sender.getRing().getNextTriggerSeq() - 1;
      gate.arm();
      pulser.tick();
      pulser.tick();
      assertEquals(seq0 + 1, sender.getRing().getNextTriggerSeq(), "skipped ticks recorded");
      assertEquals(0, pulser.getDelayedPulseCount(), "a skipped tick waited for D6");
      assertEquals(2, gate.getSkippedCount());
      pulser.tick(); // S
      pulser.tick();
      assertEquals(seq0 + 3, sender.getRing().getNextTriggerSeq());
      ByteBuffer table = VisionLinkProtocol.allocate(VisionLinkProtocol.TRIG_SIZE);
      sender.getRing().writeInto(table, 0, 0);
      for (int i = 0; i < 3; i++) {
        assertEquals(seq0 + 2 - i, table.getLong(VisionLinkProtocol.trigOffTriggerSeq(i)));
      }
      assertEquals(2, gate.getSkippedCount());
    }
  }

  /** The pulser tick with the session hook allocates nothing, gaps included. */
  @Test
  void pulserHookDoesNotAllocate() throws Exception {
    com.sun.management.ThreadMXBean mx =
        (com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean();
    mx.setThreadAllocatedMemoryEnabled(true);
    SessionResponder r = new SessionResponder(SessionConfig.DEFAULT, 6);
    SessionStartGate gate = r.pulserHook();
    try (TriggerTableSender sender = newSender()) {
      BenchTriggerPulser pulser = new BenchTriggerPulser(sender, 60.0, -1, 100e-6, true, 0.0, gate);
      for (int k = 0; k < 200_000; k++) {
        if (k % 10 == 0) {
          gate.arm();
        }
        pulser.tick();
      }
      long tid = Thread.currentThread().getId();
      long skipped = gate.getSkippedCount();
      long before = mx.getThreadAllocatedBytes(tid);
      for (int k = 0; k < 100_000; k++) {
        if (k % 10 == 0) {
          gate.arm();
        }
        pulser.tick();
      }
      long delta = mx.getThreadAllocatedBytes(tid) - before;
      assertEquals(0L, delta, "pulser tick allocated " + delta + " B over 100k ticks");
      assertEquals(skipped + 20_000, gate.getSkippedCount());
    }
  }

  /**
   * A session fault never touches the driving path: with NODE_STALE raised, Streams 1 and 4 keep
   * sending and every trigger but the k skipped fires.
   */
  @Test
  void sessionFaultDoesNotStopTriggersOdometryOrStream4() throws Exception {
    SessionResponder r = new SessionResponder(SessionConfig.DEFAULT, 11);
    r.update(null, 0.0);
    r.update(null, 11.0);
    assertEquals(SessionRows.FAULT_NODE_STALE, r.fault());
    try (DatagramChannel sink = DatagramChannel.open().bind(new InetSocketAddress("127.0.0.1", 0));
        TriggerTableSender sender = newSender()) {
      int port = ((InetSocketAddress) sink.getLocalAddress()).getPort();
      try (OdometrySender odom = new OdometrySender("127.0.0.1", port, port, 4, 200, kStats, 1.0)) {
        SyntheticOdometrySource os = new SyntheticOdometrySource();
        odom.start(os, new SyntheticRawOdometrySource(os));
        BenchTriggerPulser pulser =
            new BenchTriggerPulser(sender, 60.0, -1, 100e-6, true, 0.0, r.pulserHook());
        r.pulserHook().arm();
        long seq0 = sender.getRing().getNextTriggerSeq();
        for (int i = 0; i < 20; i++) {
          pulser.tick();
          r.update(null, 11.0 + i * 0.02);
        }
        assertEquals(seq0 + 18, sender.getRing().getNextTriggerSeq(), "triggers stopped");
        long deadline = System.currentTimeMillis() + 3000;
        while ((odom.getSentCount() < 50 || odom.getRawSentCount() < 50)
            && System.currentTimeMillis() < deadline) {
          Thread.sleep(5);
        }
        assertTrue(odom.getSentCount() >= 50, "Stream 1 stopped: " + odom.getSentCount());
        assertTrue(odom.getRawSentCount() >= 50, "Stream 4 stopped: " + odom.getRawSentCount());
        assertEquals(SessionRows.FAULT_NODE_STALE, r.fault());
      }
    }
  }
}
