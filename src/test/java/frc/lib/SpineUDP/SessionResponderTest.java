package frc.lib.SpineUDP;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.SpineUDP.SpineUDP.SessionConfig;
import frc.lib.SpineUDP.SpineUDP.SessionResponder;
import frc.lib.SpineUDP.SpineUDP.SessionRows;
import frc.lib.SpineUDP.SpineUDP.SessionStartGate;
import frc.lib.SpineUDP.SpineUDP.SessionStartHandoff;
import frc.lib.SpineUDP.SpineUDP.TriggerRing;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;

/**
 * The controller end of the session handshake, driven with fake time (no clock, no sleeps) and a
 * scripted Spine node row. "Fault" here always means the controller row's fault field.
 */
class SessionResponderTest {
  private static final long kSid = 0x1111L;
  private static final long kSid2 = 0x2222L;
  private static final double kPeriod = 1.0 / 60.0;

  /** A scripted node, a fake pulser (gate + trigger ring) and fake time. */
  static final class Rig {
    final SessionResponder r;
    final TriggerRing ring = new TriggerRing();
    final long[] row = new long[SessionRows.ORIN_LENGTH];
    double t = 100.0;
    double trigT = 100.0;
    long lastSeq = -1;
    double lastStamp = Double.NaN;

    Rig() {
      this(SessionConfig.DEFAULT);
    }

    Rig(SessionConfig cfg) {
      r = new SessionResponder(cfg, 42);
      row[SessionRows.ORIN_VERSION] = 1;
      row[SessionRows.ORIN_SID] = kSid;
      row[SessionRows.ORIN_STATE] = SessionRows.NODE_NOT_READY;
      row[SessionRows.ORIN_LIVE_START_SEQ] = -1;
      tick(); // the run's first trigger: a start never uses it as S (S needs an S-1)
    }

    /** One loop with the node heartbeat raised (a fresh node). */
    void step() {
      row[SessionRows.ORIN_HB]++;
      stepSameHb();
    }

    /** One loop with the node row unchanged (a duplicate). */
    void stepSameHb() {
      r.update(row, t);
      t += 0.02;
    }

    void node(long state, long reqN) {
      row[SessionRows.ORIN_STATE] = state;
      row[SessionRows.ORIN_REQ_N] = reqN;
    }

    /** One pulser tick; returns true if a trigger fired. */
    boolean tick() {
      trigT += kPeriod;
      SessionStartGate gate = r.pulserHook();
      if (gate.skipTick()) {
        return false;
      }
      lastSeq = ring.record(trigT);
      lastStamp = trigT;
      gate.afterTrigger(lastSeq, trigT);
      return true;
    }

    /** Node: seed, then REQUESTING n; responder arms. */
    void request(long n) {
      step();
      node(SessionRows.NODE_REQUESTING, n);
      step();
    }

    /** Ticks until S fires (at most k + 1 ticks), then one loop: ANSWERED. */
    void fireS() {
      int ticks = 1;
      while (!tick()) {
        assertTrue(++ticks <= 3, "S did not fire within k + 1 ticks");
      }
      step();
    }

    void nodeLive() {
      row[SessionRows.ORIN_STATE] = SessionRows.NODE_LIVE;
      row[SessionRows.ORIN_ECHO_RIO_SID] = r.rioSid();
      row[SessionRows.ORIN_LIVE_START_SEQ] = r.startSeq();
      row[SessionRows.ORIN_LIVE_START_BITS] = Double.doubleToRawLongBits(r.startStamp());
      step();
    }

    void goLive(long n) {
      request(n);
      fireS();
      nodeLive();
      assertEquals(SessionRows.RIO_LIVE, r.state());
    }

    long rio(int idx) {
      return r.row()[idx];
    }
  }

  /** Normal start: two ticks skipped, S fired, answer published only after S, then LIVE. */
  @Test
  void normalStartSkipsTwoAnswersAfterSThenGoesLive() {
    Rig g = new Rig();
    g.tick();
    long before = g.lastSeq;
    g.request(1);
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    assertEquals(SessionRows.RIO_GAP_PENDING, g.rio(SessionRows.RIO_STATE));

    assertFalse(g.tick(), "first gap tick must be skipped");
    g.step();
    assertFalse(g.tick(), "second gap tick must be skipped");
    g.step();
    // Not answered before S fired.
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    assertEquals(0, g.rio(SessionRows.RIO_ANS_N));
    assertEquals(-1, g.rio(SessionRows.RIO_START_SEQ));
    assertEquals(2, g.r.pulserHook().getSkippedCount());

    assertTrue(g.tick(), "S fires on the third tick");
    assertEquals(before + 1, g.lastSeq, "triggerSeq stays consecutive over the gap");
    g.step();
    assertEquals(SessionRows.RIO_ANSWERED, g.r.state());
    assertEquals(1, g.rio(SessionRows.RIO_ANS_N));
    assertEquals(g.lastSeq, g.rio(SessionRows.RIO_START_SEQ));
    assertEquals(Double.doubleToRawLongBits(g.lastStamp), g.rio(SessionRows.RIO_START_BITS));
    assertEquals(kSid, g.rio(SessionRows.RIO_ECHO_ORIN_SID));
    assertEquals(g.row[SessionRows.ORIN_HB], g.rio(SessionRows.RIO_ECHO_ORIN_HB));
    assertEquals(2, g.rio(SessionRows.RIO_GAP_K));
    assertEquals(1, g.rio(SessionRows.RIO_VERSION));
    assertEquals(g.r.rioSid(), g.rio(SessionRows.RIO_SID));
    assertNotEquals(0, g.r.rioSid());

    // After S, further ticks fire normally.
    for (int i = 0; i < 5; i++) {
      assertTrue(g.tick());
    }
    assertEquals(g.r.pulserHook().getSkippedCount(), 2);

    g.nodeLive();
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
    assertEquals(SessionRows.RIO_LIVE, g.rio(SessionRows.RIO_STATE));
  }

  /** The start is published once: ticks after S do not republish the handoff. */
  @Test
  void handoffIsPublishedOnceForS() {
    SessionStartHandoff h = new SessionStartHandoff();
    SessionStartGate gate = new SessionStartGate(2, h);
    assertEquals(0, h.version());
    assertFalse(gate.skipTick());
    gate.afterTrigger(6, 1.0); // a trigger before the gap, so S has an S-1
    long token = gate.arm();
    assertTrue(gate.skipTick());
    assertTrue(gate.skipTick());
    assertFalse(gate.skipTick());
    gate.afterTrigger(7, 1.25);
    long v = h.version();
    long[] out = new long[3];
    assertEquals(v, h.read(out));
    assertEquals(token, out[0]);
    assertEquals(7, out[1]);
    assertEquals(Double.doubleToRawLongBits(1.25), out[2]);
    for (int i = 0; i < 10; i++) {
      assertFalse(gate.skipTick());
      gate.afterTrigger(8 + i, 2.0 + i);
    }
    assertEquals(v, h.version(), "no republish after S");
    assertThrows(IllegalArgumentException.class, () -> new SessionStartGate(0, h));
  }

  /**
   * A start armed before the run's first trigger never makes that first trigger S: it fires
   * normally, then the k-tick gap, then S, so the node always finds S-1 to check the gap against.
   */
  @Test
  void startNeverUsesTheRunsFirstTrigger() {
    SessionStartHandoff h = new SessionStartHandoff();
    SessionStartGate gate = new SessionStartGate(2, h);
    long token = gate.arm();
    assertFalse(gate.skipTick(), "no gap before the run has any trigger");
    gate.afterTrigger(0, 0.5);
    assertEquals(0, h.version(), "the first trigger is not S");
    assertTrue(gate.skipTick());
    assertTrue(gate.skipTick());
    assertFalse(gate.skipTick());
    gate.afterTrigger(1, 0.55);
    long[] out = new long[3];
    h.read(out);
    assertEquals(token, out[0]);
    assertEquals(1, out[1], "S is the second trigger, after the gap");
    assertEquals(2, gate.getSkippedCount());
  }

  /** A re-arm during the gap keeps exactly k skips and answers the newest token. */
  @Test
  void rearmDuringGapKeepsExactlyKSkipsAndAnswersNewest() {
    SessionStartHandoff h = new SessionStartHandoff();
    SessionStartGate gate = new SessionStartGate(2, h);
    assertFalse(gate.skipTick());
    gate.afterTrigger(2, 0.25); // a trigger before the gap, so S has an S-1
    gate.arm();
    assertTrue(gate.skipTick());
    long newest = gate.arm();
    assertTrue(gate.skipTick());
    assertFalse(gate.skipTick(), "still exactly two skips");
    gate.afterTrigger(3, 0.5);
    long[] out = new long[3];
    h.read(out);
    assertEquals(newest, out[0]);
    assertEquals(2, gate.getSkippedCount());
  }

  /** The seqlock handoff never yields a torn (token, seq, bits) triple. */
  @Test
  void seqlockHandoffNeverTears() throws Exception {
    SessionStartHandoff h = new SessionStartHandoff();
    AtomicBoolean stop = new AtomicBoolean();
    Thread writer =
        new Thread(
            () -> {
              long k = 1;
              while (!stop.get()) {
                h.publish(k, k * 3 + 1, k * 7 + 2);
                k++;
              }
            });
    writer.start();
    long[] out = new long[3];
    long reads = 0;
    long torn = 0;
    long end = System.nanoTime() + 300_000_000L;
    while (System.nanoTime() < end) {
      long v = h.read(out);
      if (v != 0) {
        reads++;
        if (out[1] != out[0] * 3 + 1 || out[2] != out[0] * 7 + 2) {
          torn++;
        }
        assertEquals(0, v & 1L, "odd version returned");
      }
    }
    stop.set(true);
    writer.join();
    assertTrue(reads > 1000, "reader made too few reads: " + reads);
    assertEquals(0, torn, "torn snapshots out of " + reads);
  }

  /** The first node row only seeds; a second row with a changed heartbeat makes the node fresh. */
  @Test
  void firstNodeRowOnlySeeds() {
    Rig g = new Rig();
    g.node(SessionRows.NODE_REQUESTING, 1);
    g.step(); // first row: seeds only
    assertFalse(g.r.nodeFresh());
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.stepSameHb(); // duplicate: still nothing
    assertFalse(g.r.nodeFresh());
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.step();
    assertTrue(g.r.nodeFresh());
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
  }

  /** A duplicated node row (same heartbeat) never refreshes; after T_to the node is stale. */
  @Test
  void duplicatedNodeRowDoesNotRefresh() {
    Rig g = new Rig();
    g.goLive(1);
    double changed = g.t;
    g.step();
    while (g.t - changed < 0.49) {
      g.stepSameHb();
      assertEquals(SessionRows.RIO_LIVE, g.r.state(), "stale too early at " + (g.t - changed));
    }
    g.t = changed + 0.5000001;
    g.stepSameHb();
    assertFalse(g.r.nodeFresh());
    assertEquals(SessionRows.RIO_LOST, g.r.state());
  }

  /** Node stale: LIVE and ANSWERED go to LOST, GAP_PENDING to WAIT_ORIN; a fresh node leaves LOST. */
  @Test
  void staleNodeMovesLiveToLostAndOthersToWaitOrin() {
    Rig g = new Rig();
    g.goLive(1);
    g.t += 0.6;
    g.r.update(null, g.t); // absent
    assertEquals(SessionRows.RIO_LOST, g.r.state());
    assertEquals(SessionRows.RIO_LOST, g.rio(SessionRows.RIO_STATE));
    assertFalse(g.r.allowsPose(g.r.startStamp()));
    g.step();
    g.step();
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state(), "fresh node leaves LOST");

    Rig a = new Rig();
    a.request(1);
    a.fireS();
    assertEquals(SessionRows.RIO_ANSWERED, a.r.state());
    a.t += 0.6;
    a.stepSameHb();
    assertEquals(SessionRows.RIO_LOST, a.r.state());

    Rig p = new Rig();
    p.request(1);
    assertEquals(SessionRows.RIO_GAP_PENDING, p.r.state());
    p.t += 0.6;
    p.stepSameHb();
    assertEquals(SessionRows.RIO_WAIT_ORIN, p.r.state());
  }

  /**
   * S for request 1 published after request 2 was armed (the pulser was mid-tick) must not answer
   * request 2; request 2 gets its own gap.
   */
  @Test
  void handoffForAnOlderTokenDoesNotAnswerTheNewRequest() {
    Rig g = new Rig();
    g.request(1);
    assertFalse(g.tick());
    assertFalse(g.tick());
    SessionStartGate gate = g.r.pulserHook();
    g.trigT += kPeriod;
    assertFalse(gate.skipTick()); // the pulser decided to fire S for request 1 ...
    g.node(SessionRows.NODE_REQUESTING, 2); // ... while the main loop armed request 2
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    long s1 = g.ring.record(g.trigT);
    gate.afterTrigger(s1, g.trigT); // S for request 1 lands now
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state(), "answered request 2 with request 1's S");
    assertEquals(0, g.rio(SessionRows.RIO_ANS_N));
    assertFalse(g.tick(), "request 2 gets its own gap");
    assertFalse(g.tick());
    g.fireS();
    assertEquals(SessionRows.RIO_ANSWERED, g.r.state());
    assertEquals(2, g.rio(SessionRows.RIO_ANS_N));
    assertEquals(s1 + 1, g.r.startSeq());
  }

  /** An answer that arrives after its request was abandoned (node stale) is ignored. */
  @Test
  void staleHandoffTokenIsIgnored() {
    Rig g = new Rig();
    g.request(1);
    g.t += 0.6;
    g.stepSameHb(); // stale: GAP_PENDING -> WAIT_ORIN, the gap still runs
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.fireS(); // the node is fresh again in this loop, but no request is pending
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    assertEquals(0, g.rio(SessionRows.RIO_ANS_N));

    // A new request: the old token's handoff (already published) must not answer it.
    g.node(SessionRows.NODE_REQUESTING, 2);
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state(), "answered from an old handoff");
    g.fireS();
    assertEquals(SessionRows.RIO_ANSWERED, g.r.state());
    assertEquals(2, g.rio(SessionRows.RIO_ANS_N));
  }

  /** LIVE needs every field: state, echo_rio_sid, orin_sid, req_n, live_start_seq and bits. */
  @Test
  void liveRequiresAnExactMatch() {
    int[] fields = {
      SessionRows.ORIN_STATE,
      SessionRows.ORIN_ECHO_RIO_SID,
      SessionRows.ORIN_SID,
      SessionRows.ORIN_REQ_N,
      SessionRows.ORIN_LIVE_START_SEQ,
      SessionRows.ORIN_LIVE_START_BITS
    };
    for (int f : fields) {
      Rig g = new Rig();
      g.request(1);
      g.fireS();
      g.row[SessionRows.ORIN_STATE] = SessionRows.NODE_LIVE;
      g.row[SessionRows.ORIN_ECHO_RIO_SID] = g.r.rioSid();
      g.row[SessionRows.ORIN_LIVE_START_SEQ] = g.r.startSeq();
      g.row[SessionRows.ORIN_LIVE_START_BITS] = Double.doubleToRawLongBits(g.r.startStamp());
      long good = g.row[f];
      g.row[f] = f == SessionRows.ORIN_STATE ? SessionRows.NODE_CONFIRMING : good + 1;
      g.step();
      assertEquals(SessionRows.RIO_ANSWERED, g.r.state(), "LIVE with field " + f + " wrong");
      g.row[f] = good;
      g.step();
      assertEquals(SessionRows.RIO_LIVE, g.r.state(), "field " + f);
    }
  }

  /** The node ending the session (any state but LIVE for this start) takes the RIO out of LIVE. */
  @Test
  void nodeEndingTheSessionLeavesLive() {
    Rig g = new Rig();
    g.goLive(1);
    g.node(SessionRows.NODE_BACKOFF, 1);
    g.step();
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    assertFalse(g.r.allowsPose(g.r.startStamp() + 1.0));
  }

  /**
   * Node restart mid-LIVE: a new orin_sid with the same req_n 1 is a new request, answered with a
   * new gap and the new id echoed.
   */
  @Test
  void nodeRestartMidLiveIsAnsweredAgain() {
    Rig g = new Rig();
    g.goLive(1);
    long oldS = g.r.startSeq();
    g.row[SessionRows.ORIN_SID] = kSid2;
    g.row[SessionRows.ORIN_HB] = 0; // a new process counts from the start
    g.row[SessionRows.ORIN_ECHO_RIO_SID] = 0;
    g.row[SessionRows.ORIN_LIVE_START_SEQ] = -1;
    g.node(SessionRows.NODE_REQUESTING, 1);
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    assertFalse(g.r.allowsPose(g.r.startStamp() + 1.0));
    g.fireS();
    assertEquals(SessionRows.RIO_ANSWERED, g.r.state());
    assertEquals(kSid2, g.rio(SessionRows.RIO_ECHO_ORIN_SID));
    assertEquals(1, g.rio(SessionRows.RIO_ANS_N));
    assertTrue(g.r.startSeq() > oldS);
    g.nodeLive();
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
  }

  /**
   * Stale echoes: a node row that echoes a previous rio_sid does not make us LIVE, and a row from
   * another orin_sid does not move our echo_orin_hb.
   */
  @Test
  void staleEchoDoesNotKeepLive() {
    Rig g = new Rig();
    g.request(1);
    g.fireS();
    g.row[SessionRows.ORIN_STATE] = SessionRows.NODE_LIVE;
    g.row[SessionRows.ORIN_ECHO_RIO_SID] = g.r.rioSid() ^ 0x5L; // a previous program's id
    g.row[SessionRows.ORIN_LIVE_START_SEQ] = g.r.startSeq();
    g.row[SessionRows.ORIN_LIVE_START_BITS] = Double.doubleToRawLongBits(g.r.startStamp());
    for (int i = 0; i < 10; i++) {
      g.step();
      assertEquals(SessionRows.RIO_ANSWERED, g.r.state());
    }
    long echoHb = g.rio(SessionRows.RIO_ECHO_ORIN_HB);
    assertEquals(g.row[SessionRows.ORIN_HB], echoHb);
    g.row[SessionRows.ORIN_SID] = kSid2; // some other node instance
    g.step();
    g.step();
    assertEquals(echoHb, g.rio(SessionRows.RIO_ECHO_ORIN_HB), "echo followed another orin_sid");
    assertEquals(kSid, g.rio(SessionRows.RIO_ECHO_ORIN_SID));
  }

  /** Layer 3: LIVE and stamp(S) <= ts, bit-exact at S; NaN, early and non-LIVE rejected. */
  @Test
  void allowsPoseOnlyWhenLiveAndAtOrAfterS() {
    Rig g = new Rig();
    g.request(1);
    g.fireS();
    double s = g.r.startStamp();
    assertFalse(g.r.allowsPose(s), "ANSWERED is not LIVE");
    g.nodeLive();
    assertTrue(g.r.allowsPose(s));
    assertTrue(g.r.allowsPose(Math.nextUp(s)));
    assertFalse(g.r.allowsPose(Math.nextDown(s)));
    assertFalse(g.r.allowsPose(Double.NaN));
    assertTrue(Double.isNaN(new SessionResponder(SessionConfig.DEFAULT, 1).startStamp()));
    assertFalse(new SessionResponder(SessionConfig.DEFAULT, 1).allowsPose(1e9));
  }

  /** At most six answers in any 60 s; the seventh is ignored (counted once) until the window frees. */
  @Test
  void answerCapRefusesTheSeventhRequestInAMinute() {
    Rig g = new Rig();
    g.step();
    for (int n = 1; n <= 6; n++) {
      g.node(SessionRows.NODE_REQUESTING, n);
      g.step();
      assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state(), "request " + n);
      g.fireS();
      assertEquals(n, g.rio(SessionRows.RIO_ANS_N));
      g.t += 1.0;
    }
    assertEquals(6, g.rio(SessionRows.RIO_ANSWERS_LAST_MINUTE));
    double firstAnswer = 100.02;
    g.node(SessionRows.NODE_REQUESTING, 7);
    for (int i = 0; i < 20; i++) {
      g.step();
    }
    assertEquals(SessionRows.RIO_ANSWERED, g.r.state(), "seventh request answered");
    assertEquals(6, g.rio(SessionRows.RIO_ANS_N));
    assertEquals(1, g.r.refusedCount(), "a refused request is counted once");
    assertEquals(6, g.r.answerCount());

    g.t = firstAnswer + 60.001;
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
    assertEquals(7, g.r.answerCount());
    assertEquals(6, g.rio(SessionRows.RIO_ANSWERS_LAST_MINUTE));
  }

  /** Only REQUESTING with req_n > 0 and a nonzero orin_sid is a request. */
  @Test
  void requestNeedsRequestingStatePositiveNAndAnId() {
    Rig g = new Rig();
    g.step();
    long[] states = {
      SessionRows.NODE_NOT_READY, SessionRows.NODE_WAIT_RIO, SessionRows.NODE_MATCHING,
      SessionRows.NODE_CONFIRMING, SessionRows.NODE_LIVE, SessionRows.NODE_BACKOFF
    };
    long n = 1;
    for (long s : states) {
      g.node(s, n++);
      g.step();
      assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state(), "armed in node state " + s);
    }
    g.node(SessionRows.NODE_REQUESTING, 0);
    g.step();
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.row[SessionRows.ORIN_SID] = 0;
    g.node(SessionRows.NODE_REQUESTING, 50);
    g.step();
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.row[SessionRows.ORIN_SID] = kSid;
    g.step();
    assertEquals(SessionRows.RIO_GAP_PENDING, g.r.state());
  }

  /** Null, short and wrong-version rows are absent: they neither refresh nor request. */
  @Test
  void invalidRowsAreAbsent() {
    Rig g = new Rig();
    g.node(SessionRows.NODE_REQUESTING, 1);
    g.step();
    g.row[SessionRows.ORIN_VERSION] = 2;
    for (int i = 0; i < 5; i++) {
      g.step();
    }
    assertFalse(g.r.nodeFresh());
    g.row[SessionRows.ORIN_VERSION] = 1;
    long[] shortRow = java.util.Arrays.copyOf(g.row, SessionRows.ORIN_LENGTH - 1);
    shortRow[SessionRows.ORIN_HB] += 7;
    g.r.update(shortRow, g.t);
    assertFalse(g.r.nodeFresh());
    assertEquals(SessionRows.RIO_WAIT_ORIN, g.r.state());
    g.step();
    assertTrue(g.r.nodeFresh());
  }

  /** The heartbeat rises by one per 0.1 s grid; a forward jump adds one and re-anchors. */
  @Test
  void heartbeatTicksOnTheGridWithoutBurst() {
    SessionResponder r = new SessionResponder(SessionConfig.DEFAULT, 3);
    assertEquals(0, r.row()[SessionRows.RIO_HB]);
    double t = 10.0;
    for (int i = 0; i < 50; i++) { // 1 s at 20 ms
      r.update(null, t);
      t += 0.02;
    }
    assertEquals(10, r.row()[SessionRows.RIO_HB]);
    t += 3600.0;
    r.update(null, t);
    assertEquals(11, r.row()[SessionRows.RIO_HB], "a jump adds exactly one");
    r.update(null, t + 0.02);
    r.update(null, t + 0.04);
    assertEquals(11, r.row()[SessionRows.RIO_HB], "no burst after a jump");
    r.update(null, t + 0.1);
    assertEquals(12, r.row()[SessionRows.RIO_HB]);
  }

  /** Time going backwards is treated as no time passing: no negative durations. */
  @Test
  void clockGoingBackwardsIsNoTimePassing() {
    Rig g = new Rig();
    g.goLive(1);
    g.row[SessionRows.ORIN_HB]++;
    g.r.update(g.row, 40.0); // backwards, with a new node heartbeat
    assertEquals(1, g.r.clockBackwardsCount());
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
    g.r.update(g.row, g.t + 0.2); // same heartbeat, 0.2 s after the last real time
    assertEquals(SessionRows.RIO_LIVE, g.r.state(), "a backwards step aged the heartbeat");
  }

  /**
   * Faults: the node's fault code is mirrored from a fresh row; NODE_STALE after 10 s of a stale
   * (or never seen) node; each change flagged once.
   */
  @Test
  void faultMirrorsTheNodeAndRaisesNodeStale() {
    SessionResponder never = new SessionResponder(SessionConfig.DEFAULT, 5);
    never.update(null, 0.0);
    never.update(null, 9.9);
    assertEquals(SessionRows.FAULT_NONE, never.fault());
    assertFalse(never.faultChangedSinceLastCheck());
    never.update(null, 10.0);
    assertEquals(SessionRows.FAULT_NODE_STALE, never.fault(), "never-seen node is a fault");
    assertTrue(never.faultChangedSinceLastCheck());
    assertFalse(never.faultChangedSinceLastCheck(), "flagged once");

    Rig g = new Rig();
    g.step();
    g.row[SessionRows.ORIN_FAULT] = SessionRows.FAULT_NO_SESSION;
    g.row[SessionRows.ORIN_FAILURES] = 3;
    g.row[SessionRows.ORIN_LAST_REASON] = 8;
    double lastFresh = g.t;
    g.step();
    assertEquals(SessionRows.FAULT_NO_SESSION, g.r.fault());
    assertEquals(SessionRows.FAULT_NO_SESSION, g.rio(SessionRows.RIO_FAULT));
    assertEquals(3, g.r.nodeFailures());
    assertEquals(8, g.r.nodeLastReason());
    assertTrue(g.r.faultChangedSinceLastCheck());
    g.t = lastFresh + 9.9;
    g.stepSameHb();
    assertEquals(SessionRows.FAULT_NO_SESSION, g.r.fault(), "last known fault kept while stale");
    assertFalse(g.r.faultChangedSinceLastCheck());
    g.t = lastFresh + 10.0001;
    g.stepSameHb();
    assertEquals(SessionRows.FAULT_NODE_STALE, g.r.fault());
    assertTrue(g.r.faultChangedSinceLastCheck());
    g.row[SessionRows.ORIN_FAULT] = SessionRows.FAULT_NONE;
    g.step();
    assertEquals(SessionRows.FAULT_NONE, g.r.fault(), "a fresh node clears NODE_STALE");
    assertTrue(g.r.faultChangedSinceLastCheck());
  }

  /** A fault while LIVE changes nothing on the pose path. */
  @Test
  void faultWhileLiveDoesNotCloseTheGate() {
    Rig g = new Rig();
    g.goLive(1);
    g.row[SessionRows.ORIN_FAULT] = SessionRows.FAULT_RING_FULL;
    g.step();
    assertEquals(SessionRows.FAULT_RING_FULL, g.r.fault());
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
    assertTrue(g.r.allowsPose(g.r.startStamp()));
  }

  /** takeChanged is true once after a change and false while the row is unchanged. */
  @Test
  void rowChangeFlagIsOneShot() {
    SessionResponder r = new SessionResponder(SessionConfig.DEFAULT, 9);
    assertTrue(r.takeChanged(), "the initial row counts as a change");
    assertFalse(r.takeChanged());
    r.update(null, 1.0); // hb 0 -> 1
    assertTrue(r.takeChanged());
    assertFalse(r.takeChanged());
    r.update(null, 1.02); // same grid slot, nothing else changed
    assertFalse(r.takeChanged());
    r.setEnabledInfo(true);
    r.update(null, 1.04);
    assertTrue(r.takeChanged());
  }

  /** enabled is published as information and read by no gate. */
  @Test
  void enabledIsInformationOnly() {
    Rig g = new Rig();
    g.r.setEnabledInfo(false);
    g.goLive(1);
    assertEquals(0, g.rio(SessionRows.RIO_ENABLED));
    assertTrue(g.r.allowsPose(g.r.startStamp()));
    g.r.setEnabledInfo(true);
    g.step();
    assertEquals(1, g.rio(SessionRows.RIO_ENABLED));
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
    assertTrue(g.r.allowsPose(g.r.startStamp()));
  }

  @Test
  void configValidationAndNames() {
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.0, 0.5, 6, 60, 2, 10));
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.1, 0.1, 6, 60, 2, 10));
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.1, 0.5, 0, 60, 2, 10));
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.1, 0.5, 6, 0, 2, 10));
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.1, 0.5, 6, 60, 0, 10));
    assertThrows(IllegalArgumentException.class, () -> new SessionConfig(0.1, 0.5, 6, 60, 2, 0));
    SessionConfig d = SessionConfig.DEFAULT;
    assertEquals(0.1, d.heartbeatPeriodSeconds());
    assertEquals(0.5, d.timeoutSeconds());
    assertEquals(6, d.answerCap());
    assertEquals(60.0, d.answerCapWindowSeconds());
    assertEquals(2, d.gapK());
    assertEquals(10.0, d.faultSeconds());
    assertEquals("NO_SESSION", SessionRows.faultName(SessionRows.FAULT_NO_SESSION));
    assertEquals("NODE_STALE", SessionRows.faultName(SessionRows.FAULT_NODE_STALE));
    assertEquals("RING_FULL", SessionRows.faultName(10));
    assertEquals("UNKNOWN", SessionRows.faultName(99));
    assertEquals("CONFIRM_TIMEOUT", SessionRows.reasonName(8));
    assertEquals("TAVSLAM_STALE", SessionRows.reasonName(17));
    assertEquals("UNKNOWN", SessionRows.reasonName(-1));
    assertEquals("UNKNOWN", SessionRows.reasonName(18));
    assertNotEquals(
        new SessionResponder(d, 1).rioSid(), new SessionResponder(d, 2).rioSid());
    assertNotEquals(0, new SessionResponder(d).rioSid());
  }

  /** update() and the pulser hook allocate nothing across full start/live/end cycles. */
  @Test
  void responderAndHookDoNotAllocate() {
    com.sun.management.ThreadMXBean mx =
        (com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean();
    mx.setThreadAllocatedMemoryEnabled(true);
    Rig g = new Rig();
    Runnable cycle =
        () -> {
          g.row[SessionRows.ORIN_REQ_N]++;
          g.row[SessionRows.ORIN_STATE] = SessionRows.NODE_REQUESTING;
          g.step();
          int ticks = 1;
          while (!g.tick()) {
            g.step();
            if (++ticks > 3) {
              throw new AssertionError("S did not fire within k + 1 ticks");
            }
          }
          g.step();
          g.row[SessionRows.ORIN_STATE] = SessionRows.NODE_LIVE;
          g.row[SessionRows.ORIN_ECHO_RIO_SID] = g.r.rioSid();
          g.row[SessionRows.ORIN_LIVE_START_SEQ] = g.r.startSeq();
          g.row[SessionRows.ORIN_LIVE_START_BITS] = Double.doubleToRawLongBits(g.r.startStamp());
          for (int i = 0; i < 20; i++) {
            g.step();
            g.tick();
            g.r.allowsPose(g.t);
            g.r.takeChanged();
            g.r.faultChangedSinceLastCheck();
          }
          g.t += 11.0; // past the answer cap's rate
        };
    for (int k = 0; k < 20_000; k++) {
      cycle.run();
    }
    assertEquals(SessionRows.RIO_LIVE, g.r.state());
    long tid = Thread.currentThread().getId();
    long before = mx.getThreadAllocatedBytes(tid);
    for (int k = 0; k < 10_000; k++) {
      cycle.run();
    }
    long delta = mx.getThreadAllocatedBytes(tid) - before;
    assertEquals(0L, delta, "allocated " + delta + " B over 10k session cycles");
  }
}
