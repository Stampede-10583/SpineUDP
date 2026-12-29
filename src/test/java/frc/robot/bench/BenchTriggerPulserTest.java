package frc.robot.bench;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.CallbackStore;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.TriggerTableSender;
import frc.lib.SpineUDP.SpineUDP.VisionLinkProtocol;
import java.nio.ByteBuffer;
import frc.robot.Constants.VisionLinkConstants;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class BenchTriggerPulserTest {
  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  /** A clock that advances a fixed step every time it is read. */
  static final class SteppingClock implements TriggerSpacing.Clock {
    double t;
    final double step;
    int reads;

    SteppingClock(double start, double step) {
      t = start;
      this.step = step;
    }

    @Override
    public double now() {
      reads++;
      double v = t;
      t += step;
      return v;
    }
  }

  /** D6: a pulse due too soon is delayed until the minimum has passed, never skipped. */
  @Test
  void tooEarlyPulseIsDelayedToTheMinimumInterval() {
    TriggerSpacing spacing = new TriggerSpacing(0.015);
    SteppingClock clock = new SteppingClock(10.0, 0.0001);

    spacing.awaitSlot(clock); // first pulse: nothing to wait for
    spacing.fired(10.0);
    assertEquals(0, spacing.getDelayedCount());

    clock.t = 10.005; // the next tick came 5 ms later (the previous one ran late)
    spacing.awaitSlot(clock);
    assertTrue(clock.t >= 10.015, "returned before the minimum interval: " + clock.t);
    assertTrue(clock.t < 10.0153, "spun well past the minimum interval: " + clock.t);
    assertEquals(1, spacing.getDelayedCount());
    spacing.fired(clock.now());

    clock.t = 10.05; // on time: no wait
    int reads = clock.reads;
    spacing.awaitSlot(clock);
    assertEquals(reads + 1, clock.reads);
    assertEquals(1, spacing.getDelayedCount());
  }

  @Test
  void zeroMinimumIntervalNeverWaits() {
    TriggerSpacing spacing = new TriggerSpacing(0.0);
    SteppingClock clock = new SteppingClock(1.0, 0.0001);
    spacing.fired(1.0);
    spacing.awaitSlot(clock);
    assertEquals(0, clock.reads);
    assertEquals(0, spacing.getDelayedCount());
    assertThrows(IllegalArgumentException.class, () -> new TriggerSpacing(-1.0));
    assertThrows(IllegalArgumentException.class, () -> new TriggerSpacing(Double.NaN));
  }

  /**
   * R17-7: with an active-low input the line idles high and each trigger drives it low for the
   * pulse width, then high again. The recorded stamp lies inside the low pulse. Every trigger is
   * recorded, so triggerSeq advances by one per tick.
   */
  @Test
  void activeLowPulseIdlesHighAndGoesLowForThePulseWidth() throws Exception {
    final int channel = 7;
    final double width = 200e-6;
    DIOSim sim = new DIOSim(channel);
    List<Boolean> levels = new ArrayList<>();
    List<Double> times = new ArrayList<>();
    try (TriggerTableSender sender =
            new TriggerTableSender(VisionLinkConstants.kLinkConfig("127.0.0.1"))) {
      BenchTriggerPulser pulser = new BenchTriggerPulser(sender, 60.0, channel, width, true, 0.0);
      assertTrue(sim.getValue(), "an active-low line must idle high");
      try (CallbackStore cb =
          sim.registerValueCallback(
              (name, value) -> {
                levels.add(value.getBoolean());
                times.add(SpineClock.now());
              },
              false)) {
        long seq0 = sender.getRing().getNextTriggerSeq();
        double before = SpineClock.now();
        pulser.tick();
        double after = SpineClock.now();
        assertEquals(List.of(false, true), levels);
        assertTrue(times.get(1) - times.get(0) >= width, "low pulse shorter than its width");
        assertTrue(sim.getValue());
        assertEquals(seq0 + 1, sender.getRing().getNextTriggerSeq());
        ByteBuffer table = VisionLinkProtocol.allocate(VisionLinkProtocol.TRIG_SIZE);
        sender.getRing().writeInto(table, 0, 0);
        assertEquals(seq0, table.getLong(VisionLinkProtocol.trigOffTriggerSeq(0)));
        double stamp = table.getDouble(VisionLinkProtocol.trigOffTimestamp(0));
        assertTrue(stamp >= times.get(0) && stamp <= times.get(1), "stamp outside the low pulse");
        assertTrue(stamp >= before && stamp <= after);

        // Paused: no edge and no trigger.
        pulser.setPaused(true);
        pulser.tick();
        assertEquals(2, levels.size());
        assertEquals(seq0 + 1, sender.getRing().getNextTriggerSeq());
      }
      pulser.stop();
    }
  }

  @Test
  void activeHighLineIdlesLow() throws Exception {
    final int channel = 8;
    DIOSim sim = new DIOSim(channel);
    try (TriggerTableSender sender =
            new TriggerTableSender(VisionLinkConstants.kLinkConfig("127.0.0.1"))) {
      new BenchTriggerPulser(sender, 60.0, channel, 100e-6, false, 0.0);
      assertFalse(sim.getValue());
    }
  }
}
