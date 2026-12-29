// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import edu.wpi.first.wpilibj.DigitalOutput;
import frc.lib.SpineUDP.SpineUDP.HalPeriodicThread;
import frc.lib.SpineUDP.SpineUDP.SessionStartGate;
import frc.lib.SpineUDP.SpineUDP.SpineClock;
import frc.lib.SpineUDP.SpineUDP.TriggerTableSender;

/**
 * Stream 3 driver for the bench RIO: fires a camera trigger at a fixed rate.
 *
 * <p>Each tick waits, if needed, for the minimum trigger interval ({@link TriggerSpacing}: a
 * too-early pulse is delayed, never skipped), optionally pulses a DIO, then records the trigger at
 * the current controller time. This thread is the <b>only</b> caller of {@link
 * TriggerTableSender#recordTrigger(double)}, as the trigger table's single-writer seqlock
 * requires.
 *
 * <p><b>Never gated on robot enable</b> (R17-5): it runs from {@link #start} to {@link #stop}
 * whatever the robot state. The only pause is the bench-only {@link #setPaused} toggle.
 *
 * <p><b>Polarity</b> (R17-7: the camera trigger is active-low; exposure is the low pulse width plus
 * 14.26 us):
 *
 * <ul>
 *   <li><b>Active-high</b>: the line idles low and the FPGA times a high pulse ({@code
 *       DigitalOutput.pulse}); the call doesn't block.
 *   <li><b>Active-low</b>: the line idles high. The pulser drives it low, stamps, spins on {@link
 *       SpineClock} for the pulse width, and drives it high again. Whether the FPGA pulse can
 *       produce a low pulse from a high idle is UNVERIFIED, so this path doesn't rely on it. The
 *       cost: if the thread is preempted during the spin, the low pulse, and so the exposure, gets
 *       longer. Check the width on a scope before relying on it.
 * </ul>
 *
 * <p>In both cases the stamp is read right after the call that starts the pulse returns, so it is
 * the closer of the two possible reads to the pulse's leading edge (falling for active-low).
 *
 * <p>With the DIO disabled (channel -1) it needs no hardware, so it runs on a bare RIO and in
 * simulation. Allocation-free per tick.
 *
 * <p><b>Session hook</b> (docs/session-handshake.md section 3): with a {@link SessionStartGate}
 * (only when the {@code Spine/sessionEnabled} Preference is on) a tick the gate skips does nothing
 * at all: no pulse, no {@code recordTrigger}, no minimum-interval bookkeeping, so {@code
 * triggerSeq} stays consecutive and the start trigger S comes k + 1 periods after the last pulse.
 * Without a gate (null, the default) the pulser behaves exactly as before.
 */
public final class BenchTriggerPulser {
  private final TriggerTableSender m_sender;
  private final DigitalOutput m_dio;
  private final boolean m_activeLow;
  private final double m_pulseSeconds;
  private final TriggerSpacing m_spacing;
  private final HalPeriodicThread m_thread;
  private final SessionStartGate m_session; // null: no session handshake

  private volatile boolean m_paused;

  /**
   * @param sender the Stream 3 sender to record triggers into
   * @param rateHz trigger rate
   * @param dioChannel DIO channel to pulse, or -1 for none
   * @param pulseSeconds hardware pulse width
   * @param activeLow whether the camera trigger input is active-low (R17-7)
   * @param minIntervalSeconds minimum time between two triggers, 0 for none (D6)
   */
  public BenchTriggerPulser(
      TriggerTableSender sender,
      double rateHz,
      int dioChannel,
      double pulseSeconds,
      boolean activeLow,
      double minIntervalSeconds) {
    this(sender, rateHz, dioChannel, pulseSeconds, activeLow, minIntervalSeconds, null);
  }

  /**
   * @param sender the Stream 3 sender to record triggers into
   * @param rateHz trigger rate
   * @param dioChannel DIO channel to pulse, or -1 for none
   * @param pulseSeconds hardware pulse width
   * @param activeLow whether the camera trigger input is active-low (R17-7)
   * @param minIntervalSeconds minimum time between two triggers, 0 for none (D6)
   * @param session the session handshake's pulser hook, or null for none
   */
  public BenchTriggerPulser(
      TriggerTableSender sender,
      double rateHz,
      int dioChannel,
      double pulseSeconds,
      boolean activeLow,
      double minIntervalSeconds,
      SessionStartGate session) {
    m_sender = sender;
    m_session = session;
    m_dio = dioChannel >= 0 ? new DigitalOutput(dioChannel) : null;
    m_activeLow = activeLow;
    m_pulseSeconds = pulseSeconds;
    m_spacing = new TriggerSpacing(minIntervalSeconds);
    if (m_dio != null) {
      m_dio.set(activeLow); // idle level: high for an active-low input
    }
    m_thread = new HalPeriodicThread("VisionLink-TriggerPulser", 1.0 / rateHz, this::tick, 0);
  }

  /** One trigger. Package-private for tests; otherwise only the pulser thread calls it. */
  void tick() {
    if (m_paused) {
      return; // bench-only: no pulse and no trigger, to exercise the Orin's stall check
    }
    if (m_session != null && m_session.skipTick()) {
      return; // the session start gap: no pulse, no trigger, no spacing update
    }
    m_spacing.awaitSlot(SpineClock::now);
    final double stamp;
    if (m_dio == null) {
      stamp = SpineClock.now();
    } else if (m_activeLow) {
      m_dio.set(false); // leading (falling) edge
      stamp = SpineClock.now();
      final double end = stamp + m_pulseSeconds;
      while (SpineClock.now() < end) {
        Thread.onSpinWait();
      }
      m_dio.set(true);
    } else {
      m_dio.pulse(m_pulseSeconds); // the FPGA starts the pulse at the end of this call
      stamp = SpineClock.now();
    }
    m_spacing.fired(stamp);
    long seq = m_sender.recordTrigger(stamp);
    if (m_session != null) {
      m_session.afterTrigger(seq, stamp); // publishes S only after it fired
    }
  }

  /** Starts pulsing. Idempotent. */
  public void start() {
    m_thread.start();
  }

  /** Stops pulsing. */
  public void stop() {
    m_thread.stop();
  }

  /**
   * Pauses or resumes triggering without stopping the thread. While paused no pulse is fired and
   * no trigger is recorded, so {@code triggerSeq} stays consecutive across the pause. Bench only.
   *
   * @param paused whether to pause
   */
  public void setPaused(boolean paused) {
    m_paused = paused;
  }

  /** @return how many pulses were delayed to keep the minimum trigger interval */
  public long getDelayedPulseCount() {
    return m_spacing.getDelayedCount();
  }

  /**
   * Returns the periodic thread, for its late-tick count.
   *
   * @return the periodic thread
   */
  public HalPeriodicThread getPeriodicThread() {
    return m_thread;
  }
}
