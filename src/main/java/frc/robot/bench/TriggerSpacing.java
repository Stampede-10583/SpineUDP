// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

/**
 * Minimum spacing between camera triggers (D6, Aiden 2026-12-03): a pulse that would come too soon
 * after the previous one is <b>delayed</b> until the minimum has passed, never skipped. So every
 * pulse fired is still recorded, {@code triggerSeq} stays consecutive, and the recorded stamp is
 * the real pulse time.
 *
 * <p>Too-early pulses happen when the periodic thread runs a tick late and the next one on time.
 * The production pulser must follow the same rule. Single-threaded (the pulser thread);
 * allocation-free.
 */
final class TriggerSpacing {
  /** A time source; the pulser passes {@code SpineClock::now}, tests a fake. */
  interface Clock {
    /** @return the current time, s */
    double now();
  }

  private final double m_minIntervalSeconds;
  private double m_lastPulse = Double.NaN;
  private long m_delayed;

  /**
   * @param minIntervalSeconds minimum time between two pulses' stamps; 0 turns the check off
   */
  TriggerSpacing(double minIntervalSeconds) {
    if (!(minIntervalSeconds >= 0.0)) {
      throw new IllegalArgumentException("minIntervalSeconds must be >= 0");
    }
    m_minIntervalSeconds = minIntervalSeconds;
  }

  /**
   * Returns once a pulse is allowed, spinning on {@code clock} if the previous pulse was less than
   * the minimum interval ago. The spin is at most one minimum interval.
   *
   * @param clock the time source
   */
  void awaitSlot(Clock clock) {
    if (m_minIntervalSeconds <= 0.0 || Double.isNaN(m_lastPulse)) {
      return;
    }
    final double due = m_lastPulse + m_minIntervalSeconds;
    if (clock.now() >= due) {
      return;
    }
    m_delayed++;
    while (clock.now() < due) {
      Thread.onSpinWait();
    }
  }

  /**
   * Records the stamp of the pulse just fired.
   *
   * @param stamp the pulse's recorded time, s
   */
  void fired(double stamp) {
    m_lastPulse = stamp;
  }

  /** @return how many pulses were delayed to keep the minimum interval */
  long getDelayedCount() {
    return m_delayed;
  }
}
