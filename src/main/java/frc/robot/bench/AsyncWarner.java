// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.Consumer;

/**
 * Hands warning texts from the main loop to a daemon thread that delivers them, so a slow sink
 * never stalls the loop.
 *
 * <p>Why (hardware check 2026-12-14): the first session warning of each robot-program run stalled
 * the main loop for 53-95 ms. {@code DriverStation.reportWarning} always walks the calling
 * thread's stack to fill the message's location field, even with {@code printTrace} false, and the
 * first walk on the roboRIO is slow. A fault must never limit driving (D4), so the walk now happens
 * here.
 *
 * <p>{@link #accept} never blocks. When the queue is full (16 texts, far more than fault changes
 * per second) the text is dropped and counted in {@link #dropped()}.
 */
public final class AsyncWarner implements Consumer<String>, AutoCloseable {
  private static final int kCapacity = 16;

  private final ArrayBlockingQueue<String> m_queue = new ArrayBlockingQueue<>(kCapacity);
  private final AtomicLong m_dropped = new AtomicLong();
  private final AtomicLong m_delivered = new AtomicLong();
  private final Thread m_thread;
  private volatile boolean m_running = true;

  /**
   * @param sink delivers each text, on the warner's own thread (the Driver Station in the robot)
   * @param name the thread name
   */
  public AsyncWarner(Consumer<String> sink, String name) {
    m_thread =
        new Thread(
            () -> {
              while (m_running) {
                try {
                  String text = m_queue.take();
                  sink.accept(text);
                  m_delivered.incrementAndGet();
                } catch (InterruptedException e) {
                  return;
                } catch (RuntimeException e) {
                  // A failing sink must not kill the warner; the next text is tried again.
                }
              }
            },
            name);
    m_thread.setDaemon(true);
    m_thread.start();
  }

  /** Queues a text; never blocks. Main loop. */
  @Override
  public void accept(String text) {
    if (!m_queue.offer(text)) {
      m_dropped.incrementAndGet();
    }
  }

  /** @return texts dropped because the queue was full */
  public long dropped() {
    return m_dropped.get();
  }

  /** @return texts handed to the sink */
  public long delivered() {
    return m_delivered.get();
  }

  /** Stops the thread; texts still queued are not delivered. */
  @Override
  public void close() {
    m_running = false;
    m_thread.interrupt();
    try {
      m_thread.join(1000);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
