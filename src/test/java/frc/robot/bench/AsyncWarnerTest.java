// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.bench;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

/**
 * The warning hand-off (hardware check 2026-12-14): the main loop never waits for the Driver
 * Station call, texts arrive in order, and a full queue drops and counts instead of blocking.
 */
class AsyncWarnerTest {

  /** A sink that blocks (as a slow first reportWarning does) never stalls accept(). */
  @Test
  void acceptNeverBlocksOnASlowSink() throws Exception {
    CountDownLatch release = new CountDownLatch(1);
    List<String> got = new CopyOnWriteArrayList<>();
    try (AsyncWarner w =
        new AsyncWarner(
            t -> {
              try {
                release.await(5, TimeUnit.SECONDS);
              } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
              }
              got.add(t);
            },
            "test-warn")) {
      long t0 = System.nanoTime();
      for (int i = 0; i < 40; i++) {
        w.accept("w" + i);
      }
      long elapsedMs = (System.nanoTime() - t0) / 1_000_000;
      assertTrue(elapsedMs < 50, "accept() waited " + elapsedMs + " ms on a blocked sink");
      assertTrue(w.dropped() > 0, "a full queue must drop and count");
      release.countDown();
      long deadline = System.nanoTime() + 5_000_000_000L;
      while (w.delivered() + w.dropped() < 40 && System.nanoTime() < deadline) {
        Thread.sleep(5);
      }
      assertEquals(40, w.delivered() + w.dropped());
      assertEquals("w0", got.get(0));
      for (int i = 1; i < got.size(); i++) {
        int prev = Integer.parseInt(got.get(i - 1).substring(1));
        int cur = Integer.parseInt(got.get(i).substring(1));
        assertTrue(cur > prev, "texts out of order");
      }
    }
  }

  /** Texts run on the warner's thread, not the caller's. */
  @Test
  void sinkRunsOffTheCallingThread() throws Exception {
    CountDownLatch done = new CountDownLatch(1);
    Thread[] seen = new Thread[1];
    try (AsyncWarner w =
        new AsyncWarner(
            t -> {
              seen[0] = Thread.currentThread();
              done.countDown();
            },
            "test-warn2")) {
      w.accept("x");
      assertTrue(done.await(2, TimeUnit.SECONDS));
      assertTrue(seen[0] != Thread.currentThread());
      assertTrue(seen[0].isDaemon());
    }
  }

  /** A sink that throws does not stop later texts. */
  @Test
  void aFailingSinkDoesNotKillTheThread() throws Exception {
    CountDownLatch done = new CountDownLatch(1);
    try (AsyncWarner w =
        new AsyncWarner(
            t -> {
              if (t.equals("bad")) {
                throw new IllegalStateException("sink failed");
              }
              done.countDown();
            },
            "test-warn3")) {
      w.accept("bad");
      w.accept("good");
      assertTrue(done.await(2, TimeUnit.SECONDS));
    }
  }
}
