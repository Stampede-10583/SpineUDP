// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.clocktest;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotBase;
import java.io.File;
import java.io.IOException;
import java.nio.file.Path;

/**
 * Starts the clock test from Preferences, for the bench and the robot project alike.
 *
 * <ul>
 *   <li>{@code Spine/clockTest} (default false): run once at robot-code startup.
 *   <li>{@code Spine/clockTestSeconds} (default 600): how long. Samples every 5 ms.
 *   <li>{@code Spine/clockTestDelaySeconds} (default 0): wait this long after startup first, so the
 *       run begins after warm-up (for example 300).
 * </ul>
 *
 * <p>The CSV goes to the USB drive ({@code /u}) on a roboRIO when one is mounted, otherwise to the
 * operating directory. The report is printed and published as {@code SpineClockTest/report}; {@code
 * SpineClockTest/state} reads {@code running}, then {@code done} with the CSV path.
 */
public final class ClockTestRunner {
  public static final String kEnabledPrefKey = "Spine/clockTest";
  public static final String kSecondsPrefKey = "Spine/clockTestSeconds";
  public static final String kDelayPrefKey = "Spine/clockTestDelaySeconds";
  public static final double kPeriodSeconds = 0.005;

  private ClockTestRunner() {}

  /**
   * @param second the clock to compare with SpineClock
   * @return the running test, or null when the Preference is off
   */
  public static ClockTest startIfEnabled(SecondClock second) {
    return startIfEnabled(second, "");
  }

  /**
   * @param second the clock to compare with SpineClock
   * @param tag added to the CSV name, for example the CAN rate step ("" for none; ASCII, no
   *     spaces)
   * @return the running test, or null when the Preference is off
   */
  public static ClockTest startIfEnabled(SecondClock second, String tag) {
    Preferences.initBoolean(kEnabledPrefKey, false);
    Preferences.initDouble(kDelayPrefKey, 0.0);
    Preferences.initDouble(kSecondsPrefKey, 600.0);
    if (!Preferences.getBoolean(kEnabledPrefKey, false)) {
      return null;
    }
    double seconds = Preferences.getDouble(kSecondsPrefKey, 600.0);
    if (!(seconds >= 1.0 && seconds <= 3600.0)) {
      System.out.println("[ClockTest] " + kSecondsPrefKey + " out of range; using 600");
      seconds = 600.0;
    }
    NetworkTable table = NetworkTableInstance.getDefault().getTable("SpineClockTest");
    StringPublisher state = table.getStringTopic("state").publish();
    StringPublisher report = table.getStringTopic("report").publish();
    state.set("running " + second.name() + " for " + seconds + " s after " + Preferences.getDouble(kDelayPrefKey, 0.0) + " s");
    System.out.println(
        "[ClockTest] against " + second.name() + " for " + seconds + " s, starting after "
            + Preferences.getDouble(kDelayPrefKey, 0.0) + " s");

    double delay = Math.max(0.0, Math.min(3600.0, Preferences.getDouble(kDelayPrefKey, 0.0)));
    ClockTest test = new ClockTest(second, seconds, kPeriodSeconds);
    test.setStartDelaySeconds(delay);
    final Path file =
        outputDir()
            .resolve(
                "spine-clocktest-"
                    + second.name()
                    + (tag.isEmpty() ? "" : "-" + tag)
                    + "-"
                    + System.currentTimeMillis()
                    + ".csv");
    test.start(
        t -> {
          String text = String.valueOf(t.getReport());
          System.out.println("[ClockTest] " + text);
          report.set(text);
          try {
            t.writeCsv(file);
            state.set("done: " + file);
          } catch (IOException e) {
            state.set("done; CSV failed: " + e.getMessage());
          }
        });
    return test;
  }

  private static Path outputDir() {
    File usb = new File("/u");
    if (RobotBase.isReal() && usb.isDirectory() && usb.canWrite()) {
      return usb.toPath();
    }
    return Filesystem.getOperatingDirectory().toPath();
  }
}
