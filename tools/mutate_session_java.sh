#!/usr/bin/env bash
# Mutation proof for the Java side of the session handshake (docs/session-handshake.md).
#
# Copies the Gradle project (sources, wrapper, build files; not ros_ws, not build/) into a scratch
# directory, checks that the session tests pass there unmutated, then for each mutation restores
# the pristine sources, applies ONE exact-text replacement to the copy, runs only the session test
# classes, and reports KILLED (a test failed) or SURVIVED (all passed). A mutation that does not
# compile, or whose old text is not found exactly once, is reported as ERROR. The real source tree
# is never modified.
#
# Usage: tools/mutate_session_java.sh [scratch_dir]
#   JAVA_HOME     JDK 17 for Gradle (default: ~/.local/jdk-17, else ~/wpilib/2026/jdk)
#   GRADLE_FLAGS  extra Gradle flags (default: --offline)
#   ONLY          comma-separated mutation ids to run (default: all)
#   MUTANT_TIMEOUT_S  per-mutant Gradle time limit (default 600); a timeout is an ERROR
# Exit status: 0 only if every mutation was KILLED.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRATCH="${1:-$(mktemp -d "${TMPDIR:-/tmp}/mutate_session_java.XXXXXX")}"
SCRATCH="$(mkdir -p "$SCRATCH" && cd "$SCRATCH" && pwd)"
if [[ -z "${JAVA_HOME:-}" ]]; then
  if [[ -x "$HOME/.local/jdk-17/bin/java" ]]; then
    JAVA_HOME="$HOME/.local/jdk-17"
  else
    JAVA_HOME="$HOME/wpilib/2026/jdk"
  fi
fi
export JAVA_HOME
export GRADLE_FLAGS="${GRADLE_FLAGS:---offline}"
export ONLY="${ONLY:-}"

PROJ="$SCRATCH/proj"
PRISTINE="$SCRATCH/pristine"
rm -rf "$PROJ" "$PRISTINE"
mkdir -p "$PROJ"
for f in build.gradle settings.gradle gradlew gradle vendordeps .wpilib src; do
  if [[ -e "$ROOT/$f" ]]; then
    cp -a "$ROOT/$f" "$PROJ/"
  fi
done
cp -a "$PROJ/src" "$PRISTINE"
echo "project copy: $PROJ"
echo "JAVA_HOME:    $JAVA_HOME"

python3 - "$PROJ" "$PRISTINE" <<'PYEOF'
import glob, os, shutil, subprocess, sys
import xml.etree.ElementTree as ET

proj, pristine = sys.argv[1], sys.argv[2]
L = "src/main/java/frc/lib/SpineUDP/SpineUDP.java"
P = "src/main/java/frc/robot/bench/BenchTriggerPulser.java"
B = "src/main/java/frc/robot/bench/SpineBenchSubsystem.java"
C = "src/main/java/frc/robot/bench/SpineSessionClient.java"
K = "src/main/java/frc/robot/Constants.java"
R = "SessionResponderTest."
S = "SpineSessionClientTest."

# (id, file, targeted test(s), old text (must occur exactly once), new text)
MUTATIONS = [
    (1, L, R + "normalStartSkipsTwoAnswersAfterSThenGoesLive",
     "m_skipsLeft = m_k; // a new gap", "m_skipsLeft = m_k - 1; // a new gap"),
    (2, L, R + "rearmDuringGapKeepsExactlyKSkipsAndAnswersNewest",
     "if (m_currentToken == 0) {\n          m_skipsLeft = m_k;",
     "if (true) {\n          m_skipsLeft = m_k;"),
    (3, L, R + "handoffIsPublishedOnceForS",
     "Double.doubleToRawLongBits(stamp));\n        m_currentToken = 0;",
     "Double.doubleToRawLongBits(stamp));"),
    (4, L, R + "normalStartSkipsTwoAnswersAfterSThenGoesLive",
     "m_handoff.publish(m_currentToken, triggerSeq, Double.doubleToRawLongBits(stamp));",
     "m_handoff.publish(m_currentToken, triggerSeq, Double.doubleToRawLongBits(stamp) + 1);"),
    (5, L, R + "seqlockHandoffNeverTears",
     "if ((long) VERSION.getOpaque(this) == v1) {\n          dst[0] = token;",
     "if (true) {\n          dst[0] = token;"),
    (6, L, R + "seqlockHandoffNeverTears",
     "VERSION.setOpaque(this, v + 1); // odd: write in progress\n      VarHandle.storeStoreFence();\n      TOKEN",
     "VarHandle.storeStoreFence();\n      TOKEN"),
    (7, L, R + "firstNodeRowOnlySeeds",
     "m_nodeSeen = true; // the first row only seeds",
     "m_nodeSeen = true; m_nodeFreshEver = true; m_nodeHbChangedAt = now;"),
    (8, L, R + "duplicatedNodeRowDoesNotRefresh",
     "} else if (hb != m_nodeHb) {", "} else if (true) {"),
    (9, L, R + "duplicatedNodeRowDoesNotRefresh",
     "now - m_nodeHbChangedAt < m_cfg.timeoutSeconds();",
     "now - m_nodeHbChangedAt < m_cfg.timeoutSeconds() * 2;"),
    (10, L, R + "staleNodeMovesLiveToLostAndOthersToWaitOrin",
     "m_state = SessionRows.RIO_LOST;", "m_state = SessionRows.RIO_WAIT_ORIN;"),
    (11, L, R + "staleNodeMovesLiveToLostAndOthersToWaitOrin, " + R + "staleHandoffTokenIsIgnored",
     "} else if (m_state == SessionRows.RIO_GAP_PENDING) {", "} else if (false) {"),
    (12, L, R + "staleNodeMovesLiveToLostAndOthersToWaitOrin",
     "if (m_state == SessionRows.RIO_LOST) {\n          m_state = SessionRows.RIO_WAIT_ORIN;",
     "if (false) {\n          m_state = SessionRows.RIO_WAIT_ORIN;"),
    (13, L, R + "handoffForAnOlderTokenDoesNotAnswerTheNewRequest",
     "m_scratch[0] == m_pendingToken", "true"),
    (14, L, R + "nodeRestartMidLiveIsAnsweredAgain",
     "(reqN != m_lastReqN || sid != m_lastReqSid)", "(reqN != m_lastReqN)"),
    (15, L, R + "requestNeedsRequestingStatePositiveNAndAnId",
     "nodeState == SessionRows.NODE_REQUESTING\n", "true\n"),
    (16, L, R + "requestNeedsRequestingStatePositiveNAndAnId",
     "&& reqN > 0\n", "&& reqN >= 0\n"),
    (17, L, R + "requestNeedsRequestingStatePositiveNAndAnId",
     "                && sid != 0\n", ""),
    (18, L, R + "answerCapRefusesTheSeventhRequestInAMinute",
     "if (answerAllowed(now)) {", "if (true) {"),
    (19, L, R + "answerCapRefusesTheSeventhRequestInAMinute",
     "} else if (reqN != m_lastRefusedN || sid != m_lastRefusedSid) {", "} else if (true) {"),
    (20, L, R + "answerCapRefusesTheSeventhRequestInAMinute",
     "          count++;", "          count += 2;"),
    (21, L, R + "liveRequiresAnExactMatch",
     "nodeState == SessionRows.NODE_LIVE\n", "true\n"),
    (22, L, R + "liveRequiresAnExactMatch, " + R + "staleEchoDoesNotKeepLive",
     "\n                  && orinRow[SessionRows.ORIN_ECHO_RIO_SID] == m_rioSid", ""),
    (23, L, R + "liveRequiresAnExactMatch",
     "\n                  && sid == m_echoSid", ""),
    (24, L, R + "liveRequiresAnExactMatch",
     "\n                  && reqN == m_ansN", ""),
    (25, L, R + "liveRequiresAnExactMatch",
     "\n                  && orinRow[SessionRows.ORIN_LIVE_START_SEQ] == m_startSeq", ""),
    (26, L, R + "liveRequiresAnExactMatch",
     "\n                  && orinRow[SessionRows.ORIN_LIVE_START_BITS] == m_startBits", ""),
    (27, L, R + "nodeEndingTheSessionLeavesLive",
     "m_state = SessionRows.RIO_WAIT_ORIN; // the node ended this session", "// mutated"),
    (28, L, R + "allowsPoseOnlyWhenLiveAndAtOrAfterS",
     "timestamp >= m_startStamp", "timestamp > m_startStamp"),
    (29, L, R + "allowsPoseOnlyWhenLiveAndAtOrAfterS",
     "return m_state == SessionRows.RIO_LIVE && timestamp", "return timestamp"),
    (30, L, R + "faultMirrorsTheNodeAndRaisesNodeStale",
     "now - staleSince >= m_cfg.faultSeconds()", "now - staleSince >= 2 * m_cfg.faultSeconds()"),
    (31, L, R + "faultMirrorsTheNodeAndRaisesNodeStale",
     "? m_nodeHbChangedAt : m_firstNow;", "? m_nodeHbChangedAt : now;"),
    (32, L, R + "faultMirrorsTheNodeAndRaisesNodeStale",
     ": m_nodeFault;", ": SessionRows.FAULT_NONE;"),
    (33, L, R + "faultMirrorsTheNodeAndRaisesNodeStale, " + S + "faultChangeReportsAWarningAndSetsTheAlert",
     "m_fault = fault;\n        m_faultChanged = true;", "m_fault = fault;"),
    (34, L, R + "heartbeatTicksOnTheGridWithoutBurst",
     "        m_hb++;", "        m_hb += 2;"),
    (35, L, R + "heartbeatTicksOnTheGridWithoutBurst",
     "? now + hbPeriod : m_nextHb + hbPeriod;", "? m_nextHb + hbPeriod : m_nextHb + hbPeriod;"),
    (36, L, R + "clockGoingBackwardsIsNoTimePassing",
     "now = m_lastNow; // never a negative duration", "// mutated"),
    (37, L, R + "staleEchoDoesNotKeepLive",
     "if (m_echoSid != 0 && orinRow[SessionRows.ORIN_SID] == m_echoSid) {", "if (m_echoSid != 0) {"),
    (38, L, R + "normalStartSkipsTwoAnswersAfterSThenGoesLive",
     "m_echoSid = m_pendingSid;", "m_echoSid = m_pendingSid + 1;"),
    (39, L, R + "rowChangeFlagIsOneShot",
     "boolean c = m_changed;\n      m_changed = false;", "boolean c = m_changed;"),
    (40, L, R + "enabledIsInformationOnly",
     "m_enabled ? 1 : 0", "1"),
    (41, L, R + "invalidRowsAreAbsent",
     "\n              && orinRow[SessionRows.ORIN_VERSION] == SessionRows.VERSION;", ";"),
    (42, L, R + "invalidRowsAreAbsent",
     "orinRow.length >= SessionRows.ORIN_LENGTH", "orinRow.length >= SessionRows.ORIN_LENGTH - 1"),
    (43, L, R + "configValidationAndNames",
     "if (answerCap < 1 || answerCap > 64)", "if (answerCap < 0 || answerCap > 64)"),
    (44, L, R + "configValidationAndNames",
     "code >= 0 && code < kReasonNames.length", "code < kReasonNames.length"),
    (45, L, R + "configValidationAndNames",
     'return "NODE_STALE";', 'return "UNKNOWN";'),
    (46, L, R + "normalStartSkipsTwoAnswersAfterSThenGoesLive (answer before S)",
     "        m_currentToken = armed;\n",
     "        m_currentToken = armed;\n        m_handoff.publish(armed, 0, 0);\n"),
    (47, L, R + "normalStartSkipsTwoAnswersAfterSThenGoesLive",
     "m_echoHb = valid && orinRow[SessionRows.ORIN_SID] == m_pendingSid ? m_nodeHb : 0;",
     "m_echoHb = 0;"),
    (48, P, S + "pulserSkipsTwoThenFiresSWithConsecutiveTriggerSeq",
     "      return; // the session start gap: no pulse, no trigger, no spacing update", "      ;"),
    (49, P, S + "pulserSkipsTwoThenFiresSWithConsecutiveTriggerSeq (D6 on skipped ticks)",
     "    if (m_session != null && m_session.skipTick()) {\n"
     "      return; // the session start gap: no pulse, no trigger, no spacing update\n"
     "    }\n"
     "    m_spacing.awaitSlot(SpineClock::now);\n",
     "    m_spacing.awaitSlot(SpineClock::now);\n"
     "    if (m_session != null && m_session.skipTick()) {\n"
     "      return; // the session start gap: no pulse, no trigger, no spacing update\n"
     "    }\n"),
    (50, P, S + "sessionEnabledAnswersOverNtAndGatesPosesUntilLive",
     "      m_session.afterTrigger(seq, stamp); // publishes S only after it fired\n", ""),
    (51, B, S + "sessionEnabledAnswersOverNtAndGatesPosesUntilLive",
     "if (m_session != null && !m_session.responder().allowsPose(ts)) {", "if (false) {"),
    (52, B, S + "sessionDisabledKeepsTheBenchExactlyAsToday",
     "if (m_session != null && !m_session.responder().allowsPose(ts)) {",
     "if (m_session == null || !m_session.responder().allowsPose(ts)) {"),
    (53, B, S + "sessionDisabledKeepsTheBenchExactlyAsToday",
     'session != null ? table.getIntegerTopic("poseSessionGated").publish() : null;',
     'table.getIntegerTopic("poseSessionGated").publish();'),
    (54, B, S + "sessionEnabledAnswersOverNtAndGatesPosesUntilLive",
     "      m_session.periodic();\n", ""),
    (55, C, S + "sessionEnabledAnswersOverNtAndGatesPosesUntilLive",
     "      m_rioPub.set(m_responder.row());\n", ""),
    (56, C, S + "faultChangeReportsAWarningAndSetsTheAlert",
     "m_alert.set(fault != SessionRows.FAULT_NONE);", "m_alert.set(true);"),
    (57, C, S + "faultChangeReportsAWarningAndSetsTheAlert",
     "      m_warn.accept(text);\n", ""),
    (58, C, S + "sessionDisabledKeepsTheBenchExactlyAsToday",
     "return enabled ? create(nt) : null;", "return create(nt);"),
    (59, C, S + "sessionEnabledAnswersOverNtAndGatesPosesUntilLive",
     "      m_orinRow = m_orinSub.get();\n", ""),
    (60, K, S + "sessionDisabledKeepsTheBenchExactlyAsToday",
     "Preferences.initBoolean(kSessionEnabledPrefKey, false);",
     "Preferences.initBoolean(kSessionEnabledPrefKey, true);"),
    (61, L, S + "sessionFaultDoesNotStopTriggersOdometryOrStream4 (gap never ends)",
     "        m_skipsLeft--;\n", ""),
    (62, L, S + "pulserHookDoesNotAllocate, " + R + "responderAndHookDoNotAllocate",
     "      long armed = m_armedToken;\n",
     "      long armed = m_armedToken;\n      if (Long.toString(armed).length() > 100) {\n        return true;\n      }\n"),
    (63, L, R + "faultWhileLiveDoesNotCloseTheGate",
     "return m_state == SessionRows.RIO_LIVE && timestamp",
     "return m_state == SessionRows.RIO_LIVE && m_fault == 0 && timestamp"),
    (64, L, R + "enabledIsInformationOnly (gate reads enabled)",
     "return m_state == SessionRows.RIO_LIVE && timestamp",
     "return m_state == SessionRows.RIO_LIVE && m_enabled && timestamp"),
]

TIMEOUT_S = int(os.environ.get("MUTANT_TIMEOUT_S", "600"))
only = {int(x) for x in os.environ.get("ONLY", "").split(",") if x.strip()}
flags = os.environ.get("GRADLE_FLAGS", "").split()
cmd = ["bash", "./gradlew", "test", *flags,
       "--tests", "frc.lib.SpineUDP.SessionResponderTest",
       "--tests", "frc.robot.bench.SpineSessionClientTest"]


def restore():
    shutil.rmtree(os.path.join(proj, "src"))
    shutil.copytree(pristine, os.path.join(proj, "src"))


def failing_tests():
    names = []
    for x in glob.glob(os.path.join(proj, "build/test-results/test/*.xml")):
        root = ET.parse(x).getroot()
        cls = root.get("name").rsplit(".", 1)[-1]
        for case in root.iter("testcase"):
            if case.find("failure") is not None or case.find("error") is not None:
                names.append(cls + "." + case.get("name").rstrip("()"))
    return sorted(names)


def run():
    shutil.rmtree(os.path.join(proj, "build/test-results"), ignore_errors=True)
    try:
        p = subprocess.run(cmd, cwd=proj, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           text=True, timeout=TIMEOUT_S)
    except subprocess.TimeoutExpired as e:
        # A hung test is a test bug (unbounded loop): reported as ERROR, never as KILLED.
        subprocess.run(["bash", "./gradlew", "--stop"], cwd=proj,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return "TIMEOUT", (e.stdout or "") if isinstance(e.stdout, str) else ""
    out = p.stdout
    if p.returncode == 0:
        return "PASS", out
    if "compileJava" in out and "FAILED" in out and "Compilation failed" in out:
        return "COMPILE", out
    if "There were failing tests" in out or "FAILED" in out:
        return "FAIL", out
    return "OTHER", out


restore()
status, out = run()
if status != "PASS":
    print(out[-4000:])
    print("baseline: the session tests do not pass unmutated; aborting")
    sys.exit(2)
print("baseline: session tests pass unmutated")

results = []
for mid, rel, target, old, new in MUTATIONS:
    if only and mid not in only:
        continue
    restore()
    path = os.path.join(proj, rel)
    with open(path, encoding="ascii") as f:
        src = f.read()
    n = src.count(old)
    if n != 1:
        results.append((mid, rel, target, "ERROR (old text found %d times)" % n, []))
        print("%2d ERROR old text found %d times" % (mid, n), flush=True)
        continue
    with open(path, "w", encoding="ascii") as f:
        f.write(src.replace(old, new))
    status, out = run()
    verdict = {"FAIL": "KILLED", "PASS": "SURVIVED"}.get(status, "ERROR (%s)" % status)
    if verdict.startswith("ERROR"):
        print(out[-2000:])
    failed = failing_tests() if verdict == "KILLED" else []
    hit = any(t.split(" ")[0].rstrip(",") in failed for t in target.split(", "))
    results.append((mid, rel, target, verdict, failed))
    print("%2d %-8s target %s; failed: %s%s" % (
        mid, verdict, target, ", ".join(failed) or "-",
        "" if hit or verdict != "KILLED" else "  (NOTE: target test not among them)"), flush=True)
restore()

print("\n| # | file | targeted test | result | tests that failed |\n|---|---|---|---|---|")
for mid, rel, target, verdict, failed in results:
    print("| %d | %s | %s | %s | %s |" % (
        mid, os.path.basename(rel), target, verdict, ", ".join(failed) or "-"))
bad = [r for r in results if r[3] != "KILLED"]
print("\n%d mutations, %d killed, %d not killed" % (len(results), len(results) - len(bad), len(bad)))
sys.exit(1 if bad else 0)
PYEOF
