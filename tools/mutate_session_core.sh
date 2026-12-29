#!/usr/bin/env bash
# Mutation proof for the session handshake core and its row codecs (session_core.hpp/.cpp,
# session_rows.hpp; tests test_session_core.cpp and test_session_rows.cpp).
#
# For each mutation in the table at the bottom: copy the sources into a scratch dir, apply ONE
# literal replacement (the old text must occur exactly once), build the gtests standalone with
# g++, run them, and report KILLED (some test failed or the run timed out) or SURVIVED. The real
# sources are never modified. Each mutation names the test it targets; the report says whether
# that test was among the failures ("target hit").
#
# Usage: tools/mutate_session_core.sh [-j JOBS] [ID ...]
#   GTEST_LIB  prebuilt static gtest + gtest_main (otherwise built once from /usr/src/googletest)
#   WORK       scratch dir (default: a new mktemp -d dir)
#   CXX        compiler (default g++)
# Exit status: 0 if every mutation was KILLED, 1 otherwise.
set -euo pipefail

SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
REPO="$(cd "$(dirname "$SELF")/.." && pwd)"
PKG="$REPO/ros_ws/src/spine_link"
CXX="${CXX:-g++}"
GTEST_SRC="${GTEST_SRC:-/usr/src/googletest/googletest}"
CXXFLAGS=(-std=c++20 -O1 -w)

# ---------------------------------------------------------------------------------------------
# Worker: one mutation (called through xargs as: $0 --one ID)
# ---------------------------------------------------------------------------------------------
if [[ "${1:-}" == "--one" ]]; then
  id="$2"
  WORK="$3"
  m="$WORK/muts/$id"
  d="$WORK/run/$id"
  rm -rf "$d"
  cp -r "$WORK/base" "$d"
  file="$(cat "$m/file")"
  target="$(cat "$m/target")"
  res="$m/result"
  if ! OLD_FILE="$m/old" NEW_FILE="$m/new" perl -0777 -e '
      local $/; open(my $o, "<", $ENV{OLD_FILE}) or die; my $old = <$o>;
      open(my $n, "<", $ENV{NEW_FILE}) or die; my $new = <$n>;
      my $src = <STDIN>;
      my $count = () = $src =~ /\Q$old\E/g;
      die "pattern count $count\n" if $count != 1;
      $src =~ s/\Q$old\E/$new/;
      print $src;' < "$d/$file" > "$d/$file.mut" 2> "$d/patch.err"; then
    echo "$id|$target|BAD_PATTERN|$(tr '\n' ' ' < "$d/patch.err")" > "$res"
    exit 0
  fi
  mv "$d/$file.mut" "$d/$file"
  inc=(-I"$d/include" -I"$GTEST_SRC/include")
  core_bin=1
  rows_bin=0
  {
    case "$file" in
      src/session_core.cpp)
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/src/session_core.cpp" -o "$d/core.o" ;;
      include/spine_link/session_core.hpp)
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/src/session_core.cpp" -o "$d/core.o" &&
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/test/test_session_core.cpp" -o "$d/tcore.o" ;;
      include/spine_link/session_rows.hpp)
        rows_bin=1
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/src/session_core.cpp" -o "$d/core.o" &&
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/test/test_session_core.cpp" -o "$d/tcore.o" &&
        "$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$d/test/test_session_rows.cpp" -o "$d/trows.o" ;;
      *) echo "unknown file $file" >&2; false ;;
    esac &&
    "$CXX" "$d/tcore.o" "$d/core.o" "$WORK/libgtest_all.a" -lpthread -lrt -o "$d/test_core" &&
    { [[ $rows_bin == 0 ]] ||
      "$CXX" "$d/trows.o" "$WORK/libgtest_all.a" -lpthread -lrt -o "$d/test_rows"; }
  } > "$d/build.log" 2>&1 || { echo "$id|$target|BUILD_FAIL|see $d/build.log" > "$res"; exit 0; }

  status=0
  : > "$d/test.log"
  if [[ $core_bin == 1 ]]; then
    timeout 120 "$d/test_core" >> "$d/test.log" 2>&1 || status=$?
  fi
  if [[ $rows_bin == 1 ]]; then
    timeout 120 "$d/test_rows" >> "$d/test.log" 2>&1 || status=$?
  fi
  failed="$(grep -oE '^\[  FAILED  \] [A-Za-z0-9_]+\.[A-Za-z0-9_]+' "$d/test.log" |
            sed 's/^\[  FAILED  \] //' | sort -u | tr '\n' ' ' || true)"
  if [[ $status == 0 ]]; then
    echo "$id|$target|SURVIVED|" > "$res"
  elif [[ $status == 124 ]]; then
    echo "$id|$target|KILLED|timeout" > "$res"
  else
    hit="target missed"
    [[ " $failed " == *" $target "* ]] && hit="target hit"
    echo "$id|$target|KILLED|$hit; failed: $failed" > "$res"
  fi
  rm -f "$d"/*.o "$d"/test_core "$d"/test_rows
  exit 0
fi

# ---------------------------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------------------------
JOBS="$(nproc 2>/dev/null || echo 4)"
if [[ "${1:-}" == "-j" ]]; then
  JOBS="$2"
  shift 2
fi
ONLY=("$@")
WORK="${WORK:-$(mktemp -d "${TMPDIR:-/tmp}/mutate_session_core.XXXXXX")}"
mkdir -p "$WORK/base/include/spine_link" "$WORK/base/src" "$WORK/base/test" "$WORK/muts" "$WORK/run"
echo "work dir: $WORK"

for f in protocol.hpp session_rows.hpp session_core.hpp; do
  cp "$PKG/include/spine_link/$f" "$WORK/base/include/spine_link/"
done
cp "$PKG/src/session_core.cpp" "$WORK/base/src/"
cp "$PKG/test/test_session_core.cpp" "$PKG/test/test_session_rows.cpp" "$WORK/base/test/"

# gtest (+ gtest_main)
if [[ -n "${GTEST_LIB:-}" && -f "$GTEST_LIB" ]]; then
  cp "$GTEST_LIB" "$WORK/libgtest_all.a"
else
  echo "building gtest from $GTEST_SRC"
  "$CXX" -std=c++20 -O1 -w -I"$GTEST_SRC/include" -I"$GTEST_SRC" \
    -c "$GTEST_SRC/src/gtest-all.cc" -o "$WORK/gtest-all.o"
  "$CXX" -std=c++20 -O1 -w -I"$GTEST_SRC/include" -I"$GTEST_SRC" \
    -c "$GTEST_SRC/src/gtest_main.cc" -o "$WORK/gtest_main.o"
  ar rcs "$WORK/libgtest_all.a" "$WORK/gtest-all.o" "$WORK/gtest_main.o"
fi

# Baseline: the unmutated sources must build and pass, or no result below means anything.
b="$WORK/base"
inc=(-I"$b/include" -I"$GTEST_SRC/include")
"$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$b/src/session_core.cpp" -o "$b/core.o" &
"$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$b/test/test_session_core.cpp" -o "$b/tcore.o" &
"$CXX" "${CXXFLAGS[@]}" "${inc[@]}" -c "$b/test/test_session_rows.cpp" -o "$b/trows.o" &
wait
"$CXX" "$b/tcore.o" "$b/core.o" "$WORK/libgtest_all.a" -lpthread -lrt -o "$b/test_core"
"$CXX" "$b/trows.o" "$WORK/libgtest_all.a" -lpthread -lrt -o "$b/test_rows"
if ! "$b/test_core" > "$WORK/baseline.log" 2>&1 || ! "$b/test_rows" >> "$WORK/baseline.log" 2>&1; then
  echo "BASELINE FAILS: see $WORK/baseline.log" >&2
  exit 2
fi
rm -f "$b/test_core" "$b/test_rows" "$b/trows.o"
echo "baseline: all tests pass"

# Mutation table. Format:
#   @@ ID FILE TARGET-TEST
#   old text (exact, may span lines)
#   ==>
#   new text
perl -e '
  my $dir = shift; local $/; my $all = <STDIN>;
  for my $blk (split /^@@ /m, $all) {
    next unless $blk =~ /\S/;
    my ($hdr, $body) = split /\n/, $blk, 2;
    my ($id, $file, $target) = split " ", $hdr;
    my ($old, $new) = split /^==>\n/m, $body, 2;
    die "bad block $id\n" unless defined $new;
    s/\n\z// for $old, $new;  # chomp is a no-op with $/ undef
    mkdir "$dir/$id";
    for (["file", $file], ["target", $target], ["old", $old], ["new", $new]) {
      open(my $fh, ">", "$dir/$id/$_->[0]") or die; print $fh $_->[1]; close $fh;
    }
  }' "$WORK/muts" <<'MUTATIONS'
@@ M01 src/session_core.cpp SessionCore.NormalStartToLive
    ++counters_.lives;
==>
    (void)0;
@@ M02 src/session_core.cpp SessionCore.FirstRowOfEachSideOnlySeeds
    rio_hb_ = row.hb;
    rio_rise_seen_ = false;
==>
    rio_hb_ = row.hb;
    rio_rise_seen_ = true;
    rio_rise_ns_ = now;
@@ M03 src/session_core.cpp SessionCoreRioRestart.InNotReady
      ++counters_.rio_restarts;
==>
      (void)0;
@@ M04 src/session_core.cpp SessionCoreRioRestart.InWaitRio
  } else if (!rio_known_ || row.rio_sid != rio_sid_) {
==>
  } else if (!rio_known_) {
@@ M05 src/session_core.cpp SessionCoreRioRestart.InRequesting
  orin_sid_ = next_sid();
==>
  if (orin_sid_ == 0) {orin_sid_ = next_sid();}
@@ M06 src/session_core.cpp SessionCoreRioRestart.InMatching
    rio_hb_ = row.hb;
    rio_rise_seen_ = false;
==>
    rio_hb_ = row.hb;
    rio_rise_seen_ = true;
@@ M07 src/session_core.cpp SessionCoreRioRestart.InConfirming
  const bool pending = state_ == State::kConfirming || live;
==>
  const bool pending = state_ == State::kConfirming || live || state_ == State::kWaitRio;
@@ M08 src/session_core.cpp SessionCoreRioRestart.InBackoffKeepsTheDeadline
  if (have_backoff_ && now < backoff_until_ns_) {
==>
  if (false) {
@@ M09 src/session_core.cpp SessionCoreRioRestart.InLiveShortIsAFailure
  if (stable_done_) {
    enter_requesting(now);  // a long session
==>
  if (true) {
    enter_requesting(now);  // a long session
@@ M10 src/session_core.cpp SessionCoreRioRestart.InLiveLongIsNotAFailure
  if (stable_done_) {
    enter_requesting(now);  // a long session
==>
  if (false) {
    enter_requesting(now);  // a long session
@@ M11 src/session_core.cpp SessionCoreTavRestart.InNotReady
      ++counters_.tavslam_restarts;
==>
      (void)0;
@@ M12 src/session_core.cpp SessionCore.NewTavslamInstanceIsARestartEvenWhenItsCounterIsHigher
  } else if (!tav_known_ || row.tavslam_instance != tav_instance_ ||
    row.counter < tav_counter_)
==>
  } else if (!tav_known_ ||
    row.counter < tav_counter_)
@@ M13 src/session_core.cpp SessionCoreTavRestart.InRequesting
    tav_ = row;
    if (restart) {
==>
    tav_ = row;
    if (false) {
@@ M14 src/session_core.cpp SessionCoreTavRestart.InMatching
    tav_counter_ = row.counter;
    tav_rise_seen_ = false;
==>
    tav_counter_ = row.counter;
    tav_rise_seen_ = true;
@@ M15 src/session_core.cpp SessionCoreTavRestart.InConfirming
  s.for_tavslam_instance = tav_instance_;
==>
  s.for_tavslam_instance = 0;
@@ M16 src/session_core.cpp SessionCoreTavRestart.InBackoffKeepsTheDeadline
  have_backoff_ = true;
==>
  have_backoff_ = false;
@@ M17 src/session_core.cpp SessionCoreTavRestart.InLiveShortIsAFailure
        end_live(Reason::kTavslamRestart, now);
==>
        end_live(Reason::kTavslamStale, now);
@@ M18 src/session_core.cpp SessionCoreTavRestart.InLiveLongIsNotAFailure
  stable_done_ = true;
==>
  stable_done_ = false;
@@ M19 src/session_core.cpp SessionCore.DuplicatedRioRowDoesNotRefresh
    if (row.hb > rio_hb_) {
==>
    if (row.hb >= rio_hb_) {
@@ M20 src/session_core.cpp SessionCore.DuplicatedStatusRowDoesNotRefresh
  } else if (row.counter > tav_counter_) {
==>
  } else if (row.counter >= tav_counter_) {
@@ M21 src/session_core.cpp SessionCore.SameHbRioRowContentIsTaken
  } else if (row.hb >= rio_hb_) {
==>
  } else if (row.hb > rio_hb_) {
@@ M22 src/session_core.cpp SessionCore.LowerHbRioRowIsIgnored
  } else if (row.hb >= rio_hb_) {
==>
  } else if (true) {
@@ M23 src/session_core.cpp SessionCore.ZeroIdsAreIgnored
  if (row.rio_sid == 0) {
==>
  if (false) {
@@ M24 src/session_core.cpp SessionCore.ZeroIdsAreIgnored
  if (row.tavslam_instance == 0) {
==>
  if (false) {
@@ M25 src/session_core.cpp SessionCore.QuietRioReturnsWithNewRequest
  return rio_known_ && rio_rise_seen_ && now - rio_rise_ns_ <= cfg_.t_to_ns;
==>
  return rio_known_ && rio_rise_seen_;
@@ M26 src/session_core.cpp SessionCore.RioAbsentEventIsImmediate
  rio_rise_seen_ = false;
  rio_content_valid_ = false;
==>
  rio_content_valid_ = false;
@@ M27 src/session_core.cpp SessionCore.QuietTavslamReturnsWithNewRequest
tav_known_ && tav_rise_seen_ && now - tav_rise_ns_ <= cfg_.t_stale_ns && tav_.ready != 0;
==>
tav_known_ && tav_rise_seen_ && tav_.ready != 0;
@@ M28 src/session_core.cpp SessionCore.TavslamNotReadyFlagMeansNotReady
tav_known_ && tav_rise_seen_ && now - tav_rise_ns_ <= cfg_.t_stale_ns && tav_.ready != 0;
==>
tav_known_ && tav_rise_seen_ && now - tav_rise_ns_ <= cfg_.t_stale_ns;
@@ M29 src/session_core.cpp SessionCore.MonotonicClockGoingBackwardsPassesNoTime
    return last_now_;
==>
    return now_ns;
@@ M30 src/session_core.cpp SessionCore.MonotonicClockGoingBackwardsPassesNoTime
    ++counters_.clock_backwards;
==>
    (void)0;
@@ M31 src/session_core.cpp SessionCore.MonotonicClockJumpingForwardOneHour
      hb_next_ns_ = now + cfg_.t_hb_ns;  // a jump: +1 only, re-anchor the grid (no burst)
==>
      (void)0;
@@ M32 src/session_core.cpp SessionCore.HeartbeatGridAndChangeFlag
  } else if (now >= hb_next_ns_) {
==>
  } else if (now > hb_next_ns_) {
@@ M33 src/session_core.cpp SessionCore.HeartbeatGridAndChangeFlag
  changed_ = false;
  return c;
==>
  return c;
@@ M34 src/session_core.cpp SessionCore.BackoffDoublesToMaxStaysThereAndResetsAfterStableLive
    d *= 2;
==>
    d *= 3;
@@ M35 src/session_core.cpp SessionCore.BackoffDoublesToMaxStaysThereAndResetsAfterStableLive
  if (d > cfg_.t_bo_max_ns) {
    d = cfg_.t_bo_max_ns;
  }
==>
@@ M36 src/session_core.cpp SessionCore.BackoffHasNoOverflowForLargeFailureCounts
  for (std::int64_t i = 1; i < failures_ && d < cfg_.t_bo_max_ns; ++i) {
==>
  for (std::int64_t i = 1; i < failures_; ++i) {
@@ M37 src/session_core.cpp SessionCore.MinimumSpacingBetweenRequests
  const bool spaced = req_n_ == 0 || now - request_ns_ >= cfg_.t_bo0_ns;
==>
  const bool spaced = true;
@@ M38 src/session_core.cpp SessionCore.PerMinuteCapBlocksAndRaisesCapFaultThenClears
    if (now - request_times_[static_cast<std::size_t>(idx)] < kCapWindowNs) {
==>
    if (now - request_times_[static_cast<std::size_t>(idx)] <= kCapWindowNs) {
@@ M39 src/session_core.cpp SessionCore.PerMinuteCapBlocksAndRaisesCapFaultThenClears
  if (requests_in_window(now) >= cfg_.cap_per_minute) {
==>
  if (requests_in_window(now) > cfg_.cap_per_minute) {
@@ M40 src/session_core.cpp SessionCoreGap.KEquals2GapOfThreePeriodsPasses
(static_cast<double>(cfg_.gap_k) + 0.5)
==>
(static_cast<double>(cfg_.gap_k) + 1.5)
@@ M41 src/session_core.cpp SessionCoreGap.GapOfTwoPeriodsFailsNoGap
(static_cast<double>(cfg_.gap_k) + 0.5)
==>
(static_cast<double>(cfg_.gap_k) - 0.5)
@@ M42 src/session_core.cpp SessionCoreGap.NoSkipFailsNoGap
    fail(Reason::kNoGap, now);
==>
    fail(Reason::kTooOld, now);
@@ M43 src/session_core.cpp SessionCoreGap.ThreeOrMoreSkippedPulsesStillMatch
  if (gap >= need) {
==>
  if (gap >= need && gap < need + cfg_.trigger_period_s) {
@@ M44 src/session_core.cpp SessionCoreGap.ThresholdIsExactlyKPlusHalfPeriods
  if (gap >= need) {
==>
  if (gap > need) {
@@ M45 src/session_core.cpp SessionCore.NoAnswerWithinTReqFails
        } else if (now - request_ns_ > cfg_.t_req_ns) {
==>
        } else if (now - request_ns_ >= cfg_.t_req_ns) {
@@ M46 src/session_core.cpp SessionCore.AnswerMustEchoOurSidAndNumberAndCarryS
  return rio_content_valid_ && published_ && rio_.echo_orin_sid == as_i64(orin_sid_) &&
==>
  return rio_content_valid_ && published_ &&
@@ M47 src/session_core.cpp SessionCore.AnswerMustEchoOurSidAndNumberAndCarryS
         rio_.ans_n == req_n_ && rio_.start_seq >= 0;
==>
         rio_.start_seq >= 0;
@@ M48 src/session_core.cpp SessionCore.AnswerMustEchoOurSidAndNumberAndCarryS
rio_.start_seq >= 0;
==>
rio_.start_seq >= -1;
@@ M49 src/session_core.cpp SessionCore.BitsMismatchFails
  if (hist_bits_[si] != as_u64(start_bits_)) {
==>
  if (false) {
@@ M50 src/session_core.cpp SessionCore.StartOlderThanHistoryFailsTooOld
    if (hist_count_ > 0 && start_seq_ <= newest_seq()) {
==>
    if (false) {
@@ M51 src/session_core.cpp SessionCore.PredecessorOlderThanHistoryFailsTooOld
    fail(start_seq_ - 1 < oldest_seq() ? Reason::kTooOld : Reason::kNoGap, now);
==>
    fail(Reason::kNoGap, now);
@@ M52 src/session_core.cpp SessionCore.StartNotYetReceivedIsWaitedFor
    return;  // not received yet: wait
==>
    if (state_ == State::kMatching) {fail(Reason::kNoAnswer, now);}
    return;
@@ M53 src/session_core.cpp SessionCore.StartNeverReceivedFailsNoAnswerAtTReq
it will never arrive (A6)
    } else if (now - request_ns_ > cfg_.t_req_ns) {
==>
it will never arrive (A6)
    } else if (now - request_ns_ > cfg_.t_req_ns + cfg_.t_hb_ns) {
@@ M54 src/session_core.cpp SessionCore.StartLostInsideTheHistoryFailsTooOld
      fail(Reason::kTooOld, now);  // evicted or lost
==>
      fail(Reason::kNoGap, now);  // evicted or lost
@@ M55 src/session_core.cpp SessionCore.PredecessorLostInsideTheHistoryFailsNoGap
start_seq_ - 1 < oldest_seq() ? Reason::kTooOld : Reason::kNoGap
==>
Reason::kTooOld
@@ M56 src/session_core.cpp SessionCore.AnswerWithdrawnInMatchingFailsAnswerChanged
void SessionCore::evaluate_match(std::int64_t now)
{
  if (!answer_same()) {
==>
void SessionCore::evaluate_match(std::int64_t now)
{
  if (false) {
@@ M57 src/session_core.cpp SessionCore.AnswerChangedInConfirmingFails
rio_.start_seq == start_seq_ && rio_.start_bits == start_bits_;
==>
rio_.start_seq == start_seq_;
@@ M58 src/session_core.cpp SessionCore.AnswerChangedInConfirmingFails
         rio_.ans_n == req_n_ && rio_.start_seq == start_seq_ && rio_.start_bits == start_bits_;
==>
         rio_.ans_n == req_n_ && rio_.start_bits == start_bits_;
@@ M59 src/session_core.cpp SessionCore.NotFoundFailsAtOnce
    } else if (outcome == MatchOutcome::kNotFound) {
==>
    } else if (false) {
@@ M60 src/session_core.cpp SessionCore.NoLockFailsAtOnce
    } else if (outcome == MatchOutcome::kNoLock) {
==>
    } else if (false) {
@@ M61 src/session_core.cpp SessionCore.ConfirmTimeoutFails
  if (now - state_since_ns_ > cfg_.t_confirm_ns) {
==>
  if (now - state_since_ns_ >= cfg_.t_confirm_ns) {
@@ M62 src/session_core.cpp SessionCore.FoundForAnOldStartIsIgnored
  const bool ours = tav_.matched_orin_sid == orin_sid_ && tav_.matched_session_n == req_n_;
  if (ours) {
    const auto outcome = static_cast<MatchOutcome>(tav_.match_outcome);
    if (outcome == MatchOutcome::kFound) {
      const int i = find_seq(start_seq_);
      if (tav_.matched_start_seq == start_seq_ && i >= 0 &&
        tav_.matched_start_stamp_bits == hist_bits_[static_cast<std::size_t>(i)])
      {
==>
  const bool ours = true;
  if (ours) {
    const auto outcome = static_cast<MatchOutcome>(tav_.match_outcome);
    if (outcome == MatchOutcome::kFound) {
      const int i = find_seq(start_seq_);
      if (i >= 0) {
@@ M63 src/session_core.cpp SessionCore.FoundMustMatchSidNumberSeqAndBits
  const bool ours = tav_.matched_orin_sid == orin_sid_ && tav_.matched_session_n == req_n_;
==>
  const bool ours = tav_.matched_session_n == req_n_;
@@ M64 src/session_core.cpp SessionCore.FoundMustMatchSidNumberSeqAndBits
  const bool ours = tav_.matched_orin_sid == orin_sid_ && tav_.matched_session_n == req_n_;
==>
  const bool ours = tav_.matched_orin_sid == orin_sid_;
@@ M65 src/session_core.cpp SessionCore.FoundMustMatchSidNumberSeqAndBits
      if (tav_.matched_start_seq == start_seq_ && i >= 0 &&
==>
      if (i >= 0 &&
@@ M66 src/session_core.cpp SessionCore.FoundMustMatchSidNumberSeqAndBits
        tav_.matched_start_stamp_bits == hist_bits_[static_cast<std::size_t>(i)])
==>
        true)
@@ M67 src/session_core.cpp SessionCore.NotFoundOrNoLockForAnotherStartIsIgnored
  if (ours) {
==>
  if (true) {
@@ M68 src/session_core.cpp SessionCore.RioNotLiveWithinTtoFails
  } else if (now - live_since_ns_ > cfg_.t_to_ns) {
==>
  } else if (now - live_since_ns_ >= cfg_.t_to_ns) {
@@ M69 src/session_core.cpp SessionCore.RioLiveThenDroppedEndsSession
  } else if (rio_live_seen_) {
==>
  } else if (false) {
@@ M70 src/session_core.cpp SessionCore.FrozenEchoEndsLiveWithEchoTimeout
  if (now - base > cfg_.t_to_ns) {
==>
  if (now - base >= cfg_.t_to_ns) {
@@ M71 src/session_core.cpp SessionCore.StaleEchoOfPreviousSidDoesNotKeepLive
  return rio_content_valid_ && rio_.echo_orin_sid == as_i64(orin_sid_) &&
         rio_.ans_n == req_n_ && rio_.start_seq == start_seq_
==>
  return rio_content_valid_ &&
         rio_.ans_n == req_n_ && rio_.start_seq == start_seq_
@@ M72 src/session_core.cpp SessionCore.TavslamRequestEndsLive
      tav_request_raised_ = true;
==>
      tav_request_raised_ = false;
@@ M73 src/session_core.cpp SessionCore.TavslamRequestOutsideLiveIsIgnored
  tav_request_raised_ = false;  // acted on only in LIVE (A9)
==>
  (void)0;
@@ M74 src/session_core.cpp SessionCore.Stream3RestartInLiveEndsSession
    end_live(Reason::kStream3Restart, now);
==>
    abandon_attempt(now);
@@ M75 src/session_core.cpp SessionCore.Stream3RestartInMatchingAbandonsWithoutFailure
  } else {
    abandon_attempt(now);
  }
  settle(now);
==>
  } else {
    fail(Reason::kStream3Restart, now);
  }
  settle(now);
@@ M76 src/session_core.cpp SessionCoreFault.FailuresRaisedAtThreeAndClearedAfterStableLive
  if (failures_ >= cfg_.fault_failures) {
==>
  if (failures_ > cfg_.fault_failures) {
@@ M77 src/session_core.cpp SessionCoreFault.FailuresRaisedAtThreeAndClearedAfterStableLive
  failures_ = 0;
  session_fault_ = Fault::kNone;
==>
  session_fault_ = Fault::kNone;
@@ M78 src/session_core.cpp SessionCoreFault.NoSessionAfterTFaultAndClears
    } else if (now - ns_since_ns_ >= cfg_.t_fault_ns) {
==>
    } else if (now - ns_since_ns_ > cfg_.t_fault_ns) {
@@ M79 src/session_core.cpp SessionCoreFault.NoSessionAfterTFaultAndClears
  session_fault_ = Fault::kNone;
  latched_.fill(false);
==>
  latched_.fill(false);
@@ M80 src/session_core.cpp SessionCoreFault.NoSessionTimerRestartsWhenASideDrops
  } else {
    ns_timing_ = false;
  }
==>
  } else {
  }
@@ M81 src/session_core.cpp SessionCoreFault.TavslamNotReadyAfterTFaultAndClears
  if (rio_ok && !tav_ok) {
==>
  if (!tav_ok) {
@@ M82 src/session_core.cpp SessionCoreFault.ReportsTheMostRecentlyRaisedFault
    session_fault_ = f;
==>
    if (session_fault_ == Fault::kNone) {session_fault_ = f;}
@@ M83 src/session_core.cpp SessionCoreFault.ReportsTheMostRecentlyRaisedFault
    latched_[idx] = true;
==>
    (void)0;
@@ M84 src/session_core.cpp SessionCoreFault.RingFaultPassesThroughToTheRows
  ring_fault_ = f;
  rebuild_rows();
==>
  ring_fault_ = f;
@@ M85 include/spine_link/session_core.hpp SessionCoreFault.SessionFaultTakesPrecedenceOverRingFault
  Fault fault() const {return session_fault_ != Fault::kNone ? session_fault_ : ring_fault_;}
==>
  Fault fault() const {return ring_fault_ != Fault::kNone ? ring_fault_ : session_fault_;}
@@ M86 src/session_core.cpp SessionCoreGate.ExactBitsOfSOrLaterPass
      if (hist_seq_[idx] >= start_seq_) {
==>
      if (hist_seq_[idx] > start_seq_) {
@@ M87 src/session_core.cpp SessionCoreGate.StampBeforeSIsRejected
      if (hist_seq_[idx] >= start_seq_) {
==>
      if (true) {
@@ M88 src/session_core.cpp SessionCoreGate.NotLiveIsRejected
  if (state_ != State::kLive) {
    return GateVerdict::kNotLive;
==>
  if (false) {
    return GateVerdict::kNotLive;
@@ M89 src/session_core.cpp SessionCoreGate.OldRunStampAfterStream3RestartIsRejected
  hist_head_ = 0;
  hist_count_ = 0;
==>
  (void)0;
@@ M90 src/session_core.cpp SessionCoreGate.RepeatedTriggerSeqIsIgnored
  if (hist_count_ > 0 && trigger_seq <= newest_seq()) {
==>
  if (false) {
@@ M91 src/session_core.cpp SessionCoreGate.CountsByVerdict
      ++counters_.gate_not_in_table;
==>
      ++counters_.gate_not_live;
@@ M92 src/session_core.cpp SessionCoreGate.FaultWhileLiveDoesNotCloseTheGate
  if (state_ != State::kLive) {
    return GateVerdict::kNotLive;
==>
  if (state_ != State::kLive || fault() != Fault::kNone) {
    return GateVerdict::kNotLive;
@@ M93 src/session_core.cpp SessionCore.RowsCarryStateAndEchoFields
(static_cast<std::int64_t>(tav_.locked_cam_mask) << 8)
==>
(static_cast<std::int64_t>(tav_.locked_cam_mask) << 4)
@@ M94 src/session_core.cpp SessionCore.RowsCarryStateAndEchoFields
  o.req_n = standing ? req_n_ : 0;
==>
  o.req_n = req_n_;
@@ M95 src/session_core.cpp SessionCore.RowsCarryStateAndEchoFields
  if (oa != orin_row_ || !(s == spine_row_)) {
==>
  if (true) {
@@ M96 src/session_core.cpp SessionCore.OrinSidIsFreshNonzeroPerRequestAndSeeded
  rng_(rng_seed),
==>
  rng_(0),
@@ M97 src/session_core.cpp SessionCore.ConfigValidation
t_hb_ns < t_to_ns && t_to_ns < t_stable_ns && t_bo0_ns <= t_bo_max_ns &&
==>
t_hb_ns < t_to_ns && t_bo0_ns <= t_bo_max_ns &&
@@ M98 src/session_core.cpp SessionCore.ConfigValidation
gap_k >= 1 && gap_k <= 255
==>
gap_k >= 1
@@ M99 src/session_core.cpp SessionCore.ConfigValidation
: cfg_(cfg.valid() ? cfg : Config{}),
==>
: cfg_(cfg),
@@ M100 src/session_core.cpp SessionCore.NoAllocationInSteadyState
void SessionCore::count_gate(GateVerdict v)
{
==>
void SessionCore::count_gate(GateVerdict v)
{
  {int * volatile leak = new int(0); delete leak;}
@@ M101 src/session_core.cpp SessionCore.FailureCountResetsExactlyAtTStable
  if (!stable_done_ && now - live_since_ns_ >= cfg_.t_stable_ns) {
==>
  if (!stable_done_ && now - live_since_ns_ > cfg_.t_stable_ns) {
@@ M102 src/session_core.cpp SessionCoreGate.OldestHistoryEntryStillPasses
  bool before = false;
  for (std::size_t k = 0; k < hist_count_; ++k) {
==>
  bool before = false;
  for (std::size_t k = 0; k + 1 < hist_count_; ++k) {
@@ R01 include/spine_link/session_rows.hpp SessionRows.CodesAndSizesArePinned
inline constexpr std::uint32_t kRequestReasonRingResync = 5;
==>
inline constexpr std::uint32_t kRequestReasonRingResync = 4;
@@ R02 include/spine_link/session_rows.hpp SessionRows.OrinRowEncodeFollowsSection9Table
    a[orin_idx::kEchoRioHb] = echo_rio_hb;
==>
    a[orin_idx::kEchoRioHb] = echo_rio_sid;
@@ R03 include/spine_link/session_rows.hpp SessionRows.OrinRowParseRejectsBadInput
    if (v == nullptr || len < orin_idx::kLen || v[orin_idx::kVersion] != kNtRowVersion) {
==>
    if (v == nullptr || v[orin_idx::kVersion] != kNtRowVersion) {
@@ R04 include/spine_link/session_rows.hpp SessionRows.RioRowParseFollowsSection9Table
    r.answers_last_minute = v[rio_idx::kAnswersLastMinute];
==>
    r.answers_last_minute = v[rio_idx::kFault];
@@ R05 include/spine_link/session_rows.hpp SessionRows.RioRowParseRejectsVersionAndLength
    if (v == nullptr || len < rio_idx::kLen || v[rio_idx::kVersion] != kNtRowVersion) {
==>
    if (v == nullptr || len < rio_idx::kLen || v[rio_idx::kVersion] < 0) {
@@ R06 include/spine_link/session_rows.hpp SessionRows.NtRowsCarryFullInt64BitPatterns
    r.start_bits = v[rio_idx::kStartBits];
==>
    r.start_bits = static_cast<std::int32_t>(v[rio_idx::kStartBits]);
@@ R07 include/spine_link/session_rows.hpp SessionRows.SpineRowEncodeMatchesGoldenBytes
  store_le_u64(d + kSrOffRioSid, r.rio_sid);
==>
  store_le_u64(d + kSrOffRioSid, r.orin_sid);
@@ R08 include/spine_link/session_rows.hpp SessionRows.SpineRowDecodeMatchesGoldenRowAndKeepsNaNBits
  r.start_stamp_bits = load_le_u64(d + kSrOffStartStamp);
==>
  r.start_stamp_bits = std::bit_cast<std::uint64_t>(protocol::load_le_f64(d + kSrOffStartStamp) + 0.0);
@@ R09 include/spine_link/session_rows.hpp SessionRows.SpineRowPaddingWrittenAsZero
  detail::store_le_u16(d + kSrOffPad1, 0);
==>
@@ R10 include/spine_link/session_rows.hpp SessionRows.SpineRowPaddingIgnoredOnRead
  if (d == nullptr || len < kSpineRowSize || detail::load_le_u16(d + kSrOffVersion) != kShmRowVersion) {
==>
  if (d == nullptr || len < kSpineRowSize || detail::load_le_u16(d + kSrOffPad1) != 0 || detail::load_le_u16(d + kSrOffVersion) != kShmRowVersion) {
@@ R11 include/spine_link/session_rows.hpp SessionRows.SpineRowRejectsVersionAndShortBuffer
  if (d == nullptr || cap < kSpineRowSize) {
==>
  if (d == nullptr) {
@@ R12 include/spine_link/session_rows.hpp SessionRows.SpineRowRejectsVersionAndShortBuffer
detail::load_le_u16(d + kSrOffVersion) != kShmRowVersion) {
==>
d[kSrOffVersion] != 1) {
@@ R13 include/spine_link/session_rows.hpp SessionRows.TavRowEncodeMatchesGoldenBytes
  d[kTsOffLockedCamMask] = r.locked_cam_mask;
==>
  d[kTsOffLockedCamMask] = r.ready_cam_mask;
@@ R14 include/spine_link/session_rows.hpp SessionRows.TavRowDecodeMatchesGoldenRowAndKeepsStampBits
  r.matched_start_stamp_bits = load_le_u64(d + kTsOffMatchedStartStamp);
==>
  r.matched_start_stamp_bits = std::bit_cast<std::uint64_t>(protocol::load_le_f64(d + kTsOffMatchedStartStamp) + 0.0);
@@ R15 include/spine_link/session_rows.hpp SessionRows.TavRowPaddingWrittenAsZero
  detail::store_le_u32(d + kTsOffPad1, 0);
==>
@@ R16 include/spine_link/session_rows.hpp SessionRows.TavRowPaddingIgnoredOnRead
  if (d == nullptr || len < kTavRowSize || detail::load_le_u16(d + kTsOffVersion) != kShmRowVersion) {
==>
  if (d == nullptr || len < kTavRowSize || detail::load_le_u32(d + kTsOffPad1) != 0 || detail::load_le_u16(d + kTsOffVersion) != kShmRowVersion) {
@@ R17 include/spine_link/session_rows.hpp SessionRows.TavRowRejectsVersionAndShortBuffer
  if (d == nullptr || cap < kTavRowSize) {
==>
  if (d == nullptr) {
MUTATIONS

ids=()
if [[ ${#ONLY[@]} -gt 0 ]]; then
  ids=("${ONLY[@]}")
else
  while IFS= read -r x; do ids+=("$x"); done < <(ls "$WORK/muts" | sort -V)
fi
echo "running ${#ids[@]} mutations with $JOBS jobs"
printf '%s\n' "${ids[@]}" | xargs -P "$JOBS" -I{} bash "$SELF" --one {} "$WORK"

killed=0
other=0
missed=0
printf '%-5s %-10s %-72s %s\n' "ID" "RESULT" "TARGET" "DETAIL"
for id in "${ids[@]}"; do
  IFS='|' read -r rid target result detail < "$WORK/muts/$id/result"
  printf '%-5s %-10s %-72s %s\n' "$rid" "$result" "$target" "${detail:0:160}"
  if [[ $result == KILLED ]]; then
    killed=$((killed + 1))
    [[ $detail == *"target missed"* ]] && missed=$((missed + 1))
  else
    other=$((other + 1))
  fi
done
echo "summary: ${#ids[@]} mutations, $killed KILLED ($missed with the target test not among the failures), $other not killed"
[[ $other == 0 ]]
