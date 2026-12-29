#!/usr/bin/env bash
# Mutation proof for the shared-memory ring and its reference consumer:
#   ros_ws/src/spine_link/include/spine_link/shm_ring.hpp
#   ros_ws/src/spine_link/include/spine_link/shm_reference_consumer.hpp
# For each mutation: copy the include tree into a scratch dir, apply ONE literal patch (a
# FIND/REPLACE heredoc that must match exactly once, else the mutation is reported as ERROR),
# build the test that targets it, run only that test (gtest filter) and report KILLED (the test
# failed, crashed or timed out) or SURVIVED. The real sources are never modified.
# Mutations marked tsan are memory-ordering mutations: they are only observable as data races,
# so they are built with -fsanitize=thread and run on the two-thread tests.
#
# Usage: tools/mutate_shm_ring.sh [scratch_dir]
# Env:   GTEST_LIBS  gtest + gtest_main static libs (default: autodetected)
#        GTEST_INC   gtest include dir (default /usr/src/googletest/googletest/include)
#        JOBS        parallel mutations (default 4)
# Exit status 0 only if the baseline passes and every mutation is KILLED.
set -u

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
INC="$REPO/ros_ws/src/spine_link/include"
TESTDIR="$REPO/ros_ws/src/spine_link/test"
GTEST_INC=${GTEST_INC:-/usr/src/googletest/googletest/include}
JOBS=${JOBS:-4}
WORK=${1:-$(mktemp -d "${TMPDIR:-/tmp}/mutate_shm_ring.XXXXXX")}
mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd)

if [ -z "${GTEST_LIBS:-}" ]; then
  for d in /usr/lib/x86_64-linux-gnu /usr/lib/aarch64-linux-gnu /usr/lib /usr/local/lib; do
    if [ -f "$d/libgtest.a" ] && [ -f "$d/libgtest_main.a" ]; then
      GTEST_LIBS="$d/libgtest.a $d/libgtest_main.a"
      break
    fi
  done
fi
if [ -z "${GTEST_LIBS:-}" ]; then
  echo "set GTEST_LIBS to the gtest and gtest_main static libraries" >&2
  exit 2
fi

CXXFLAGS=(-std=c++20 -O1 -g -Wall -Wextra -Wpedantic -Wconversion -Wshadow)

# build <include_dir> <test.cpp> <out> <none|tsan>
build() {
  local san=()
  [ "$4" = tsan ] && san=(-fsanitize=thread)
  # shellcheck disable=SC2086
  g++ "${CXXFLAGS[@]}" "${san[@]}" -I"$1" -I"$GTEST_INC" "$2" $GTEST_LIBS -lpthread -lrt -o "$3"
}

# Literal one-shot patch: stdin is FIND, a line "====", then REPLACE.
apply_patch() {
  python3 - "$1" <<'PY'
import sys
path = sys.argv[1]
spec = open(path + ".mut").read()
find, repl = spec.split("\n====\n", 1)
src = open(path).read()
n = src.count(find)
if n != 1:
    sys.stderr.write("patch matched %d times\n" % n)
    sys.exit(1)
open(path, "w").write(src.replace(find, repl.rstrip("\n") if not find.endswith("\n") else repl))
PY
}

declare -a IDS=()
# m <id> <ring|rc> <gtest filter> <none|tsan> <description>  (patch on stdin)
m() {
  local id=$1
  mkdir -p "$WORK/$id"
  printf '%s\n%s\n%s\n%s\n' "$2" "$3" "$4" "$5" > "$WORK/$id/meta"
  cat > "$WORK/$id/patch"
  IDS+=("$id")
}

# ------------------------------------------------------------------------------------------
# Mutations. Each names the test it targets.
# ------------------------------------------------------------------------------------------
m R01 ring 'ShmRingConcurrent.TwoThreadsDeliverOneMillionRecordsInOrderUntorn' tsan 'head published relaxed (torn-slot defence)' <<'EOF'
    h_->head.store(head_, std::memory_order_release);
====
    h_->head.store(head_, std::memory_order_relaxed);
EOF
m R02 ring 'ShmRingConcurrent.TwoThreadsDeliverOneMillionRecordsInOrderUntorn' tsan 'tail released relaxed (slot reused under the reader)' <<'EOF'
    ++tail_;
    h_->tail.store(tail_, std::memory_order_release);
====
    ++tail_;
    h_->tail.store(tail_, std::memory_order_relaxed);
EOF
m R03 ring 'ShmRing.FullRingLatchesFaultCountsUnwrittenAndOverwritesNothing' none 'full check allows one more (overwrite)' <<'EOF'
    if (head_ - tl == v_.capacity()) {
====
    if (head_ - tl > v_.capacity()) {
EOF
m R04 ring 'ShmRing.FullRingLatchesFaultCountsUnwrittenAndOverwritesNothing' none 'full_events not counted' <<'EOF'
      h_->full_events.fetch_add(1, std::memory_order_relaxed);
====
      (void)0;
EOF
m R05 ring 'ShmRing.DrainRaisesEpochAndConsumerSeesResyncWithExactLostThenDeliveryResumes' none 'resume does not raise epoch' <<'EOF'
    ++epoch_;
====
    (void)epoch_;
EOF
m R06 ring 'ShmRing.FullRingLatchesFaultCountsUnwrittenAndOverwritesNothing' none 'resume without waiting for the drain' <<'EOF'
      h_->tail.load(std::memory_order_acquire) == head_)
====
      true)
EOF
m R07 ring 'ShmRing.DrainRaisesEpochAndConsumerSeesResyncWithExactLostThenDeliveryResumes' none 'unwritten_at_resume not published' <<'EOF'
    h_->resume_index.store(head_, std::memory_order_relaxed);
    h_->unwritten_at_resume.store(h_->unwritten.load(std::memory_order_relaxed),
      std::memory_order_relaxed);
====
    h_->resume_index.store(head_, std::memory_order_relaxed);
EOF
m R08 ring 'ShmRing.ResyncReportsLostPerTypeAndTotal' none 'per-type unwritten not counted' <<'EOF'
      h_->unwritten_by_type[type].fetch_add(1, std::memory_order_relaxed);
====
      (void)type;
EOF
m R09 ring 'ShmRing.RecordAfterResumeIsNeverDeliveredAsConsecutiveWithRecordBeforeFull' none 'consumer never advances its unwritten baseline' <<'EOF'
    seen_uw_ = uar > seen_uw_ ? uar : seen_uw_;
====
    seen_uw_ = seen_uw_;
EOF
m R10 ring 'ShmRing.StaleConsumerLatchesFaultCountsAndResumesAfterReattach' none 'stale only after t_to strictly' <<'EOF'
      } else if (now - chb_change_ns_ >= cfg_.t_to_ns && fault_ != RingFault::kStaleConsumer) {
====
      } else if (now - chb_change_ns_ > cfg_.t_to_ns && fault_ != RingFault::kStaleConsumer) {
EOF
m R11 ring 'ShmRing.StaleConsumerLatchesFaultCountsAndResumesAfterReattach' none 'stale consumer never latched' <<'EOF'
        set_fault(RingFault::kStaleConsumer);
====
        (void)0;
EOF
m R12 ring 'ShmRing.StaleConsumerLatchesFaultCountsAndResumesAfterReattach' none 'consumer restart not re-anchored' <<'EOF'
    } else if (cs != attached_cs_) {
      attach_to(cs, now);  // consumer restarted: it set tail = head before its new session
    } else {
====
    } else {
EOF
m R13 ring 'ShmRing.StaleConsumerLatchesFaultCountsAndResumesAfterReattach' none 'consumer heartbeat not raised' <<'EOF'
      h_->consumer_hb.fetch_add(1, std::memory_order_relaxed);
====
      (void)0;
EOF
m R14 ring 'ShmRing.StaleConsumerLatchesFaultCountsAndResumesAfterReattach' none 'attach snapshot ignores unwritten' <<'EOF'
        seen_uw_ = uw;
====
        seen_uw_ = 0;
EOF
m R15 ring 'ShmRing.ProducerRestartWaitsForTheConsumerEvenWhenItsTailLooksValid' none 'producer attaches to the old consumer session' <<'EOF'
      if (cs != detached_cs_) {
====
      if (true) {
EOF
m R16 ring 'ShmRing.ProducerRestartMakesConsumerResyncAndNoStaleSlotIsDelivered' none 'begin does not reset head' <<'EOF'
    h_->head.store(0, std::memory_order_relaxed);
====
    (void)0;
EOF
m R17 ring 'ShmRing.ProducerRestartMakesConsumerResyncAndNoStaleSlotIsDelivered' none 'consumer ignores a new producer_session' <<'EOF'
    if (ps != my_ps_) {
====
    if (false) {
EOF
m R18 ring 'ShmRing.ProducerRestartMakesConsumerResyncAndNoStaleSlotIsDelivered' none 'resync keeps the old consumer_session' <<'EOF'
    publish_session(detail::next_session(rng_));
====
    (void)rng_;
EOF
m R19 ring 'ShmRing.ConsumerTailFromAnOlderProducerSessionIsNotTakenAsFull' none 'no guard for a tail of an older session' <<'EOF'
    const std::uint64_t tl = h_->tail.load(std::memory_order_acquire);
    if (tl > head_ || head_ - tl > v_.capacity()) {
      // The consumer's tail
====
    const std::uint64_t tl = h_->tail.load(std::memory_order_acquire);
    if (false) {
      // The consumer's tail
EOF
m R20 ring 'ShmRing.ConsumerRestartGetsNewSessionAndStartsAtHead' none 'attach does not publish tail = head' <<'EOF'
        h_->tail.store(hd, std::memory_order_release);
        seen_uw_ = uw;
====
        h_->tail.store(0, std::memory_order_release);
        seen_uw_ = uw;
EOF
m R21 ring 'ShmRing.SlotWhoseHeaderDoesNotMatchIsNeverDelivered' none 'slot header not checked' <<'EOF'
    if (s_session != my_ps_ || s_index != tail_ || s_len > v_.max_payload()) {
====
    if (s_len > v_.max_payload()) {
EOF
m R22 ring 'ShmRing.DrainRaisesEpochAndConsumerSeesResyncWithExactLostThenDeliveryResumes' none 'epoch change not checked before reading' <<'EOF'
    if (ep != my_epoch_) {
      return resync_epoch(ep);
====
    if (false) {
      return resync_epoch(ep);
EOF
m R23 ring 'ShmRing.StaleConsumerWithAnEmptyRingStaysFaultedUntilItIsAlive' none 'resume without the consumer being alive' <<'EOF'
    if (attached_ && fault_ != RingFault::kNone && now - chb_change_ns_ < cfg_.t_to_ns &&
====
    if (attached_ && fault_ != RingFault::kNone &&
EOF
m R24 ring 'ShmRing.MonotonicTimeGoingBackwardsDoesNotTripAStaleCheck' none 'no monotonic guard' <<'EOF'
    if (seen && now < last) {
====
    if (false) {
EOF
m R25 ring 'ShmRing.StaleProducerIsDetectedOnTheConsumersClock' none 'producer stale only after t_to strictly' <<'EOF'
    const bool stale = now - phb_change_ns_ >= cfg_.t_to_ns;
====
    const bool stale = now - phb_change_ns_ > cfg_.t_to_ns;
EOF
m R26 ring 'ShmRing.VersionOrSizeMismatchIsRefusedWithRingVersion' none 'version not checked on open' <<'EOF'
    if (magic != kMagic || h->version.load(std::memory_order_relaxed) != kRingVersion ||
====
    if (magic != kMagic ||
EOF
m R27 ring 'ShmRing.VersionOrSizeMismatchIsRefusedWithRingVersion' none 'unformatted region reported as mismatch' <<'EOF'
    if (magic == 0) {
      return Status::kNotReady;
====
    if (magic == 0) {
      return Status::kMismatch;
EOF
m R28 ring 'ShmRing.ReformatUnderAnAttachedConsumerDetachesItWithRingVersion' none 'identity never re-checked' <<'EOF'
  bool identity_matches() const
  {
    return h_ != nullptr &&
====
  bool identity_matches() const
  {
    return true || h_ != nullptr ||
EOF
m R29 ring 'ShmRing.CleanConsumerDetachIsNotAttachedAndNotAFault' none 'detach leaves a session behind' <<'EOF'
      h_->consumer_session.store(0, std::memory_order_release);
====
      h_->consumer_session.store(1, std::memory_order_release);
EOF
m R30 ring 'ShmRing.TooLongIsRefusedAndNoRoomConsumesNothing' none 'too-long check off by one' <<'EOF'
    if (len > v_.max_payload()) {
====
    if (len > v_.max_payload() + 1) {
EOF
m R31 ring 'ShmRing.TooLongIsRefusedAndNoRoomConsumesNothing' none 'no room check removed' <<'EOF'
    if (!discard && s_len > cap) {
====
    if (false) {
EOF
m R48 ring 'ShmRing.SkipDropsARecordTooLongForTheBufferAndTheNextIsDelivered' none 'skip stops on a long record too' <<'EOF'
    if (!discard && s_len > cap) {
====
    if (s_len > cap) {
EOF
m R49 ring 'ShmRing.SkipDropsARecordTooLongForTheBufferAndTheNextIsDelivered' none 'a skipped record counts as read' <<'EOF'
    if (discard) {
      ++skipped_;
====
    if (false) {
      ++skipped_;
EOF
m R32 ring 'ShmRing.ReadNewestLeavesTheLastRecord' none 'read_newest drops its record' <<'EOF'
      if (r.status == ReadStatus::kEmpty && got) {
====
      if (false) {
EOF
m R33 ring 'ShmRing.PeekCountersNeitherAttachesNorWrites' none 'peek writes the consumer session' <<'EOF'
    c.consumer_session = h_->consumer_session.load(r);
====
    c.consumer_session = h_->consumer_session.exchange(1, r);
EOF
m R34 ring 'ShmRing.InOrderDeliveryOf100kRecordsAcrossWrap' none 'written not counted' <<'EOF'
    h_->written.fetch_add(1, std::memory_order_relaxed);
====
    (void)0;
EOF
m R35 ring 'ShmRing.NotAttachedIsCountedWritesNothingAndIsNotAFault' none 'not_attached not counted' <<'EOF'
    if (!attached_) {
      h_->not_attached.fetch_add(1, std::memory_order_relaxed);
====
    if (!attached_) {
EOF
m R36 ring 'ShmRing.HeaderAndSlotLayoutArePinned' none 'u16 stored big-endian' <<'EOF'
  p[0] = static_cast<std::uint8_t>(v);
  p[1] = static_cast<std::uint8_t>(v >> 8);
====
  p[1] = static_cast<std::uint8_t>(v);
  p[0] = static_cast<std::uint8_t>(v >> 8);
EOF
m R37 ring 'ShmRing.GeometryAndSizeMath' none 'capacity need not be a power of two' <<'EOF'
    return capacity >= 2 && (capacity & (capacity - 1)) == 0 && slot_size % 8 == 0 &&
====
    return capacity >= 2 && slot_size % 8 == 0 &&
EOF
m R38 ring 'ShmRing.InitReusesACompatibleHeaderAndReformatsOtherwise' none 'init always reformats' <<'EOF'
    const bool compatible = h->magic.load(std::memory_order_acquire) == kMagic &&
====
    const bool compatible = false && h->magic.load(std::memory_order_acquire) == kMagic &&
EOF
m R39 ring 'ShmRing.NoAllocationInSteadyState' none 'allocation on the write path' <<'EOF'
    service(now_ns);
    if (!attached_) {
      h_->not_attached
====
    ::operator delete(::operator new(1));
    service(now_ns);
    if (!attached_) {
      h_->not_attached
EOF
m R40 ring 'ShmRingConcurrent.TwoThreadsWithFullRingAccountForEveryRecord' none 'per-type lost reported cumulative' <<'EOF'
      r.lost_by_type[i] = by[i] >= seen_by_[i] ? by[i] - seen_by_[i] : 0;
====
      r.lost_by_type[i] = by[i];
EOF
m R41 ring 'ShmRingConcurrent.ForkTwoProcessesDeliverOneMillionRecordsInOrderOverShmOpen' none 'private mapping (no sharing)' <<'EOF'
    void * m = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
====
    void * m = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, 0);
EOF
m R42 ring 'ShmRingConcurrent.ForkTwoProcessesWithFullRingAccountForEveryRecord' none 'resume index off by one' <<'EOF'
    h_->resume_index.store(head_, std::memory_order_relaxed);
====
    h_->resume_index.store(head_ + 1, std::memory_order_relaxed);
EOF
m R43 ring 'ShmRegionTest.CreateOpenUnlink' none 'object never sized' <<'EOF'
    if (static_cast<std::size_t>(st.st_size) < bytes &&
====
    if (false && static_cast<std::size_t>(st.st_size) < bytes &&
EOF
m R44 ring 'ShmRing.FullRingLatchesFaultCountsUnwrittenAndOverwritesNothing' none 'full refusal not counted' <<'EOF'
      h_->full_events.fetch_add(1, std::memory_order_relaxed);
      count_unwritten(type);
====
      h_->full_events.fetch_add(1, std::memory_order_relaxed);
EOF
m R45 ring 'ShmRing.AnEpochBoundaryAheadOfTheTailCountsTheSkippedRecords' none 'records before the boundary skipped silently' <<'EOF'
      r.lost += ri - tail_;
====
      (void)0;
EOF
m R46 ring 'ShmRing.SlotWhoseHeaderDoesNotMatchIsNeverDelivered' none 'slot epoch not checked' <<'EOF'
    if (s_epoch != my_epoch_) {
====
    if (false) {
EOF
m R47 ring 'ShmRing.PausedConsumerWithSameSessionReadsItsBacklogThenSeesTheExactGap' none 'consumer heartbeat changes ignored' <<'EOF'
      if (chb != last_chb_) {
        last_chb_ = chb;
        chb_change_ns_ = now;
      } else if
====
      if (false) {
      } else if
EOF

# Reference consumer
m C01 rc 'ShmReferenceConsumer.DataRingGapResetsStreamStateAndRaisesRequestNWithRingResync' none 'gap does not raise request_n' <<'EOF'
    ++request_n_;
====
    (void)request_n_;
EOF
m C02 rc 'ShmReferenceConsumer.DataRingGapResetsStreamStateAndRaisesRequestNWithRingResync' none 'wrong request reason' <<'EOF'
    request_reason_ = spine::session::kRequestReasonRingResync;
====
    request_reason_ = 0;
EOF
m C03 rc 'ShmReferenceConsumer.TriggerStateIsResetByAGap' none 'gap does not reset stream state' <<'EOF'
    if (which == Ring::kData) {
      reset_streams();
    }
====
    (void)which;
EOF
m C04 rc 'ShmReferenceConsumer.WaitsQuietlyAndRetriesAtTheRetryIntervalWhileNoRingExists' none 'open retried on every poll' <<'EOF'
      if (p.retry_armed && now < p.next_retry_ns) {
====
      if (false) {
EOF
m C05 rc 'ShmReferenceConsumer.HeartbeatKeepsTheProducersFromJudgingItStale' none 'no consumer heartbeat' <<'EOF'
      p.consumer.heartbeat(now);
====
      (void)0;
EOF
m C06 rc 'ShmReferenceConsumer.StaleProducerMakesItReopenARecreatedName' none 'stale producer never reopened' <<'EOF'
    if (p.consumer.producer_stale(now)) {
====
    if (false) {
EOF
m C07 rc 'ShmReferenceConsumer.ADeadProducerDoesNotRaiseRequestNOverAndOver' none 'dead producer reopen raises a gap' <<'EOF'
    if (p.stale_seen) {
====
    if (false) {
EOF
m C08 rc 'ShmReferenceConsumer.DecodesStream4AndStream3AndDeliversEachTriggerOnceOldestFirst' none 'triggers walked newest first' <<'EOF'
    for (std::size_t k = protocol::kTrigEntryCount; k-- > 0; ) {
====
    for (std::size_t k = 0; k < protocol::kTrigEntryCount; ++k) {
EOF
m C09 rc 'ShmReferenceConsumer.DecodesStream4AndStream3AndDeliversEachTriggerOnceOldestFirst' none 'Stream 4 decoded with the wrong module count' <<'EOF'
        protocol::decode_raw_odometry(buf_, len, protocol::kRawRobotModuleCount);
====
        protocol::decode_raw_odometry(buf_, len, 1);
EOF
m C10 rc 'ShmReferenceConsumer.DataRingGapResetsStreamStateAndRaisesRequestNWithRingResync' none 'Stream 4 seq jumps not counted' <<'EOF'
        ++raw_seq_gaps_;
====
        (void)0;
EOF
m C11 rc 'ShmReferenceConsumer.VersionMismatchIsReportedAndNothingIsAttached' none 'slot size not checked against the records' <<'EOF'
    if (a == AttachResult::kOk && p.consumer.view().max_payload() < p.min_payload) {
====
    if (false) {
EOF
m C12 rc 'ShmReferenceConsumer.SessionRingDeliversOnlyTheNewestRow' none 'session ring read oldest first' <<'EOF'
      const ReadResult r = session_.consumer.read_newest(buf_, sizeof(buf_), type, len);
====
      const ReadResult r = session_.consumer.read(buf_, sizeof(buf_), type, len);
EOF
m C13 rc 'ShmReferenceConsumer.BadDatagramsAndUnknownTypesAreCounted' none 'unknown types not counted' <<'EOF'
    } else {
      ++unknown_types_;
    }
====
    }
EOF
m C14 rc 'ShmReferenceConsumer.DataRingGapResetsStreamStateAndRaisesRequestNWithRingResync' none 'fill_status drops the reason' <<'EOF'
    row.request_reason = request_reason_;
====
    (void)row;
EOF
m C15 rc 'ShmReferenceConsumer.ProducerRestartIsAGap' none 'data ring resync ignored' <<'EOF'
        gap(data_, Ring::kData, r, false);
====
        (void)r;
EOF
m C16 rc 'ShmReferenceConsumer.RioRestartInStream3IsDetectedWithoutARingGap' none 'no Stream 3 restart detection' <<'EOF'
      if (restarted) {
====
      if (false && restarted) {
EOF
m C17 rc 'ShmReferenceConsumer.NoAllocationWhilePolling' none 'allocation on the poll path' <<'EOF'
  std::uint32_t drain_data()
  {
====
  std::uint32_t drain_data()
  {
    ::operator delete(::operator new(1));
EOF
m C18 rc 'ShmReferenceConsumer.DefaultsAreTheProductionRingNames' none 'wrong default ring name' <<'EOF'
  const char * data_name = ring::kDataRing;
====
  const char * data_name = ring::kSpineSessionRing;
EOF

# ------------------------------------------------------------------------------------------
# Baseline: unmutated tests must pass (plain and TSan).
# ------------------------------------------------------------------------------------------
echo "scratch: $WORK"
mkdir -p "$WORK/base"
for t in ring rc; do
  src="$TESTDIR/test_shm_ring.cpp"
  [ "$t" = rc ] && src="$TESTDIR/test_shm_reference_consumer.cpp"
  if ! build "$INC" "$src" "$WORK/base/$t" none > "$WORK/base/$t.build.log" 2>&1 ||
     ! timeout 300 "$WORK/base/$t" > "$WORK/base/$t.run.log" 2>&1; then
    echo "BASELINE FAILED ($t): see $WORK/base" >&2
    exit 1
  fi
done
if ! build "$INC" "$TESTDIR/test_shm_ring.cpp" "$WORK/base/ring_tsan" tsan > "$WORK/base/tsan.build.log" 2>&1 ||
   ! timeout 300 "$WORK/base/ring_tsan" --gtest_filter='ShmRingConcurrent.TwoThreads*' > "$WORK/base/tsan.run.log" 2>&1; then
  echo "BASELINE FAILED (tsan): see $WORK/base" >&2
  exit 1
fi
echo "baseline: PASS"

run_one() {
  local id=$1 dir="$WORK/$1"
  local kind filter san desc src
  { read -r kind; read -r filter; read -r san; read -r desc; } < "$dir/meta"
  rm -rf "$dir/include"
  cp -r "$INC" "$dir/include"
  local hdr="$dir/include/spine_link/shm_ring.hpp"
  src="$TESTDIR/test_shm_ring.cpp"
  if [ "$kind" = rc ]; then
    hdr="$dir/include/spine_link/shm_reference_consumer.hpp"
    src="$TESTDIR/test_shm_reference_consumer.cpp"
  fi
  cp "$dir/patch" "$hdr.mut"
  local verdict
  if ! apply_patch "$hdr" 2> "$dir/patch.log"; then
    verdict="ERROR(patch)"
  elif ! build "$dir/include" "$src" "$dir/bin" "$san" > "$dir/build.log" 2>&1; then
    verdict="ERROR(build)"
  elif timeout 180 "$dir/bin" --gtest_filter="$filter" > "$dir/run.log" 2>&1; then
    verdict="SURVIVED"
  else
    verdict="KILLED"
  fi
  rm -f "$hdr.mut"
  printf '%-4s %-9s %-13s %-5s %s -> %s\n' "$id" "$kind" "$verdict" "$san" "$desc" "$filter" > "$dir/result"
}

for id in "${IDS[@]}"; do
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do
    wait -n
  done
  run_one "$id" &
done
wait

fail=0
for id in "${IDS[@]}"; do
  cat "$WORK/$id/result"
  grep -q ' KILLED ' "$WORK/$id/result" || fail=1
done
total=${#IDS[@]}
killed=$(cat "$WORK"/*/result | grep -c ' KILLED ')
echo "mutations: $total, killed: $killed"
exit $fail
