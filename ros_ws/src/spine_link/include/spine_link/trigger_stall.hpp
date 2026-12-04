// Trigger stall check: notices when the camera trigger train stops while the RIO is otherwise
// alive, e.g. a production pulser that is (wrongly) gated on robot enable (decision R17-5 says it
// must not be). RIO time only: it compares Stream 4 sample_ts with Stream 3 trigger timestamps,
// never with an Orin clock.
//
// A stall is "Stream 4 has been flowing for more than threshold_s of RIO time since it (re)started,
// and either no trigger has been seen at all, or the newest trigger is more than threshold_s older
// than the newest Stream 4 sample". The grace period after a (re)start keeps a robot-program
// restart, where Stream 4 can resume a few packets before Stream 3, from counting as a stall.
//
// Call on_raw() for every accepted (not stale) Stream 4 packet. Call reset() when either stream
// detects a RIO restart: the never-seen timer then restarts from the next Stream 4 packet.
#pragma once

#include <cmath>

namespace spine
{

class TriggerStallDetector
{
public:
  static constexpr double kDefaultThresholdS = 0.5;

  struct Result
  {
    bool stall_started = false;  // this packet began a stall episode (count it once)
    bool stall_ended = false;    // a trigger newer than the threshold arrived; episode over
    bool never_seen = false;     // the episode is the "no trigger ever seen" kind
  };

  explicit TriggerStallDetector(double threshold_s = kDefaultThresholdS)
  : threshold_s_(threshold_s) {}

  Result on_raw(double sample_ts, bool has_trigger, double newest_trigger_ts)
  {
    Result r;
    if (std::isnan(sample_ts)) {
      return r;
    }
    if (!have_first_) {
      have_first_ = true;
      first_ts_ = sample_ts;
    }
    const bool flowing_long_enough = sample_ts - first_ts_ > threshold_s_;
    const bool trigger_old = !has_trigger || sample_ts - newest_trigger_ts > threshold_s_;
    const bool stalled = flowing_long_enough && trigger_old;
    if (stalled && !stalled_) {
      r.stall_started = true;
      r.never_seen = !has_trigger;
    } else if (!stalled && stalled_) {
      r.stall_ended = true;
    }
    stalled_ = stalled;
    return r;
  }

  void reset()
  {
    have_first_ = false;
    stalled_ = false;
  }

  bool stalled() const {return stalled_;}

private:
  double threshold_s_;
  bool have_first_ = false;
  double first_ts_ = 0.0;
  bool stalled_ = false;
};

}  // namespace spine
