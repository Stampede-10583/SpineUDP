// SyntheticPoseNode: stands in for the adapter + TavSLAM in tests and on the bench.
//
// For each trigger on spine/triggers it makes one "frame" (frame count = triggerSeq), looks the
// frame's timestamp up in its own trigger table by exact triggerSeq (the stand-in for the
// adapter's frame-count lookup), builds a plausible field pose from Stream 1 odometry plus a
// wandering error, and publishes it as FusedPose on fused_pose after a simulated processing
// latency. Varying latency produces out-of-order results, which exercises the companion's order
// gate.
//
// Time: it never generates a protocol timestamp. Every controller_timestamp it publishes is a
// trigger's float64, copied. The Orin steady clock only schedules releases (simulated latency).
//
// fake_tavslam_shm = true (session integration test and bench): it also plays TavSLAM's side of
// the shared-memory rings. It reads /spine.data and /spine.session with the reference consumer
// (shm_reference_consumer.hpp), keeps its own trigger table from the Stream 3 records, writes its
// status row to /tavslam.session every 0.1 s (ready, and FOUND/NOT_FOUND for a pending start,
// checked against its OWN table: equal stamp bits and a gap of at least 1.5 periods before S), and
// writes poses to /tavslam.pose instead of fused_pose, only while the session row says live = 1 for
// this instance and the pose's trigger is >= start_seq (TavSLAM's withholding rule, R17-10).
//
// Fault injection (all probabilities per trigger):
//   drop_probability     no result at all (a frame the pipeline lost)
//   invalid_probability  FusedPose with valid = false (no fix)
//   stale_probability    result held back stale_delay_s, past the companion's max_age_s

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "spine_interfaces/msg/fused_pose.hpp"
#include "spine_interfaces/msg/spine_odometry.hpp"
#include "spine_interfaces/msg/spine_trigger.hpp"
#include "spine_link/ring_ports.hpp"
#include "spine_link/ring_records.hpp"
#include "spine_link/se2.hpp"
#include "spine_link/session_rows.hpp"
#include "spine_link/shm_reference_consumer.hpp"

namespace spine
{

namespace msg = spine_interfaces::msg;
using SteadyTime = std::chrono::steady_clock::time_point;

class SyntheticPoseNode : public rclcpp::Node
{
public:
  explicit SyntheticPoseNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("spine_synthetic_pose", options)
  {
    field_start_ = {
      declare_parameter("field_start_x", 2.0),
      declare_parameter("field_start_y", 4.0),
      declare_parameter("field_start_theta", 0.0)};
    latency_mean_s_ = declare_parameter("latency_mean_s", 0.045);
    latency_jitter_s_ = declare_parameter("latency_jitter_s", 0.025);
    drop_p_ = declare_parameter("drop_probability", 0.0);
    invalid_p_ = declare_parameter("invalid_probability", 0.0);
    stale_p_ = declare_parameter("stale_probability", 0.0);
    stale_delay_s_ = declare_parameter("stale_delay_s", 2.0);
    ou_rate_ = declare_parameter("wander_reversion_per_s", 0.5);
    ou_sigma_xy_ = declare_parameter("wander_sigma_xy", 0.03);
    ou_sigma_theta_ = declare_parameter("wander_sigma_theta", 0.01);
    noise_xy_ = declare_parameter("noise_xy", 0.005);
    noise_theta_ = declare_parameter("noise_theta", 0.002);
    const auto seed = declare_parameter<std::int64_t>("seed", 10583);
    rng_.seed(seed != 0 ? static_cast<std::uint64_t>(seed) : std::random_device{}());

    fake_tavslam_ = declare_parameter("fake_tavslam_shm", false);
    const auto prefix = declare_parameter("ring_name_prefix", std::string(""));
    fake_ready_ = declare_parameter("fake_tavslam_ready", true);
    // Tests only: a TavSLAM that ignores the session and sends every pose, so that only the
    // companion's own Stream 2 gate (layer 2) stands between it and the RIO.
    fake_ignore_live_ = declare_parameter("fake_tavslam_ignore_live", false);
    if (fake_tavslam_) {
      start_fake_tavslam(prefix);
    }
    pose_pub_ = create_publisher<msg::FusedPose>("fused_pose", rclcpp::QoS(32));
    odom_sub_ = create_subscription<msg::SpineOdometry>(
      "spine/odometry", rclcpp::QoS(200),
      [this](msg::SpineOdometry::UniquePtr m) {on_odometry(*m);});
    trig_sub_ = create_subscription<msg::SpineTrigger>(
      "spine/triggers", rclcpp::QoS(64),
      [this](msg::SpineTrigger::UniquePtr m) {on_trigger(*m);});
    release_timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {release_due();});
  }

private:
  struct OdomSample
  {
    double ts;
    Pose2 pose;
  };

  struct Pending
  {
    SteadyTime due;
    msg::FusedPose pose;
  };

  void on_odometry(const msg::SpineOdometry & m)
  {
    if (!odom_.empty() && m.controller_timestamp < odom_.back().ts) {
      reset_run();  // RIO time went backwards: new RIO run
    }
    odom_.push_back({m.controller_timestamp, {m.x, m.y, m.theta}});
    while (odom_.size() > 600) {  // 3 s at 200 Hz
      odom_.pop_front();
    }
  }

  void on_trigger(const msg::SpineTrigger & t)
  {
    if (!trigger_table_.empty() && t.trigger_seq <= trigger_table_.rbegin()->first) {
      reset_run();  // triggerSeq went backwards: new RIO run
    }
    trigger_table_[t.trigger_seq] = t.controller_timestamp;
    while (trigger_table_.size() > 128) {
      trigger_table_.erase(trigger_table_.begin());
    }

    // The camera frame this trigger exposed. Its frame count equals its triggerSeq here; a real
    // adapter derives the count from the camera and maps it with an explicit alignment.
    const std::int64_t frame_count = t.trigger_seq;

    // ===================================================================================
    // ONE TRUE CLOCK - DO NOT TOUCH THIS TIMESTAMP
    //
    // The frame's timestamp is the RIO float64 of the trigger with exactly this triggerSeq,
    // copied. No nearest match, no interpolation, no Orin clock. It travels on unchanged in
    // FusedPose.controller_timestamp and the companion writes its exact 8 bytes to Stream 2.
    // ===================================================================================
    const auto it = trigger_table_.find(frame_count);
    if (it == trigger_table_.end()) {
      return;  // no matching trigger: drop the frame, never guess
    }
    const double controller_timestamp = it->second;

    const auto sample = nearest_odometry(controller_timestamp);  // RIO time vs RIO time
    if (!sample) {
      return;  // no odometry yet
    }
    if (!odom_origin_) {
      odom_origin_ = sample->pose;
    }
    advance_wander(controller_timestamp);

    if (uniform_(rng_) < drop_p_) {
      return;
    }
    Pose2 truth = compose(field_start_, relative(*odom_origin_, sample->pose));
    msg::FusedPose out;
    out.controller_timestamp = controller_timestamp;
    out.trigger_seq = t.trigger_seq;
    out.x = truth.x + wander_.x + noise_xy_ * normal_(rng_);
    out.y = truth.y + wander_.y + noise_xy_ * normal_(rng_);
    out.theta = wrap_angle(truth.theta + wander_.theta + noise_theta_ * normal_(rng_));
    out.valid = uniform_(rng_) >= invalid_p_;

    double latency = latency_mean_s_ + latency_jitter_s_ * (2.0 * uniform_(rng_) - 1.0);
    if (uniform_(rng_) < stale_p_) {
      latency = stale_delay_s_;
    }
    const auto due = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(std::max(0.0, latency)));
    pending_.push_back({due, out});
  }

  void release_due()
  {
    const auto now = std::chrono::steady_clock::now();
    // Release in due-time order, which is not trigger order when latencies differ.
    std::stable_sort(pending_.begin(), pending_.end(),
      [](const Pending & a, const Pending & b) {return a.due < b.due;});
    while (!pending_.empty() && pending_.front().due <= now) {
      if (fake_tavslam_) {
        publish_shm_pose(pending_.front().pose);
      } else {
        pose_pub_->publish(std::make_unique<msg::FusedPose>(pending_.front().pose));
      }
      pending_.pop_front();
    }
    if (fake_tavslam_) {
      fake_tavslam_tick();
    }
  }

  // ---------------------------------------------------------------------------------------
  // Fake TavSLAM over the shared-memory rings (all on the executor thread: one thread per ring)
  // ---------------------------------------------------------------------------------------
  struct RingHandler
  {
    SyntheticPoseNode * self;
    void on_stream3(const protocol::TriggerPacket &) {}
    void on_trigger(std::int64_t seq, double ts) {self->fake_on_trigger(seq, ts);}
    void on_stream4(const protocol::RawOdometryPacket &) {}
    void on_session_row(const session::SpineSessionRow & r) {self->session_row_ = r;}
    void on_gap(shm::ReferenceConsumer<RingHandler>::Ring, const shm::ReadResult &, bool)
    {
      self->fake_table_.clear();  // a gap: drop stream state (the consumer raises request_n)
      ++self->gaps_;
    }
  };

  static std::int64_t mono_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void start_fake_tavslam(const std::string & prefix)
  {
    auto name = [&prefix](const char * base) {
        return prefix.empty() ? std::string(base) : "/" + prefix + std::string(base + 1);
      };
    names_[0] = name(ring::kDataRing);
    names_[1] = name(ring::kSpineSessionRing);
    names_[2] = name(ring::kTavslamSessionRing);
    names_[3] = name(ring::kTavslamPoseRing);
    shm::ReferenceConsumerConfig cfg;
    cfg.data_name = names_[0].c_str();
    cfg.session_name = names_[1].c_str();
    // Ids come from std::random_device, never from the pose-noise seed: a restart that reused
    // them was invisible to the companion (hardware check 2026-12-14).
    std::mt19937_64 ids(shm::detail::random_seed());
    cfg.seed = ids() | 1u;
    handler_ = std::make_unique<RingHandler>(RingHandler{this});
    consumer_ = std::make_unique<shm::ReferenceConsumer<RingHandler>>(*handler_, cfg);
    status_ring_ = std::make_unique<shm::ProducerPort>(names_[2].c_str(),
      static_cast<std::uint32_t>(ring::kSessionSlotPayload),
      static_cast<std::uint32_t>(ring::kSessionCapacity), 500'000'000, 100'000'000);
    pose_ring_ = std::make_unique<shm::ProducerPort>(names_[3].c_str(),
      static_cast<std::uint32_t>(ring::kPoseSlotPayload),
      static_cast<std::uint32_t>(ring::kPoseCapacity), 500'000'000, 100'000'000);
    instance_ = ids() | 1u;
    const auto now = mono_ns();
    if (!status_ring_->open(ids() | 1u, now) || !pose_ring_->open(ids() | 1u, now)) {
      throw std::runtime_error("fake TavSLAM: cannot create " + names_[2] + " / " + names_[3]);
    }
    next_status_ns_ = now;
  }

  void fake_on_trigger(std::int64_t seq, double ts)
  {
    if (!fake_table_.empty() && seq <= fake_table_.rbegin()->first) {
      fake_table_.clear();  // triggerSeq went backwards: a new RIO run, as TavSLAM resets
    }
    fake_table_[seq] = ts;
    while (fake_table_.size() > 256) {
      fake_table_.erase(fake_table_.begin());
    }
  }

  void fake_tavslam_tick()
  {
    const auto now = mono_ns();
    consumer_->poll(now);
    pose_ring_->tick(now);
    if (now < next_status_ns_) {
      return;
    }
    next_status_ns_ = now + 100'000'000;
    session::TavslamStatusRow st;
    st.tavslam_instance = instance_;
    st.counter = ++status_counter_;
    st.ready = fake_ready_ ? 1 : 0;
    st.ready_cam_mask = 0x1;
    st.locked_cam_mask = 0x1;
    consumer_->fill_status(st);
    // Confirm the pending start against OUR table (TavSLAM's FOUND rule, simplified: S with equal
    // bits and a gap of at least 1.5 periods before it).
    const auto & r = session_row_;
    if (r.start_seq >= 0 && r.session_n > 0) {
      st.matched_session_n = r.session_n;
      st.matched_orin_sid = r.orin_sid;
      st.matched_start_seq = r.start_seq;
      const auto s = fake_table_.find(r.start_seq);
      const auto p = fake_table_.find(r.start_seq - 1);
      if (s == fake_table_.end() || p == fake_table_.end()) {
        st.match_outcome = static_cast<std::uint8_t>(session::MatchOutcome::kPending);
      } else {
        st.matched_start_stamp_bits = std::bit_cast<std::uint64_t>(s->second);
        const bool gap = s->second - p->second >= 1.5 / 60.0;
        st.match_outcome = static_cast<std::uint8_t>(
          gap ? session::MatchOutcome::kFound : session::MatchOutcome::kNotFound);
      }
    }
    std::array<std::uint8_t, session::kTavRowSize> buf{};
    if (session::encode_tavslam_status_row(st, buf.data(), buf.size())) {
      status_ring_->write(ring::kTavslamStatusRow, buf.data(),
        static_cast<std::uint16_t>(buf.size()), now);
    }
  }

  void publish_shm_pose(const msg::FusedPose & m)
  {
    const auto & r = session_row_;
    // TavSLAM withholds unless the session it reads is LIVE for this instance and the pose's
    // trigger is S or later (R17-10).
    if (!fake_ignore_live_ &&
      (!r.live || r.for_tavslam_instance != instance_ || m.trigger_seq < r.start_seq))
    {
      ++withheld_not_live_;
      return;
    }
    ring::FusedPoseRecord rec;
    rec.controller_timestamp = m.controller_timestamp;  // the trigger's float64, copied
    rec.trigger_seq = m.trigger_seq;
    rec.x = m.x;
    rec.y = m.y;
    rec.theta = m.theta;
    rec.valid = m.valid;
    std::array<std::uint8_t, ring::kPoseRecSize> buf{};
    ring::encode_fused_pose(rec, buf.data());
    pose_ring_->write(ring::kFusedPose, buf.data(), static_cast<std::uint16_t>(buf.size()),
      mono_ns());
  }

  std::optional<OdomSample> nearest_odometry(double ts) const
  {
    if (odom_.empty()) {
      return std::nullopt;
    }
    const auto it = std::lower_bound(odom_.begin(), odom_.end(), ts,
        [](const OdomSample & s, double t) {return s.ts < t;});
    if (it == odom_.begin()) {
      return *it;
    }
    if (it == odom_.end()) {
      return odom_.back();
    }
    const auto prev = std::prev(it);
    return (ts - prev->ts <= it->ts - ts) ? *prev : *it;
  }

  // Ornstein-Uhlenbeck random walk in x, y and theta, stepped by the RIO-time gap between
  // consecutive triggers (exact discretisation, so any dt is fine).
  void advance_wander(double trigger_ts)
  {
    if (!last_trigger_ts_) {
      last_trigger_ts_ = trigger_ts;
      return;
    }
    const double dt = std::max(0.0, trigger_ts - *last_trigger_ts_);
    last_trigger_ts_ = trigger_ts;
    // With no reversion (rate 0) this is a plain random walk: decay 1, spread sqrt(dt).
    const double decay = std::exp(-ou_rate_ * dt);
    const double spread = ou_rate_ > 0.0 ?
      std::sqrt((1.0 - decay * decay) / (2.0 * ou_rate_)) : std::sqrt(dt);
    wander_.x = wander_.x * decay + ou_sigma_xy_ * spread * normal_(rng_);
    wander_.y = wander_.y * decay + ou_sigma_xy_ * spread * normal_(rng_);
    wander_.theta = wander_.theta * decay + ou_sigma_theta_ * spread * normal_(rng_);
  }

  void reset_run()
  {
    trigger_table_.clear();
    odom_.clear();
    odom_origin_.reset();
    last_trigger_ts_.reset();
    pending_.clear();
    wander_ = {};
  }

  Pose2 field_start_;
  double latency_mean_s_, latency_jitter_s_, drop_p_, invalid_p_, stale_p_, stale_delay_s_;
  double ou_rate_, ou_sigma_xy_, ou_sigma_theta_, noise_xy_, noise_theta_;

  std::mt19937_64 rng_;
  std::uniform_real_distribution<double> uniform_{0.0, 1.0};
  std::normal_distribution<double> normal_{0.0, 1.0};

  std::map<std::int64_t, double> trigger_table_;  // triggerSeq -> RIO float64
  std::deque<OdomSample> odom_;
  std::optional<Pose2> odom_origin_;
  std::optional<double> last_trigger_ts_;
  Pose2 wander_;
  std::deque<Pending> pending_;

  bool fake_tavslam_ = false;
  bool fake_ready_ = true;
  bool fake_ignore_live_ = false;
  std::array<std::string, 4> names_;
  std::unique_ptr<RingHandler> handler_;
  std::unique_ptr<shm::ReferenceConsumer<RingHandler>> consumer_;
  std::unique_ptr<shm::ProducerPort> status_ring_;
  std::unique_ptr<shm::ProducerPort> pose_ring_;
  std::map<std::int64_t, double> fake_table_;
  session::SpineSessionRow session_row_{};
  std::uint64_t instance_ = 0;
  std::uint64_t status_counter_ = 0;
  std::uint64_t gaps_ = 0;
  std::uint64_t withheld_not_live_ = 0;
  std::int64_t next_status_ns_ = 0;

  rclcpp::Publisher<msg::FusedPose>::SharedPtr pose_pub_;
  rclcpp::Subscription<msg::SpineOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<msg::SpineTrigger>::SharedPtr trig_sub_;
  rclcpp::TimerBase::SharedPtr release_timer_;
};

}  // namespace spine

RCLCPP_COMPONENTS_REGISTER_NODE(spine::SyntheticPoseNode)
