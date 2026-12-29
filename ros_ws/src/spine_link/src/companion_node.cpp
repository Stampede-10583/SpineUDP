// SpineCompanionNode: the Orin end of the Spine link (docs/spine-link.md).
//
//   Stream 1 (UDP :5801) -> spine/odometry      (SpineOdometry)
//   Stream 3 (UDP :5803) -> spine/triggers      (SpineTrigger, each new trigger once, oldest first)
//   Stream 4 (UDP :5804) -> spine/raw_odometry  (SpineRawOdometry, 4 modules)
//   fused_pose (FusedPose) -> Stream 2 (UDP rio_address:5802)
//   spine/stats (LinkStats) and /diagnostics every stats_period_s; spine/events (LinkEvent)
//
// Shared-memory rings to TavSLAM's process (shm_rings = true; docs/shm-ring.md):
//   /spine.data      producer, receive thread: every Stream 3 and Stream 4 datagram, verbatim
//   /spine.session   producer, ring thread:    the SpineSessionRow, every t_hb and on a change
//   /tavslam.session consumer, ring thread:    TavSLAM's status row (newest)
//   /tavslam.pose    consumer, ring thread:    FusedPose records (pose_source = shm)
// The ring thread polls every ring_poll_period_s (1 ms; v1 polls, Aiden 2026-12-13) and also runs
// the session core's t_hb tick, so a TavSLAM row or a RIO row reaches the core, and a changed row
// reaches NT and /spine.session, within one poll period, not one heartbeat.
//
// Session handshake (session_enabled = true; docs/session-handshake.md, D1 option B): the
// ROS-free SessionCore runs here; its NT rows go through spine_stats on spine/session/orin_tx and
// spine/session/rio_rx. While LIVE the core also gates Stream 2 (layer 2, section 7). Both switches
// default to false: the companion then behaves exactly as before.
//
// Threads: one receive thread epolls the Stream 1, 3 and 4 sockets; the fused_pose callback runs
// on the executor. They share the trigger table and pose pipeline under one mutex. The odometry
// trackers and the trigger stall detector belong to the receive thread alone.
//
// Time: every protocol decision uses RIO time only, the trigger stall check included. The Orin
// clock is used for nothing but the stats cadence, diagnostic stamps and liveness timers (session
// heartbeats and timeouts, ring heartbeats; Aiden 2026-12-08 and D3 2026-12-13). No Orin time is
// ever written into a row, a ring record, a packet or a pose.

#include <arpa/inet.h>
#include <netdb.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "spine_interfaces/msg/fused_pose.hpp"
#include "spine_interfaces/msg/link_event.hpp"
#include "spine_interfaces/msg/link_stats.hpp"
#include "spine_interfaces/msg/spine_odometry.hpp"
#include "spine_interfaces/msg/spine_raw_odometry.hpp"
#include "spine_interfaces/msg/spine_trigger.hpp"
#include "spine_interfaces/msg/session_row.hpp"
#include "spine_link/odometry_tracker.hpp"
#include "spine_link/pose_pipeline.hpp"
#include "spine_link/protocol.hpp"
#include "spine_link/ring_ports.hpp"
#include "spine_link/ring_records.hpp"
#include "spine_link/session_core.hpp"
#include "spine_link/session_rows.hpp"
#include "spine_link/trigger_stall.hpp"
#include "spine_link/trigger_table.hpp"

namespace spine
{

namespace msg = spine_interfaces::msg;

namespace
{

int bind_udp(const std::string & address, int port)
{
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
  }
  const int one = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  const int rcvbuf = 1 << 18;
  ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<std::uint16_t>(port));
  if (::inet_pton(AF_INET, address.c_str(), &addr.sin_addr) != 1) {
    ::close(fd);
    throw std::runtime_error("bind_address must be an IPv4 address: " + address);
  }
  if (::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    const std::string err = std::strerror(errno);
    ::close(fd);
    throw std::runtime_error("bind " + address + ":" + std::to_string(port) + ": " + err);
  }
  return fd;
}

sockaddr_in resolve_ipv4(const std::string & host, int port)
{
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  addrinfo * res = nullptr;
  if (::getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || res == nullptr) {
    throw std::runtime_error("cannot resolve rio_address " + host);
  }
  sockaddr_in addr = *reinterpret_cast<sockaddr_in *>(res->ai_addr);
  ::freeaddrinfo(res);
  addr.sin_port = htons(static_cast<std::uint16_t>(port));
  return addr;
}

// CLOCK_MONOTONIC in ns. Liveness timers only (D3): never data.
std::int64_t mono_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::int64_t seconds_to_ns(double s)
{
  return static_cast<std::int64_t>(s * 1e9);
}

std::uint64_t random_u64()
{
  std::random_device rd;
  const std::uint64_t v = (std::uint64_t{rd()} << 32) ^ std::uint64_t{rd()};
  return v != 0 ? v : 1;
}

session::Config session_config(rclcpp::Node & n)
{
  // All PLACEHOLDER except t_hb, t_to, t_confirm and the back-off (Aiden 2026-12-09/13).
  session::Config c;
  c.t_hb_ns = seconds_to_ns(n.declare_parameter("session_t_hb_s", 0.1));
  c.t_to_ns = seconds_to_ns(n.declare_parameter("session_t_to_s", 0.5));
  c.t_stale_ns = seconds_to_ns(n.declare_parameter("session_t_stale_s", 0.5));
  c.t_req_ns = seconds_to_ns(n.declare_parameter("session_t_req_s", 2.0));
  c.t_confirm_ns = seconds_to_ns(n.declare_parameter("session_t_confirm_s", 1.0));
  c.t_bo0_ns = seconds_to_ns(n.declare_parameter("session_t_bo0_s", 1.0));
  c.t_bo_max_ns = seconds_to_ns(n.declare_parameter("session_t_bo_max_s", 10.0));
  c.t_stable_ns = seconds_to_ns(n.declare_parameter("session_t_stable_s", 10.0));
  c.t_fault_ns = seconds_to_ns(n.declare_parameter("session_t_fault_s", 10.0));
  c.cap_per_minute = static_cast<int>(n.declare_parameter<std::int64_t>("session_cap_per_minute", 6));
  c.fault_failures = static_cast<int>(n.declare_parameter<std::int64_t>("session_fault_failures", 3));
  c.gap_k = static_cast<int>(n.declare_parameter<std::int64_t>("session_gap_k", 2));
  c.trigger_period_s = n.declare_parameter("session_trigger_period_s", 1.0 / 60.0);
  return c;
}

std::string ring_name(const std::string & prefix, const char * base)
{
  // base is "/spine.data" etc.; a prefix (tests) gives "/<prefix>spine.data".
  return prefix.empty() ? std::string(base) : "/" + prefix + std::string(base + 1);
}

}  // namespace

class SpineCompanionNode : public rclcpp::Node
{
public:
  explicit SpineCompanionNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("spine_companion", options),
    pipeline_(
      declare_parameter("max_age_s", 1.4),
      FieldFromMap{
        declare_parameter("field_from_map_x", 0.0),
        declare_parameter("field_from_map_y", 0.0),
        declare_parameter("field_from_map_yaw", 0.0)})
  {
    const auto bind_address = declare_parameter("bind_address", std::string("0.0.0.0"));
    const auto odom_port = declare_parameter<std::int64_t>("odometry_port", protocol::kOdometryPort);
    const auto trig_port = declare_parameter<std::int64_t>("trigger_port", protocol::kTriggerTablePort);
    const auto raw_port =
      declare_parameter<std::int64_t>("raw_odometry_port", protocol::kRawOdometryPort);
    const auto raw_modules = declare_parameter<std::int64_t>(
      "raw_module_count", static_cast<std::int64_t>(protocol::kRawRobotModuleCount));
    if (!protocol::raw_robot_module_count_ok(raw_modules)) {
      // Decision D3 (2026-12-03): this robot is fixed at 4 modules on both ends.
      throw std::invalid_argument(
              "raw_module_count must be " + std::to_string(protocol::kRawRobotModuleCount) +
              ", got " + std::to_string(raw_modules));
    }
    const auto rio_address = declare_parameter("rio_address", std::string("10.105.83.2"));
    const auto rio_port = declare_parameter<std::int64_t>("rio_pose_port", protocol::kVisionPosePort);
    const auto stats_period = declare_parameter("stats_period_s", 1.0);
    shm_rings_ = declare_parameter("shm_rings", false);
    session_enabled_ = declare_parameter("session_enabled", false);
    const auto pose_source = declare_parameter("pose_source", std::string("ros"));
    if (pose_source != "ros" && pose_source != "shm") {
      throw std::invalid_argument("pose_source must be ros or shm, got " + pose_source);
    }
    pose_from_shm_ = pose_source == "shm";
    // Combinations that would silence Stream 2 for good are refused at start (review
    // 2026-12-13): the core needs TavSLAM's status row, which only the ring carries, and TavSLAM
    // withholds every pose unless the session row says live, which needs the handshake.
    if (pose_from_shm_ && !shm_rings_) {
      throw std::invalid_argument("pose_source shm needs shm_rings true");
    }
    if (session_enabled_ && !shm_rings_) {
      throw std::invalid_argument("session_enabled needs shm_rings true (TavSLAM's status ring)");
    }
    if (pose_from_shm_ && !session_enabled_) {
      throw std::invalid_argument(
              "pose_source shm needs session_enabled true (TavSLAM sends no pose without a LIVE "
              "session)");
    }
    const auto ring_prefix = declare_parameter("ring_name_prefix", std::string(""));
    ring_poll_ns_ = seconds_to_ns(declare_parameter("ring_poll_period_s", 0.001));
    const auto scfg = session_config(*this);
    if (!scfg.valid()) {
      throw std::invalid_argument("session_* parameters are inconsistent (see session_core.hpp)");
    }
    const std::int64_t t_to = scfg.t_to_ns;
    const std::int64_t t_hb = scfg.t_hb_ns;
    name_data_ = ring_name(ring_prefix, ring::kDataRing);
    name_session_ = ring_name(ring_prefix, ring::kSpineSessionRing);
    name_tav_session_ = ring_name(ring_prefix, ring::kTavslamSessionRing);
    name_tav_pose_ = ring_name(ring_prefix, ring::kTavslamPoseRing);
    data_ring_ = std::make_unique<shm::ProducerPort>(name_data_.c_str(),
      static_cast<std::uint32_t>(ring::kDataSlotPayload),
      static_cast<std::uint32_t>(ring::kDataCapacity), t_to, t_hb);
    session_ring_ = std::make_unique<shm::ProducerPort>(name_session_.c_str(),
      static_cast<std::uint32_t>(ring::kSessionSlotPayload),
      static_cast<std::uint32_t>(ring::kSessionCapacity), t_to, t_hb);
    status_ring_ = std::make_unique<shm::ConsumerPort>(name_tav_session_.c_str(), t_to, t_hb,
      random_u64());
    pose_ring_ = std::make_unique<shm::ConsumerPort>(name_tav_pose_.c_str(), t_to, t_hb,
      random_u64());
    core_ = std::make_unique<session::SessionCore>(scfg, random_u64(), random_u64());
    if (shm_rings_) {
      const std::int64_t now = mono_ns();
      if (!data_ring_->open(random_u64(), now) || !session_ring_->open(random_u64(), now)) {
        throw std::runtime_error(
          "cannot create the shared-memory rings " + name_data_ + " and " + name_session_ +
          ": " + std::strerror(errno));
      }
    }

    odom_pub_ = create_publisher<msg::SpineOdometry>("spine/odometry", rclcpp::QoS(200));
    trig_pub_ = create_publisher<msg::SpineTrigger>("spine/triggers", rclcpp::QoS(64));
    raw_pub_ = create_publisher<msg::SpineRawOdometry>("spine/raw_odometry", rclcpp::QoS(200));
    event_pub_ = create_publisher<msg::LinkEvent>(
      "spine/events", rclcpp::QoS(100).reliable().transient_local());
    stats_pub_ = create_publisher<msg::LinkStats>("spine/stats", rclcpp::QoS(10));
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    if (!pose_from_shm_) {
      pose_sub_ = create_subscription<msg::FusedPose>(
        "fused_pose", rclcpp::QoS(32),
        [this](msg::FusedPose::UniquePtr m) {
          on_fused_pose({m->controller_timestamp, m->x, m->y, m->theta, m->valid});
        });
    }
    if (session_enabled_) {
      orin_tx_pub_ = create_publisher<msg::SessionRow>("spine/session/orin_tx", rclcpp::QoS(10));
      rio_rx_sub_ = create_subscription<msg::SessionRow>(
        "spine/session/rio_rx", rclcpp::QoS(10),
        [this](msg::SessionRow::UniquePtr m) {on_rio_row(*m);});
    }
    t_hb_ns_ = t_hb;

    rio_addr_ = resolve_ipv4(rio_address, static_cast<int>(rio_port));
    send_fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    odom_fd_ = bind_udp(bind_address, static_cast<int>(odom_port));
    trig_fd_ = bind_udp(bind_address, static_cast<int>(trig_port));
    raw_fd_ = bind_udp(bind_address, static_cast<int>(raw_port));
    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (send_fd_ < 0 || wake_fd_ < 0) {
      throw std::runtime_error(std::string("socket/eventfd: ") + std::strerror(errno));
    }

    stats_timer_ = create_wall_timer(
      std::chrono::duration<double>(stats_period), [this] {publish_stats();});

    rx_thread_ = std::thread([this] {receive_loop();});
    if (shm_rings_ || session_enabled_) {
      // Without the handshake the session ring still carries a row (live = 0), so TavSLAM sees a
      // live producer.
      ring_thread_ = std::thread([this] {ring_loop();});
    }
    RCLCPP_INFO(
      get_logger(),
      "listening on %s:%ld (odometry), :%ld (triggers), :%ld (raw odometry, %ld modules); "
      "poses -> %s:%ld",
      bind_address.c_str(), static_cast<long>(odom_port), static_cast<long>(trig_port),
      static_cast<long>(raw_port), static_cast<long>(raw_modules), rio_address.c_str(),
      static_cast<long>(rio_port));
    if (shm_rings_ || session_enabled_) {
      RCLCPP_INFO(
        get_logger(), "shm rings %s (%s, %s; reading %s%s%s), session handshake %s, poses from %s",
        shm_rings_ ? "on" : "off", name_data_.c_str(), name_session_.c_str(),
        name_tav_session_.c_str(), pose_from_shm_ ? ", " : "",
        pose_from_shm_ ? name_tav_pose_.c_str() : "", session_enabled_ ? "on" : "off",
        pose_source.c_str());
    }
  }

  ~SpineCompanionNode() override
  {
    running_ = false;
    const std::uint64_t one = 1;
    [[maybe_unused]] auto n = ::write(wake_fd_, &one, sizeof(one));
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    if (ring_thread_.joinable()) {
      ring_thread_.join();
    }
    for (int fd : {odom_fd_, trig_fd_, raw_fd_, send_fd_, wake_fd_}) {
      if (fd >= 0) {
        ::close(fd);
      }
    }
  }

private:
  // ---------------------------------------------------------------------------------------
  // Stream 2: fused_pose -> RIO
  // ---------------------------------------------------------------------------------------
  void on_fused_pose(const PoseInput & in)
  {
    std::array<std::uint8_t, protocol::kPoseSize> out{};
    PosePipeline::Verdict v;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Layer 2 of the session gates (session-handshake.md section 7): only a pose whose stamp is
      // bit-for-bit a trigger of this run with triggerSeq >= S, while LIVE. A pose with no fix is
      // left to the pipeline (counted there). The gate runs before the order gate, so a gated pose
      // never advances it. A fault never closes this gate by itself (D4).
      const bool has_fix = in.valid && std::isfinite(in.x) && std::isfinite(in.y) &&
        std::isfinite(in.theta);
      if (session_enabled_ && has_fix) {
        const auto g = core_->gate_pose(in.controller_timestamp);
        core_->count_gate(g);
        if (g != session::GateVerdict::kPass) {
          return;
        }
      }
      v = pipeline_.process(in, table_.has_trigger(), table_.newest_timestamp(), out);
    }
    switch (v) {
      case PosePipeline::Verdict::kNoFix: ++withheld_no_fix_; return;
      case PosePipeline::Verdict::kBadTimestamp: ++withheld_bad_timestamp_; return;
      case PosePipeline::Verdict::kStale: ++withheld_stale_; return;
      case PosePipeline::Verdict::kOutOfOrder: ++withheld_out_of_order_; return;
      case PosePipeline::Verdict::kSend: break;
    }
    const auto n = ::sendto(
      send_fd_, out.data(), out.size(), 0, reinterpret_cast<const sockaddr *>(&rio_addr_),
      sizeof(rio_addr_));
    if (n == static_cast<ssize_t>(out.size())) {
      ++poses_sent_;
    } else {
      ++send_errors_;
    }
  }

  // ---------------------------------------------------------------------------------------
  // Streams 1, 3 and 4: RIO -> companion
  // ---------------------------------------------------------------------------------------
  void receive_loop()
  {
    const int ep = ::epoll_create1(EPOLL_CLOEXEC);
    for (int fd : {odom_fd_, trig_fd_, raw_fd_, wake_fd_}) {
      epoll_event ev{};
      ev.events = EPOLLIN;
      ev.data.fd = fd;
      ::epoll_ctl(ep, EPOLL_CTL_ADD, fd, &ev);
    }
    std::array<epoll_event, 4> events{};
    // One byte larger than the largest packet any stream can carry (Stream 4 at the layout's
    // maximum of 8 modules), and MSG_TRUNC reports the real datagram length, so an oversized
    // datagram is counted as a decode error instead of being truncated.
    std::array<std::uint8_t, protocol::raw_size(protocol::kRawMaxModules) + 1> buf{};
    static_assert(protocol::raw_size(protocol::kRawMaxModules) >= protocol::kTrigSize);
    while (running_) {
      // 50 ms when the data ring is on, so its producer heartbeat (0.1 s) never lapses.
      const int n = ::epoll_wait(ep, events.data(), static_cast<int>(events.size()),
          shm_rings_ ? 50 : 500);
      if (shm_rings_) {
        data_ring_->tick(mono_ns());
        data_fault_.store(static_cast<std::uint32_t>(data_ring_->fault()), std::memory_order_relaxed);
      }
      for (int i = 0; i < n; ++i) {
        const int fd = events[static_cast<std::size_t>(i)].data.fd;
        if (fd == wake_fd_) {
          continue;
        }
        while (true) {
          const ssize_t len = ::recv(fd, buf.data(), buf.size(), MSG_TRUNC);
          if (len < 0) {
            break;  // EAGAIN: drained
          }
          const auto size = static_cast<std::size_t>(len);
          if (fd == odom_fd_) {
            on_odometry_datagram(buf.data(), size);
          } else if (fd == trig_fd_) {
            on_trigger_datagram(buf.data(), size);
          } else if (fd == raw_fd_) {
            on_raw_odometry_datagram(buf.data(), size);
          }
        }
      }
    }
    ::close(ep);
  }

  void on_odometry_datagram(const std::uint8_t * d, std::size_t len)
  {
    const auto p = protocol::decode_odometry(d, len);
    if (!p) {
      ++decode_errors_;
      emit_event(msg::LinkEvent::DECODE_ERROR, kNaN,
        "Stream 1 datagram of " + std::to_string(len) + " B");
      return;
    }
    ++odom_recvd_;
    const auto r = odom_tracker_.process(p->seq, p->timestamp);
    if (r.outcome == OdometryTracker::Outcome::kStale) {
      return;
    }
    if (r.outcome == OdometryTracker::Outcome::kRestart) {
      // Counted in rio_restarts only when Stream 3 sees it, since that is what resets state.
      emit_event(msg::LinkEvent::RIO_RESTART, p->timestamp, "detected on Stream 1");
    }
    if (r.gap > 0) {
      odom_seq_gaps_ += static_cast<std::uint64_t>(r.gap);
      emit_event(msg::LinkEvent::ODOM_GAP, p->timestamp,
        std::to_string(r.gap) + " Stream 1 packets missing");
    }
    auto m = std::make_unique<msg::SpineOdometry>();
    m->seq = p->seq;
    m->controller_timestamp = p->timestamp;
    m->x = p->x;
    m->y = p->y;
    m->theta = p->theta;
    m->vx = p->vx;
    m->vy = p->vy;
    m->omega = p->omega;
    odom_pub_->publish(std::move(m));
  }

  void on_trigger_datagram(const std::uint8_t * d, std::size_t len)
  {
    const auto p = protocol::decode_trigger(d, len);
    if (!p) {
      ++decode_errors_;
      emit_event(msg::LinkEvent::DECODE_ERROR, kNaN,
        "Stream 3 datagram of " + std::to_string(len) + " B");
      return;
    }
    ++trig_recvd_;
    write_data_ring(ring::kStream3, d, len);
    TriggerTable::Result r;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      r = table_.process(*p);
      if (r.restarted) {
        pipeline_.on_rio_restart(table_.newest_timestamp());
        core_->on_stream3_restart(mono_ns());
      }
      if (r.outcome == TriggerTable::Outcome::kNew) {
        for (std::size_t i = 0; i < r.fresh_count; ++i) {
          core_->on_trigger(r.fresh[i].trigger_seq, r.fresh[i].timestamp);
        }
      }
    }
    if (r.outcome == TriggerTable::Outcome::kDecodeError) {
      ++decode_errors_;
      emit_event(msg::LinkEvent::DECODE_ERROR, p->entries[0].timestamp,
        "inconsistent Stream 3 table, packetSeq " + std::to_string(p->packet_seq));
      return;
    }
    if (r.restarted) {
      ++rio_restarts_;
      stall_.reset();  // the never-seen timer restarts with the new run
      trig_stalled_ = false;  // reset() ends any episode without a stall_ended
      last_restart_ts_ = r.fresh[0].timestamp;
      emit_event(msg::LinkEvent::RIO_RESTART, r.fresh[0].timestamp,
        "detected on Stream 3; trigger history reset");
    }
    if (r.missed > 0) {
      triggers_missed_ += static_cast<std::uint64_t>(r.missed);
      emit_event(msg::LinkEvent::TRIGGER_GAP, r.fresh[0].timestamp,
        std::to_string(r.missed) + " triggers never received");
    }
    for (std::size_t i = 0; i < r.fresh_count; ++i) {
      auto m = std::make_unique<msg::SpineTrigger>();
      m->trigger_seq = r.fresh[i].trigger_seq;
      m->packet_seq = p->packet_seq;
      m->controller_timestamp = r.fresh[i].timestamp;
      trig_pub_->publish(std::move(m));
    }
  }

  void on_raw_odometry_datagram(const std::uint8_t * d, std::size_t len)
  {
    const auto p = protocol::decode_raw_odometry(d, len, kRawModules);
    if (!p) {
      ++decode_errors_;
      ++raw_decode_errors_;
      emit_event(msg::LinkEvent::DECODE_ERROR, kNaN,
        "Stream 4 datagram of " + std::to_string(len) + " B (expected " +
        std::to_string(protocol::raw_size(kRawModules)) + ")");
      return;
    }
    ++raw_recvd_;
    write_data_ring(ring::kStream4, d, len);
    const auto r = raw_tracker_.process(p->seq, p->sample_ts);
    if (r.outcome == OdometryTracker::Outcome::kStale) {
      return;
    }
    if (r.outcome == OdometryTracker::Outcome::kRestart) {
      // Like Stream 1: an event only. rio_restarts counts Stream 3 detections.
      stall_.reset();
      trig_stalled_ = false;  // reset() ends any episode without a stall_ended
      emit_event(msg::LinkEvent::RIO_RESTART, p->sample_ts, "detected on Stream 4");
    }
    if (r.gap > 0) {
      raw_seq_gaps_ += static_cast<std::uint64_t>(r.gap);
      emit_event(msg::LinkEvent::RAW_ODOM_GAP, p->sample_ts,
        std::to_string(r.gap) + " Stream 4 packets missing");
    }
    check_trigger_stall(*p);

    auto m = std::make_unique<msg::SpineRawOdometry>();
    m->seq = p->seq;
    m->sample_ts = p->sample_ts;
    m->status = p->status;
    m->module_count = static_cast<std::int32_t>(kRawModules);
    for (std::size_t i = 0; i < kRawModules; ++i) {
      m->drive_pos[i] = p->drive_pos[i];
      m->drive_vel[i] = p->drive_vel[i];
      m->drive_current[i] = p->drive_current[i];
      m->drive_ts[i] = p->drive_ts[i];
      m->steer[i] = p->steer[i];
      m->steer_ts[i] = p->steer_ts[i];
    }
    m->gyro = {p->gyro_x, p->gyro_y, p->gyro_z};
    m->gyro_ts = p->gyro_ts;
    m->accel = {p->accel_x, p->accel_y, p->accel_z};
    m->accel_ts = p->accel_ts;
    m->accum_z = p->accum_z;
    m->yaw = p->yaw;
    m->yaw_ts = p->yaw_ts;
    m->sc_gyro = {p->sc_gx, p->sc_gy, p->sc_gz};
    m->sc_accel = {p->sc_ax, p->sc_ay, p->sc_az};
    m->sc_ts = p->sc_ts;
    raw_pub_->publish(std::move(m));
  }

  // RIO time only: Stream 4 sample_ts against the newest Stream 3 trigger timestamp.
  void check_trigger_stall(const protocol::RawOdometryPacket & p)
  {
    bool has_trigger = false;
    double newest = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      has_trigger = table_.has_trigger();
      newest = table_.newest_timestamp();
    }
    const auto r = stall_.on_raw(p.sample_ts, has_trigger, newest);
    if (r.stall_started) {
      ++trig_stalls_;
      trig_stalled_ = true;
      const bool enabled = (p.status & protocol::kRawStatusEnabled) != 0;
      std::string detail = r.never_seen ?
        "no trigger seen while Stream 4 flows" :
        "no trigger for over 0.5 s of RIO time while Stream 4 flows";
      detail += enabled ? "; robot enabled" :
        "; robot disabled: the pulser may be gated on enable (it must not be)";
      emit_event(msg::LinkEvent::TRIGGER_STALL, p.sample_ts, detail);
      RCLCPP_WARN(get_logger(), "trigger stall: %s", detail.c_str());
    } else if (r.stall_ended) {
      trig_stalled_ = false;
    }
  }

  // ---------------------------------------------------------------------------------------
  // Shared-memory rings and the session handshake
  // ---------------------------------------------------------------------------------------
  // Receive thread only (the data ring's single producer). Datagram bytes verbatim; no time added.
  void write_data_ring(std::uint16_t type, const std::uint8_t * d, std::size_t len)
  {
    if (!shm_rings_ || len > ring::kDataSlotPayload) {
      return;
    }
    data_ring_->write(type, d, static_cast<std::uint16_t>(len), mono_ns());
  }

  // Executor: a /Spine/Session/rio value relayed by spine_stats.
  void on_rio_row(const msg::SessionRow & m)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Read under the lock: the core's calls must see now_ns in order across threads, or a
      // race would look like the clock going backwards.
      const std::int64_t now = mono_ns();
      const auto row = m.present ?
        session::RioRow::parse(m.values.data(), m.values.size()) : std::nullopt;
      if (row) {
        core_->on_rio_row(*row, now);
      } else {
        core_->on_rio_absent(now);
      }
      core_->advance(now);
    }
    // The ring thread sends the changed rows within one poll period (take_changed()).
  }

  // Ring thread: TavSLAM's newest status row into the core.
  void read_status_ring(std::int64_t now)
  {
    {
      bool gap = false;
      if (status_ring_->service(now, gap)) {
        std::array<std::uint8_t, ring::kSessionSlotPayload> buf{};
        std::uint16_t type = 0;
        std::uint16_t len = 0;
        for (int i = 0; i < 8; ++i) {  // a resync or a skip returns at once; read again after it
          const auto r = status_ring_->consumer().read_newest(buf.data(), buf.size(), type, len);
          if (r.status == shm::ReadStatus::kResync) {
            ++ring_resyncs_;
            continue;
          }
          if (r.status == shm::ReadStatus::kNoRoom) {
            skip_record(*status_ring_);  // too long for any row: drop it, never stop on it
            continue;
          }
          if (r.status == shm::ReadStatus::kRecord) {
            const auto row = type == ring::kTavslamStatusRow ?
              session::decode_tavslam_status_row(buf.data(), len) : std::nullopt;
            if (row) {
              log_request(*row);
              std::lock_guard<std::mutex> lock(mutex_);
              core_->on_tavslam_status(*row, mono_ns());
            } else {
              ++ring_records_skipped_;  // unknown type or undecodable newest row
            }
          }
          break;
        }
      }
      if (gap) {
        ++ring_resyncs_;
      }
    }
  }

  // Ring thread: drops the record the consumer could not read into its buffer (kNoRoom), so the
  // loop moves past it instead of stopping on it at every poll.
  void skip_record(shm::ConsumerPort & port)
  {
    std::uint16_t type = 0;
    std::uint16_t len = 0;
    const auto r = port.consumer().skip(type, len);
    if (r.status == shm::ReadStatus::kRecord) {
      ++ring_records_skipped_;
    } else if (r.status == shm::ReadStatus::kResync) {
      ++ring_resyncs_;
    }
  }

  // Ring thread: logs each rise of TavSLAM's request_n with its request_reason. The first row of
  // a TavSLAM instance only seeds the count. Rows read_newest() skipped are not seen, so a jump
  // of more than one is logged once with the newest reason.
  void log_request(const session::TavslamStatusRow & row)
  {
    if (req_seen_ && row.tavslam_instance == req_instance_ && row.request_n > req_n_) {
      RCLCPP_INFO(get_logger(), "TavSLAM requested a new start: request_n %lld (+%lld), reason %u%s",
        static_cast<long long>(row.request_n), static_cast<long long>(row.request_n - req_n_),
        static_cast<unsigned>(row.request_reason),
        row.request_reason == session::kRequestReasonRingResync ? " (RING_RESYNC: ring data lost)" :
        "");
    }
    req_seen_ = true;
    req_instance_ = row.tavslam_instance;
    req_n_ = row.request_n;
  }

  // Ring thread only.
  session::Fault worst_ring_fault() const
  {
    if (!shm_rings_) {
      return session::Fault::kNone;
    }
    const auto data = static_cast<shm::RingFault>(data_fault_.load(std::memory_order_relaxed));
    for (const auto f : {data, session_ring_->fault(), status_ring_->fault(),
        pose_from_shm_ ? pose_ring_->fault() : shm::RingFault::kNone})
    {
      if (f != shm::RingFault::kNone) {
        return static_cast<session::Fault>(static_cast<std::int64_t>(f));
      }
    }
    return session::Fault::kNone;
  }

  // Sends the Orin row (NT relay) and the TavSLAM row (ring) when `always` or on a change.
  void publish_session(std::int64_t now, bool always)
  {
    session::OrinRowArray orin{};
    session::SpineSessionRow srow{};
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      changed = core_->take_changed();
      orin = core_->orin_row();
      srow = core_->spine_row();
      session_state_.store(static_cast<std::uint32_t>(core_->state()), std::memory_order_relaxed);
      session_fault_.store(static_cast<std::uint32_t>(core_->fault()), std::memory_order_relaxed);
    }
    if (!always && !changed) {
      return;
    }
    if (session_enabled_) {
      auto m = std::make_unique<msg::SessionRow>();
      m->values.assign(orin.begin(), orin.end());
      m->present = true;
      orin_tx_pub_->publish(std::move(m));
    }
    if (shm_rings_) {
      std::array<std::uint8_t, session::kSpineRowSize> buf{};
      if (session::encode_spine_session_row(srow, buf.data(), buf.size())) {
        session_ring_->write(ring::kSpineSessionRow, buf.data(),
          static_cast<std::uint16_t>(buf.size()), now);
      }
      session_ring_->tick(now);
    }
  }

  // Ring thread: the single owner of /spine.session (producer), /tavslam.session and
  // /tavslam.pose (consumer), and the session core's heartbeat tick.
  void ring_loop()
  {
    std::int64_t next_tick = mono_ns();
    while (running_) {
      const std::int64_t now = mono_ns();
      if (shm_rings_) {
        read_status_ring(now);
      }
      if (pose_from_shm_) {
        read_pose_ring(now);
      }
      const bool tick = now >= next_tick;
      if (tick) {
        next_tick = now + t_hb_ns_;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        core_->set_ring_fault(worst_ring_fault());
        core_->advance(mono_ns());
      }
      publish_session(now, tick);
      if (shm_rings_) {
        session_ring_->tick(now);
      }
      std::this_thread::sleep_for(std::chrono::nanoseconds(ring_poll_ns_));
    }
  }

  void read_pose_ring(std::int64_t now)
  {
    std::array<std::uint8_t, ring::kPoseSlotPayload> buf{};
    {
      bool gap = false;
      if (pose_ring_->service(now, gap)) {
        for (int i = 0; i < 64; ++i) {
          std::uint16_t type = 0;
          std::uint16_t len = 0;
          const auto r = pose_ring_->consumer().read(buf.data(), buf.size(), type, len);
          if (r.status == shm::ReadStatus::kResync) {
            ++ring_resyncs_;
            continue;
          }
          if (r.status == shm::ReadStatus::kNoRoom) {
            skip_record(*pose_ring_);  // longer than a pose record: drop it, never stop on it
            continue;
          }
          if (r.status != shm::ReadStatus::kRecord) {
            break;
          }
          ring::FusedPoseRecord rec;
          if (type == ring::kFusedPose && ring::decode_fused_pose(buf.data(), len, rec)) {
            on_fused_pose({rec.controller_timestamp, rec.x, rec.y, rec.theta, rec.valid});
          } else {
            ++ring_records_skipped_;  // unknown type or undecodable pose record
          }
        }
      }
      if (gap) {
        ++ring_resyncs_;
      }
    }
  }

  // ---------------------------------------------------------------------------------------
  // Stats, diagnostics and events
  // ---------------------------------------------------------------------------------------
  void emit_event(std::uint8_t kind, double controller_ts, const std::string & detail)
  {
    auto m = std::make_unique<msg::LinkEvent>();
    m->stamp = now();
    m->kind = kind;
    m->controller_timestamp = controller_ts;
    m->detail = detail;
    event_pub_->publish(std::move(m));
  }

  void publish_stats()
  {
    auto s = std::make_unique<msg::LinkStats>();
    s->stamp = now();
    s->poses_sent = poses_sent_;
    s->withheld_no_fix = withheld_no_fix_;
    s->withheld_bad_timestamp = withheld_bad_timestamp_;
    s->withheld_stale = withheld_stale_;
    s->withheld_out_of_order = withheld_out_of_order_;
    s->send_errors = send_errors_;
    s->odom_recvd = odom_recvd_;
    s->odom_seq_gaps = odom_seq_gaps_;
    s->trig_recvd = trig_recvd_;
    s->triggers_missed = triggers_missed_;
    s->decode_errors = decode_errors_;
    s->raw_recvd = raw_recvd_;
    s->raw_seq_gaps = raw_seq_gaps_;
    s->raw_decode_errors = raw_decode_errors_;
    s->trig_stalls = trig_stalls_;
    s->rio_restarts = rio_restarts_;
    s->last_restart_controller_timestamp = last_restart_ts_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto & c = core_->counters();
      s->session_starts = static_cast<std::uint64_t>(c.starts);
      s->session_lives = static_cast<std::uint64_t>(c.lives);
      s->session_failures_total = static_cast<std::uint64_t>(c.failures_total);
      s->session_restarts_rio = static_cast<std::uint64_t>(c.rio_restarts);
      s->session_restarts_tavslam = static_cast<std::uint64_t>(c.tavslam_restarts);
      s->withheld_session_not_live = static_cast<std::uint64_t>(c.gate_not_live);
      s->withheld_session_not_in_table = static_cast<std::uint64_t>(c.gate_not_in_table);
      s->withheld_session_before_start = static_cast<std::uint64_t>(c.gate_before_start);
      s->session_clock_backwards = static_cast<std::uint64_t>(c.clock_backwards);
    }
    if (shm_rings_) {
      // Header loads only (peek), safe from this thread.
      const auto d = data_ring_->counters();
      const auto ss = session_ring_->counters();
      s->ring_written = d.written + ss.written;
      s->ring_unwritten = d.unwritten + ss.unwritten;
      s->ring_full_events = d.full_events + ss.full_events;
      s->ring_not_attached = d.not_attached + ss.not_attached;
    }
    s->ring_resyncs = ring_resyncs_;
    s->ring_records_skipped = ring_records_skipped_;
    s->session_state = session_state_.load(std::memory_order_relaxed);
    s->session_fault = session_fault_.load(std::memory_order_relaxed);

    diagnostic_msgs::msg::DiagnosticArray diag;
    diag.header.stamp = s->stamp;
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "spine_link: companion";
    st.hardware_id = "spine";
    const bool odom_flowing = s->odom_recvd != prev_odom_recvd_;
    const bool trig_flowing = s->trig_recvd != prev_trig_recvd_;
    const bool raw_flowing = s->raw_recvd != prev_raw_recvd_;
    prev_odom_recvd_ = s->odom_recvd;
    prev_trig_recvd_ = s->trig_recvd;
    prev_raw_recvd_ = s->raw_recvd;
    const bool ring_trouble = s->session_fault != 0;
    if (odom_flowing && trig_flowing && raw_flowing && !trig_stalled_ && !ring_trouble) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = "RIO streams flowing";
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      if (!odom_flowing && !trig_flowing && !raw_flowing) {
        st.message = "no traffic from the RIO";
      } else {
        std::string silent;  // e.g. "1, 4"
        if (!odom_flowing) {silent += "1";}
        if (!trig_flowing) {silent += silent.empty() ? "3" : ", 3";}
        if (!raw_flowing) {silent += silent.empty() ? "4" : ", 4";}
        std::string message = silent.empty() ? "" : "no Stream " + silent + " traffic";
        if (trig_stalled_) {
          message += message.empty() ? "trigger stall" : "; trigger stall";
        }
        if (ring_trouble) {
          message += (message.empty() ? "session/ring fault " : "; session/ring fault ") +
            std::to_string(s->session_fault);
        }
        st.message = message;
      }
    }
    const auto kv = [&st](const char * k, std::uint64_t v) {
        diagnostic_msgs::msg::KeyValue e;
        e.key = k;
        e.value = std::to_string(v);
        st.values.push_back(std::move(e));
      };
    kv("posesSent", s->poses_sent);
    kv("withheldNoFix", s->withheld_no_fix);
    kv("withheldBadTimestamp", s->withheld_bad_timestamp);
    kv("withheldStale", s->withheld_stale);
    kv("withheldOutOfOrder", s->withheld_out_of_order);
    kv("sendErrors", s->send_errors);
    kv("odomRecvd", s->odom_recvd);
    kv("odomSeqGaps", s->odom_seq_gaps);
    kv("trigRecvd", s->trig_recvd);
    kv("triggersMissed", s->triggers_missed);
    kv("decodeErrors", s->decode_errors);
    kv("rawRecvd", s->raw_recvd);
    kv("rawSeqGaps", s->raw_seq_gaps);
    kv("rawDecodeErrors", s->raw_decode_errors);
    kv("trigStalls", s->trig_stalls);
    kv("rioRestarts", s->rio_restarts);
    if (shm_rings_ || session_enabled_) {
      kv("sessionState", s->session_state);
      kv("sessionFault", s->session_fault);
      kv("sessionStarts", s->session_starts);
      kv("sessionLives", s->session_lives);
      kv("ringUnwritten", s->ring_unwritten);
      kv("ringFullEvents", s->ring_full_events);
      kv("ringResyncs", s->ring_resyncs);
      kv("ringRecordsSkipped", s->ring_records_skipped);
    }
    diag.status.push_back(std::move(st));

    stats_pub_->publish(std::move(s));
    diag_pub_->publish(diag);
  }

  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  static constexpr std::size_t kRawModules = protocol::kRawRobotModuleCount;

  // Shared between the receive thread, the fused_pose callback, the pose thread and the session
  // timer.
  std::mutex mutex_;
  TriggerTable table_;
  PosePipeline pipeline_;
  std::unique_ptr<session::SessionCore> core_;

  // Rings: each port is used by one thread only (see the file header).
  bool shm_rings_ = false;
  bool session_enabled_ = false;
  bool pose_from_shm_ = false;
  std::int64_t ring_poll_ns_ = 1'000'000;
  std::string name_data_, name_session_, name_tav_session_, name_tav_pose_;
  std::unique_ptr<shm::ProducerPort> data_ring_;      // receive thread
  std::unique_ptr<shm::ProducerPort> session_ring_;   // ring thread
  std::unique_ptr<shm::ConsumerPort> status_ring_;    // ring thread
  std::unique_ptr<shm::ConsumerPort> pose_ring_;      // ring thread
  std::atomic<std::uint32_t> data_fault_{0};
  std::int64_t t_hb_ns_ = 100'000'000;
  std::atomic<std::uint64_t> ring_resyncs_{0};
  std::atomic<std::uint64_t> ring_records_skipped_{0};  // /tavslam.* records dropped unread
  bool req_seen_ = false;               // ring thread: request_n logging
  std::uint64_t req_instance_ = 0;
  std::int64_t req_n_ = 0;
  std::atomic<std::uint32_t> session_state_{0};
  std::atomic<std::uint32_t> session_fault_{0};
  std::thread ring_thread_;

  // Receive thread only.
  OdometryTracker odom_tracker_;
  OdometryTracker raw_tracker_;
  TriggerStallDetector stall_;

  std::atomic<std::uint64_t> poses_sent_{0}, withheld_no_fix_{0}, withheld_bad_timestamp_{0},
    withheld_stale_{0}, withheld_out_of_order_{0}, send_errors_{0}, odom_recvd_{0},
    odom_seq_gaps_{0}, trig_recvd_{0}, triggers_missed_{0}, decode_errors_{0}, rio_restarts_{0},
    raw_recvd_{0}, raw_seq_gaps_{0}, raw_decode_errors_{0}, trig_stalls_{0};
  std::atomic<bool> trig_stalled_{false};
  std::atomic<double> last_restart_ts_{kNaN};
  std::uint64_t prev_odom_recvd_ = 0;
  std::uint64_t prev_trig_recvd_ = 0;
  std::uint64_t prev_raw_recvd_ = 0;

  sockaddr_in rio_addr_{};
  int odom_fd_ = -1;
  int trig_fd_ = -1;
  int raw_fd_ = -1;
  int send_fd_ = -1;
  int wake_fd_ = -1;
  std::atomic<bool> running_{true};
  std::thread rx_thread_;

  rclcpp::Publisher<msg::SpineOdometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<msg::SpineTrigger>::SharedPtr trig_pub_;
  rclcpp::Publisher<msg::SpineRawOdometry>::SharedPtr raw_pub_;
  rclcpp::Publisher<msg::LinkEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<msg::LinkStats>::SharedPtr stats_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<msg::FusedPose>::SharedPtr pose_sub_;
  rclcpp::Publisher<msg::SessionRow>::SharedPtr orin_tx_pub_;
  rclcpp::Subscription<msg::SessionRow>::SharedPtr rio_rx_sub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace spine

RCLCPP_COMPONENTS_REGISTER_NODE(spine::SpineCompanionNode)
