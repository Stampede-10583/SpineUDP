// bench_ring_hop: T4 MEASUREMENT ONLY, not a gtest and not part of the link.
//
// Two processes (fork) over a real shm_open region. The producer writes a session-row-sized
// record (88 B) every 100 ms carrying its CLOCK_MONOTONIC send time; the consumer polls in one
// of several modes and records receive - send. In ping-pong mode the consumer echoes each row
// back on a second ring (SpineSessionRow type out, TavslamStatusRow type back) and the producer
// records the round trip, polling the return ring in the same mode.
//
// CLOCK: this harness reads CLOCK_MONOTONIC to measure latency. That is test-harness use of the
// clock only; nothing in the link uses an Orin clock for protocol time (D3), and the ring itself
// never reads a clock.
//
// Usage: bench_ring_hop --mode spin|sleep100us|sleep1ms|sleep10ms|sleepspin
//                       [--seconds N] [--period-ms P] [--margin-ms M] [--pingpong]
// Prints count and p50/p90/p99/p99.9/max in microseconds.
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "spine_link/protocol.hpp"
#include "spine_link/ring_records.hpp"
#include "spine_link/shm_ring.hpp"

namespace
{
using namespace spine::shm;
namespace ring = spine::ring;

constexpr std::uint16_t kRowLen = 88;
constexpr std::uint16_t kEndType = 7;
constexpr std::uint32_t kSlot = static_cast<std::uint32_t>(kSlotHeaderBytes + ring::kSessionSlotPayload);
constexpr std::uint32_t kCap = static_cast<std::uint32_t>(ring::kSessionCapacity);
constexpr std::int64_t kNoTimeout = std::int64_t{1} << 62;

enum class Mode { kSpin, kSleep100us, kSleep1ms, kSleep10ms, kSleepSpin };

std::int64_t mono_ns()  // test-harness clock read (see header comment)
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

void sleep_ns(std::int64_t ns)
{
  timespec ts{static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
  clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);
}

void sleep_until(std::int64_t abs_ns)
{
  timespec ts{static_cast<time_t>(abs_ns / 1'000'000'000),
    static_cast<long>(abs_ns % 1'000'000'000)};
  clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
}

inline void cpu_relax()
{
#if defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#elif defined(__aarch64__)
  asm volatile("yield");
#endif
}

// One idle step between polls.
//   spin: no sleep. sleepN: fixed sleep. sleepspin: after a record, sleep until
//   (anchor + period - margin), then spin until the next record; if nothing arrives by
//   anchor + 2 periods, fall back to 1 ms sleeps. `anchor` is the last receive time (consumer)
//   or, for the ping-pong producer waiting for its reply, the send time with period 0 (spin).
struct Poller
{
  Mode mode;
  std::int64_t period_ns;
  std::int64_t margin_ns = 2'000'000;
  std::int64_t anchor = 0;

  void idle()
  {
    switch (mode) {
      case Mode::kSpin:
        cpu_relax();
        return;
      case Mode::kSleep100us:
        sleep_ns(100'000);
        return;
      case Mode::kSleep1ms:
        sleep_ns(1'000'000);
        return;
      case Mode::kSleep10ms:
        sleep_ns(10'000'000);
        return;
      case Mode::kSleepSpin: {
          const std::int64_t now = mono_ns();
          if (anchor == 0 || now > anchor + 2 * period_ns) {
            sleep_ns(1'000'000);
          } else if (now < anchor + period_ns - margin_ns) {
            sleep_until(anchor + period_ns - margin_ns);
          } else {
            cpu_relax();
          }
          return;
        }
    }
  }
};

bool parse_mode(const char * s, Mode & m)
{
  struct { const char * n; Mode m; } t[] = {
    {"spin", Mode::kSpin}, {"sleep100us", Mode::kSleep100us}, {"sleep1ms", Mode::kSleep1ms},
    {"sleep10ms", Mode::kSleep10ms}, {"sleepspin", Mode::kSleepSpin}};
  for (const auto & e : t) {
    if (std::strcmp(s, e.n) == 0) {
      m = e.m;
      return true;
    }
  }
  return false;
}

struct Ring
{
  char name[64];
  ShmRegion region;
  RingView view;
  bool create(const char * n)
  {
    std::snprintf(name, sizeof(name), "%s", n);
    ShmRegion::unlink(name);
    return region.create_or_open(name, RingView::bytes_for(kSlot, kCap)) &&
           view.init(region.data(), region.size(), kSlot, kCap) == RingView::Status::kOk;
  }
};

// Opens a ring created by the other process and attaches a consumer, retrying.
bool open_consumer(const char * name, ShmRegion & reg, Consumer *& c, std::uint64_t session)
{
  for (int i = 0; i < 5000; ++i) {
    if (reg.is_open() || reg.open_existing(name)) {
      if (c == nullptr) {
        c = new Consumer(reg.data(), reg.size(), ConsumerConfig{kNoTimeout});
      }
      if (c->attach(session, 0) == AttachResult::kOk) {
        return true;
      }
    }
    sleep_ns(1'000'000);
  }
  return false;
}

void wait_attached(Producer & p, std::uint16_t type)
{
  std::uint8_t b[kRowLen] = {};
  while (p.write(type, b, kRowLen, 0) == WriteResult::kNotAttached) {  // a warm-up record
    sleep_ns(1'000'000);
  }
}

void report(const char * what, const char * mode, std::vector<std::int64_t> & v,
  std::uint64_t anomalies)
{
  std::sort(v.begin(), v.end());
  auto pct = [&](double q) {
      if (v.empty()) {
        return 0.0;
      }
      std::size_t k = static_cast<std::size_t>(q * static_cast<double>(v.size()) + 0.999999);
      k = k == 0 ? 0 : k - 1;
      k = std::min(k, v.size() - 1);
      return static_cast<double>(v[k]) / 1000.0;
    };
  std::printf(
    "%-9s mode=%-10s count=%zu p50=%.1f p90=%.1f p99=%.1f p99.9=%.1f max=%.1f us anomalies=%llu\n",
    what, mode, v.size(), pct(0.50), pct(0.90), pct(0.99), pct(0.999),
    v.empty() ? 0.0 : static_cast<double>(v.back()) / 1000.0,
    static_cast<unsigned long long>(anomalies));
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char ** argv)
{
  Mode mode = Mode::kSpin;
  const char * mode_name = "spin";
  double seconds = 60.0;
  std::int64_t period_ns = 100'000'000;
  bool pingpong = false;
  std::int64_t margin_ns = 2'000'000;  // sleepspin: wake this long before the next row is due
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
      mode_name = argv[++i];
      if (!parse_mode(mode_name, mode)) {
        std::fprintf(stderr, "unknown mode %s\n", mode_name);
        return 2;
      }
    } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
      seconds = std::atof(argv[++i]);
    } else if (std::strcmp(argv[i], "--period-ms") == 0 && i + 1 < argc) {
      period_ns = static_cast<std::int64_t>(std::atof(argv[++i]) * 1e6);
    } else if (std::strcmp(argv[i], "--margin-ms") == 0 && i + 1 < argc) {
      margin_ns = static_cast<std::int64_t>(std::atof(argv[++i]) * 1e6);
    } else if (std::strcmp(argv[i], "--pingpong") == 0) {
      pingpong = true;
    } else {
      std::fprintf(stderr,
        "usage: %s --mode spin|sleep100us|sleep1ms|sleep10ms|sleepspin [--seconds N] "
        "[--period-ms P] [--margin-ms M] [--pingpong]\n", argv[0]);
      return 2;
    }
  }
  const std::int64_t n_rows = static_cast<std::int64_t>(seconds * 1e9 / static_cast<double>(period_ns));
  char out_name[64];
  char back_name[64];
  std::snprintf(out_name, sizeof(out_name), "/spine.bench.out.%d", static_cast<int>(getpid()));
  std::snprintf(back_name, sizeof(back_name), "/spine.bench.back.%d", static_cast<int>(getpid()));

  // The parent creates both rings (it is the producer of `out`; the child produces `back`).
  Ring out;
  Ring back;
  if (!out.create(out_name) || !back.create(back_name)) {
    std::fprintf(stderr, "shm setup failed\n");
    return 1;
  }

  const pid_t pid = fork();
  if (pid < 0) {
    return 1;
  }
  if (pid == 0) {
    // ---------------- child: consumer of `out` (one-way: measures; ping-pong: echoes) --------
    ShmRegion reg;
    Consumer * c = nullptr;
    if (!open_consumer(out_name, reg, c, 0xC0FFEE)) {
      _exit(3);
    }
    Producer echo(back.view, ProducerConfig{kNoTimeout});
    if (pingpong && !echo.begin(0xEC40, 0)) {
      _exit(4);
    }
    std::vector<std::int64_t> lat;
    lat.reserve(static_cast<std::size_t>(n_rows) + 16);
    std::uint64_t anomalies = 0;
    Poller poll{mode, period_ns, margin_ns};
    std::uint8_t buf[256];
    std::uint16_t type = 0;
    std::uint16_t len = 0;
    for (;;) {
      const ReadResult r = c->read(buf, sizeof(buf), type, len);
      if (r.status == ReadStatus::kRecord) {
        const std::int64_t rx = mono_ns();
        poll.anchor = rx;
        if (type == kEndType) {
          break;
        }
        const std::int64_t tx = spine::protocol::load_le_i64(buf);
        if (tx == 0) {
          continue;  // warm-up record
        }
        if (pingpong) {
          if (echo.write(ring::kTavslamStatusRow, buf, kRowLen, 0) != WriteResult::kWritten) {
            ++anomalies;
          }
        } else {
          lat.push_back(rx - tx);
        }
      } else if (r.status == ReadStatus::kEmpty) {
        poll.idle();
      } else {
        ++anomalies;
      }
      if (pingpong && !echo.attached()) {
        echo.heartbeat(0);  // picks up the parent's attach
      }
    }
    if (!pingpong) {
      report("one-way", mode_name, lat, anomalies);
    } else if (anomalies != 0) {
      std::fprintf(stderr, "echo anomalies=%llu\n", static_cast<unsigned long long>(anomalies));
    }
    _exit(0);
  }

  // ---------------- parent: producer of `out` (ping-pong: also consumer of `back`) ----------
  Producer prod(out.view, ProducerConfig{kNoTimeout});
  prod.begin(0xB0B, 0);
  wait_attached(prod, ring::kSpineSessionRow);
  ShmRegion back_reg;
  Consumer * bc = nullptr;
  if (pingpong) {
    if (!open_consumer(back_name, back_reg, bc, 0xBACC)) {
      kill(pid, SIGKILL);
      return 1;
    }
  }
  std::vector<std::int64_t> rtt;
  rtt.reserve(static_cast<std::size_t>(n_rows) + 16);
  std::uint64_t anomalies = 0;
  Poller poll{mode, period_ns};
  std::uint8_t row[kRowLen];
  std::uint8_t buf[256];
  std::int64_t next = mono_ns() + period_ns;
  for (std::int64_t i = 0; i < n_rows; ++i) {
    sleep_until(next);
    std::memset(row, static_cast<int>(i & 0xFF), sizeof(row));
    const std::int64_t tx = mono_ns();
    spine::protocol::store_le_i64(row, tx);
    if (prod.write(ring::kSpineSessionRow, row, kRowLen, 0) != WriteResult::kWritten) {
      ++anomalies;
    }
    next += period_ns;
    if (pingpong) {
      // Wait for this row's echo, polling in the same mode; the reply is due now, so
      // sleepspin spins from the send time.
      poll.anchor = tx;
      poll.period_ns = 0;
      poll.margin_ns = 0;
      for (;;) {
        std::uint16_t type = 0;
        std::uint16_t len = 0;
        const ReadResult r = bc->read(buf, sizeof(buf), type, len);
        if (r.status == ReadStatus::kRecord) {
          const std::int64_t rx = mono_ns();
          if (spine::protocol::load_le_i64(buf) == tx) {
            rtt.push_back(rx - tx);
            break;
          }
          ++anomalies;
        } else if (r.status != ReadStatus::kEmpty) {
          ++anomalies;
        } else if (mono_ns() > next) {
          ++anomalies;  // no echo within one period
          break;
        } else if (mode == Mode::kSleepSpin) {
          cpu_relax();
        } else {
          poll.idle();
        }
      }
    }
  }
  std::memset(row, 0, sizeof(row));
  while (prod.write(kEndType, row, kRowLen, 0) != WriteResult::kWritten) {
    sleep_ns(1'000'000);
  }
  int status = 0;
  waitpid(pid, &status, 0);
  if (pingpong) {
    report("ping-pong", mode_name, rtt, anomalies);
  }
  ShmRegion::unlink(out_name);
  ShmRegion::unlink(back_name);
  return WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 1;
}
