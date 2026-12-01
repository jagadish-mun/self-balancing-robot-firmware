// Closed-loop sim runner (CLAUDE.md section 10).
//   sim_main --scenario push_disturbance --out sim.csv
//   sim_main --all                                   # metrics for every scenario
//   sim_main --scenario upright_hold --gains akp,aki,akd,vkp,vki,vkd,ykp,vff  # tuning override
//   sim_main --serve [--seconds N]   # real-time sim behind a pseudo-terminal, for tools/tune.py
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "config/default_gains.hpp"
#include "core/control/control_loop.hpp"
#include "core/telemetry/link.hpp"
#include "platform/host_sim/sim_hal.hpp"
#include "sim/scenario.hpp"

namespace {

void usage() {
  std::fprintf(stderr,
               "usage: sim_main (--scenario NAME | --all | --serve [--seconds N]) [--out FILE.csv] "
               "[--gains akp,aki,akd,vkp,vki,vkd,ykp,vff]\nscenarios:");
  for (const sim::Scenario s : sim::kAllScenarios) {
    std::fprintf(stderr, " %s", sim::scenario_name(s));
  }
  std::fprintf(stderr, "\n");
}

bool parse_gains(const std::string& csv, core::control::BalanceGains& g) {
  std::array<float, 8> v{};
  const char* p = csv.c_str();
  for (size_t i = 0; i < v.size(); ++i) {
    char* end = nullptr;
    v[i] = std::strtof(p, &end);
    if (end == p) return false;                           // not a number
    if (i + 1 < v.size() && *end++ != ',') return false;  // missing separator
    p = end;
  }
  if (*p != '\0') return false;  // trailing junk
  g = {{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, {v[6], 0.0f, 0.0f}, v[7]};
  return true;
}

bool write_csv(const std::string& path, const std::vector<sim::Row>& rows) {
  std::ofstream f(path);
  if (!f) return false;
  f << "t_s,pitch_true_deg,pitch_est_deg,pitch_sp_deg,pitch_rate_dps,wheel_pos_m,"
       "vel_true_mps,vel_est_mps,duty_left,duty_right,state,faults\n";
  for (const auto& r : rows) {
    f << r.t_s << ',' << r.pitch_true_deg << ',' << r.pitch_est_deg << ',' << r.pitch_sp_deg << ','
      << r.pitch_rate_dps << ',' << r.wheel_pos_m << ',' << r.vel_true_mps << ',' << r.vel_est_mps
      << ',' << r.duty_left << ',' << r.duty_right << ',' << r.state << ',' << r.faults << '\n';
  }
  return static_cast<bool>(f);
}

std::atomic<bool> g_stop{false};
extern "C" void on_sigint(int /*sig*/) { g_stop.store(true); }

void write_frame(int fd, const core::telemetry::FrameBuffer& f, size_t n) {
  // Non-blocking: if nobody is reading and the pty buffer is full, the frame is dropped (the
  // host parser resyncs on the next sync pair), exactly like a lossy UART.
  if (n > 0 && write(fd, f.data(), n) < 0) { /* dropped */
  }
}

// Real-time sim behind a pseudo-terminal speaking the CLAUDE.md section 9 protocol, so
// tools/tune.py can be exercised without hardware. While the robot is not BALANCING, the sim
// "hand" holds it upright (as a person would); ARM makes it balance on its own.
int serve(const core::control::BalanceGains& gains, double seconds) {
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
    std::perror("pty");
    return 1;
  }
  const char* slave_path = ptsname(master);
  // Raw mode on the slave so the tty layer passes binary frames through untouched. Keeping the
  // slave open also keeps the master usable when the host tool disconnects and reconnects.
  const int slave = open(slave_path, O_RDWR | O_NOCTTY);
  termios tio{};
  if (slave < 0 || tcgetattr(slave, &tio) != 0) {
    std::perror("pty slave");
    return 1;
  }
  cfmakeraw(&tio);
  tcsetattr(slave, TCSANOW, &tio);
  fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);  // NOLINT(*-signed-bitwise): POSIX
  std::signal(SIGINT, on_sigint);
  std::printf("serving on %s  (python3 tools/tune.py %s)\n", slave_path, slave_path);
  std::fflush(stdout);

  sim::SimHal hal;
  core::control::ControlLoop<sim::SimHal> loop(hal, gains);
  core::telemetry::TelemetryLink<core::control::ControlLoop<sim::SimHal>> link(loop);
  const auto state_every =
      static_cast<long>(config::kControlRate_hz / config::kStateTelemetryRate_hz);
  const auto timing_every =
      static_cast<long>(config::kControlRate_hz / config::kTimingTelemetryRate_hz);
  const auto period = std::chrono::microseconds(static_cast<long>(config::kControlDt_s * 1e6f));
  const long total = seconds > 0.0
                         ? static_cast<long>(seconds * static_cast<double>(config::kControlRate_hz))
                         : -1;
  auto next = std::chrono::steady_clock::now();
  core::telemetry::FrameBuffer f{};

  for (long k = 0; !g_stop.load() && (total < 0 || k < total); ++k) {
    std::array<uint8_t, 256> rx{};
    ssize_t n = 0;
    while ((n = read(master, rx.data(), rx.size())) > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        write_frame(master, f, link.on_rx_byte(rx[static_cast<size_t>(i)], f));
      }
    }
    core::control::LoopStatus st{};
    loop.status(st);
    if (st.state != core::safety::State::kBalancing) {
      hal.hold(0.0f, 0.0f, 0.0f);
    } else if (hal.held()) {
      hal.release();
    }
    loop.tick();
    hal.advance(config::kControlDt_s);
    if (k % state_every == 0) {
      write_frame(master, f, link.make_state(static_cast<uint32_t>(hal.time_s() * 1000.0f), f));
    }
    if (k % timing_every == 0) write_frame(master, f, link.make_timing(f));
    next += period;
    std::this_thread::sleep_until(next);
  }
  close(slave);
  close(master);
  return 0;
}

}  // namespace

// NOLINTNEXTLINE(bugprone-exception-escape,misc-const-correctness): host CLI; bad_alloc = abort
int main(int argc, char** argv) {
  std::string scenario;
  std::string out;
  bool all = false;
  bool serve_mode = false;
  double serve_seconds = 0.0;
  core::control::BalanceGains gains = config::kDefaultGains;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool has_value = i + 1 < argc;
    if (a == "--scenario" && has_value) {
      scenario = argv[++i];
    } else if (a == "--out" && has_value) {
      out = argv[++i];
    } else if (a == "--gains" && has_value) {
      if (!parse_gains(argv[++i], gains)) {
        std::fprintf(stderr, "bad --gains (need 8 comma-separated numbers)\n");
        return 2;
      }
    } else if (a == "--serve") {
      serve_mode = true;
    } else if (a == "--seconds" && has_value) {
      serve_seconds = std::strtod(argv[++i], nullptr);
    } else if (a == "--all") {
      all = true;
    } else {
      usage();
      return 2;
    }
  }

  if (serve_mode) return serve(gains, serve_seconds);
  if (all) {
    for (const sim::Scenario s : sim::kAllScenarios) {
      std::printf("%s\n",
                  sim::format_metrics(s, sim::run_scenario(s, gains, false).metrics).c_str());
    }
    return 0;
  }

  sim::Scenario sc{};
  if (!sim::parse_scenario(scenario, sc)) {
    usage();
    return 2;
  }
  const sim::RunResult r = sim::run_scenario(sc, gains, !out.empty());
  std::printf("%s\n", sim::format_metrics(sc, r.metrics).c_str());
  if (!out.empty() && !write_csv(out, r.rows)) {
    std::fprintf(stderr, "could not write %s\n", out.c_str());
    return 1;
  }
  return 0;
}
