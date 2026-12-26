// KINETRA micro-benchmarks and fixed-step scheduling jitter measurement.
// Writes per-benchmark raw sample CSVs and results/benchmark.json (mean/median/p95/p99/max).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "kinetra/planner.hpp"
#include "kinetra/tasks.hpp"

#if defined(__linux__)
#include <sys/resource.h>
#endif

using namespace kinetra;
using Clock = std::chrono::steady_clock;

namespace {

struct Stats { double mean = 0, median = 0, p95 = 0, p99 = 0, max = 0; };

double percentile(const std::vector<double>& sorted, double p) {
  if (sorted.empty()) return 0.0;
  const double idx = p * static_cast<double>(sorted.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  const double f = idx - lo;
  return sorted[lo] * (1.0 - f) + sorted[hi] * f;
}

Stats statsOf(const std::vector<double>& v) {
  Stats s;
  if (v.empty()) return s;
  std::vector<double> sorted = v;
  std::sort(sorted.begin(), sorted.end());
  double sum = 0;
  for (double x : v) sum += x;
  s.mean = sum / v.size();
  s.median = percentile(sorted, 0.5);
  s.p95 = percentile(sorted, 0.95);
  s.p99 = percentile(sorted, 0.99);
  s.max = sorted.back();
  return s;
}

struct Entry { std::string name; Stats st; int samples = 0; std::string unit; std::string raw_csv; };

std::vector<Entry> g_entries;
std::string g_dir;

void writeRaw(const std::string& name, const std::vector<double>& samples) {
  std::ofstream f(g_dir + "/bench_" + name + ".csv");
  f << "sample,time_us\n" << std::setprecision(9);
  for (size_t i = 0; i < samples.size(); ++i) f << i << "," << samples[i] << "\n";
}

// Runs warmup invocations then `samples` timed invocations; `func(i)` receives the sample index.
template <class F>
void benchmark(const std::string& name, const std::string& unit, int warmup, int samples, F&& func) {
  for (int i = 0; i < warmup; ++i) func(i);
  std::vector<double> times;
  times.reserve(samples);
  for (int i = 0; i < samples; ++i) {
    const auto t0 = Clock::now();
    func(i);
    const auto t1 = Clock::now();
    times.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
  }
  const Stats st = statsOf(times);
  writeRaw(name, times);
  Entry e{name, st, samples, unit, "results/bench_" + name + ".csv"};
  g_entries.push_back(e);
  std::cout << std::left << std::setw(22) << name << " median_us=" << std::fixed << std::setprecision(2)
            << st.median << " p95=" << st.p95 << " p99=" << st.p99 << " max=" << st.max << "\n";
}

long maxRssKb() {
#if defined(__linux__)
  struct rusage ru {};
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_maxrss;  // KiB on Linux
#else
  return -1;
#endif
}

int runBench(const std::string& dir) {
  g_dir = dir;
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  Dynamics dyn(r);
  std::mt19937_64 rng(12345);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::vector<VecN> qs(64);
  for (auto& q : qs) {
    for (int i = 0; i < kDof; ++i) {
      const double mid = 0.5 * (r.joints[i].q_min + r.joints[i].q_max);
      const double h = 0.5 * (r.joints[i].q_max - r.joints[i].q_min);
      q[i] = mid + 0.5 * h * u(rng);
    }
  }
  std::vector<VecN> qd(64);
  for (auto& v : qd) for (int i = 0; i < kDof; ++i) v[i] = u(rng);
  volatile double sink = 0.0;

  benchmark("fk", "us/call", 100, 5000, [&](int i) {
    const FkResult fk = kin.forward(qs[i & 63]);
    sink = sink + fk.tcp.p.x();
  });
  benchmark("jacobian", "us/call", 100, 5000, [&](int i) {
    const Jac6N J = kin.jacobian(qs[i & 63]);
    sink = sink + J(0, 0);
  });
  benchmark("inverse_dynamics", "us/call", 100, 2000, [&](int i) {
    const VecN tau = dyn.inverseDynamics(qs[i & 63], qd[i & 63], VecN::Constant(0.1));
    sink = sink + tau[0];
  });
  benchmark("mass_matrix", "us/call", 20, 500, [&](int i) {
    const MatN M = dyn.massMatrix(qs[i & 63]);
    sink = sink + M(0, 0);
  });
  std::vector<Pose> ik_targets;
  for (int i = 0; i < 64; ++i) ik_targets.push_back(kin.tcpPose(qs[i]));
  benchmark("ik_dls", "us/solve", 10, 200, [&](int i) {
    IkOptions o;
    const IkResult res = ik.solve(ik_targets[i & 63], r.q_home, o);
    sink = sink + res.pos_err;
  });

  // Controller benchmark: hybrid force/position controller on a fixed smooth observation.
  {
    Kinematics kin2(r);
    Dynamics dyn2(r);
    HybridForcePositionController ctrl(dyn2);
    Observation obs;
    obs.js.q = r.q_home;
    obs.js.qd = VecN::Zero();
    Reference ref;
    ref.x = kin2.tcpPose(r.q_home);
    ref.q_null = r.q_home;
    ref.select.setOnes();
    ref.R_c.setIdentity();
    benchmark("controller_hybrid", "us/call", 20, 2000, [&](int) {
      const VecN tau = ctrl.compute(obs, ref, 0.001);
      sink = sink + tau[0];
    });
  }

  // Adaptive contact controller on the same observation (it does the same task-space math plus the
  // oscillation detector / contact gate, so it is the hot path of the adaptive experiments).
  {
    Kinematics kin2(r);
    Dynamics dyn2(r);
    AdaptiveContactController ctrl(dyn2);
    Observation obs;
    obs.js.q = r.q_home;
    obs.js.qd = VecN::Zero();
    Reference ref;
    ref.x = kin2.tcpPose(r.q_home);
    ref.q_null = r.q_home;
    ref.select.setOnes();
    ref.R_c.setIdentity();
    benchmark("controller_adaptive", "us/call", 20, 2000, [&](int) {
      const VecN tau = ctrl.compute(obs, ref, 0.001);
      sink = sink + tau[0];
    });
  }

  // Physics step benchmark: one 1 ms control tick = safety filter + 2 MuJoCo substeps.
  {
    RobotSpec rp = makeKr7();
    Simulator sim(rp, sceneEmpty(), PhysicsParams());
    Dynamics dynp(rp);
    SafetySupervisor sup(rp, defaultSupervisorConfig(rp));
    sim.reset(rp.q_home);
    benchmark("physics_tick_1ms", "us/tick", 50, 500, [&](int) {
      const JointState js = sim.encoders();
      SupervisorInput in;
      in.t = sim.time();
      in.js = js;
      in.controller_heartbeat = in.t;
      in.tau_request = dynp.gravity(js.q) - 10.0 * js.qd;
      const SupervisorOutput out = sup.filter(in, 0.001);
      sim.step(out.tau, 2);
      sink = sink + js.q[0];
    });
  }

  // Planner benchmark (fixed deterministic problem).
  {
    SceneSpec scene = sceneAvoidance();
    Kinematics kinp(r);
    InverseKinematics ikp(kinp);
    CollisionChecker cc(r, scene);
    const Mat3 R0 = kinp.tcpPose(r.q_home).R;
    auto solveClear = [&](const Vec3& p) -> VecN {
      auto sols = ikp.solveMany(Pose(R0, p), r.q_home, 20, 11);
      for (const auto& s : sols) if (cc.clearance(s.q) > 0.02) return s.q;
      return VecN::Zero();
    };
    const VecN qs0 = solveClear(Vec3(0.52, -0.20, 0.38));
    const VecN qg0 = solveClear(Vec3(0.52, 0.20, 0.38));
    const JointLimits lim = JointLimits::fromSpec(r, 0.5, 3.0);
    PlannerConfig pc;
    pc.seed = 7; pc.max_iterations = 4000; pc.safety_margin = 0.008;
    Planner planner(r, scene, pc);
    benchmark("planner_rrt_connect", "us/plan", 3, 30, [&](int) {
      const PlanResult pr = planner.plan(qs0, qg0, lim);
      sink = sink + pr.success ? 1.0 : 0.0;
    });
  }

  // Whole-tick breakdown: one Episode (SurfaceTask + hybrid controller) instrumented only through the
  // public interface: per-tick frame().ctrl_us is the controller stage; whole-tick time is measured
  // here; the remainder in [tick - ctrl] covers estimator, task, supervisor, telemetry and plant.
  {
    EpisodeConfig cfg = makeEpisodeConfig(r, sceneSurface(0.0));
    SurfaceTaskConfig stc;
    cfg.controller = ControllerKind::HybridForcePosition;
    cfg.max_time = 100.0;  // the task runs to completion; no timeout inside the measured window
    Episode ep(cfg, std::make_unique<SurfaceTask>(stc));
    std::vector<double> tick_us, ctrl_stage_us;
    const int warm = 300, measured = 3000;
    for (int i = 0; i < warm + measured && !ep.finished(); ++i) {
      const auto t0 = Clock::now();
      ep.tick();
      const auto t1 = Clock::now();
      if (i >= warm) {
        tick_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        ctrl_stage_us.push_back(ep.frame().ctrl_us);
      }
    }
    auto emit = [&](const std::string& name, const std::vector<double>& v) {
      const Stats st = statsOf(v);
      writeRaw(name, v);
      g_entries.push_back({name, st, static_cast<int>(v.size()), "us/tick", "results/bench_" + name + ".csv"});
      std::cout << std::left << std::setw(22) << name << " median_us=" << std::fixed << std::setprecision(2)
                << st.median << " p95=" << st.p95 << " p99=" << st.p99 << " max=" << st.max << "\n";
    };
    emit("episode_tick_total", tick_us);
    emit("episode_tick_controller_stage", ctrl_stage_us);
    std::vector<double> other;
    for (size_t i = 0; i < tick_us.size(); ++i) other.push_back(std::max(0.0, tick_us[i] - ctrl_stage_us[i]));
    emit("episode_tick_other_stages", other);
    sink = sink + tick_us.size();
  }

  // Bounded telemetry ring buffer push + pop.
  benchmark("telemetry_ring_push_pop", "us/pair", 100, 5000, [&](int i) {
    static SpscRing<TelemetryFrame, 1024> ring;
    TelemetryFrame f;
    f.t = static_cast<double>(i);
    ring.tryPush(f);
    TelemetryFrame out;
    if (ring.tryPop(out)) sink = sink + out.t;
  });

  // Fixed-rate schedule jitter (1 ms period) over 1000 periods; not a hard real-time claim.
  {
    const int periods = 1000;
    const auto period = std::chrono::microseconds(1000);
    const auto start = Clock::now();
    std::vector<double> lateness;
    lateness.reserve(periods);
    int misses = 0;
    for (int k = 0; k < periods; ++k) {
      const auto deadline = start + k * period;
      std::this_thread::sleep_until(deadline);
      const auto now = Clock::now();
      const double late_us = std::chrono::duration<double, std::micro>(now - deadline).count();
      lateness.push_back(std::max(0.0, late_us));
      if (late_us > 1000.0) ++misses;
    }
    const Stats st = statsOf(lateness);
    writeRaw("scheduler_jitter", lateness);
    g_entries.push_back({"scheduler_jitter_1ms", st, periods, "us late",
                         "results/bench_scheduler_jitter.csv"});
    std::ofstream sj(dir + "/benchmark_meta.json");
    sj << "{\"scheduler_period_us\":1000,\"scheduler_samples\":" << periods
       << ",\"scheduler_deadline_misses\":" << misses << "}\n";
    std::cout << "scheduler_jitter_1ms     median_us=" << st.median << " p95=" << st.p95
              << " p99=" << st.p99 << " max=" << st.max << " misses=" << misses << "\n";
  }

  std::ofstream j(dir + "/benchmark.json");
  j << std::setprecision(8) << "{\"schema\":\"kinetra_benchmark_v1\",\"compiler\":\"GCC 11.4.0\",";
  j << "\"build_type\":\"Release\",\"note\":\"single-threaded wall-clock microbenchmarks on WSL2; not hard real-time\",";
  j << "\"benchmarks\":[";
  for (size_t i = 0; i < g_entries.size(); ++i) {
    const Entry& e = g_entries[i];
    if (i) j << ",\n";
    j << "{\"name\":\"" << e.name << "\",\"unit\":\"" << e.unit << "\",\"samples\":" << e.samples
      << ",\"mean_us\":" << e.st.mean << ",\"median_us\":" << e.st.median << ",\"p95_us\":" << e.st.p95
      << ",\"p99_us\":" << e.st.p99 << ",\"max_us\":" << e.st.max
      << ",\"raw_csv\":\"" << e.raw_csv << "\"}";
  }
  j << "]}\n";
  // Process-level resource usage (peak RSS) for the whole benchmark run: a bounded-memory indicator.
  {
    std::ofstream rj(dir + "/benchmark_resources.json");
    rj << "{\"schema\":\"kinetra_benchmark_resources_v1\",\"max_rss_kb\":" << maxRssKb() << "}\n";
  }
  std::cout << "wrote " << dir << "/benchmark.json\n";
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string dir = argc > 1 ? argv[1] : "results";
  try {
    return runBench(dir);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
