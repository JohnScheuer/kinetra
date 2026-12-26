// Telemetry: fixed-size POD frame, bounded lock-free SPSC ring buffer and CSV writer.
//
// SpscRing ownership/memory-ordering contract:
//  - exactly one producer thread calls tryPush, exactly one consumer thread calls tryPop;
//  - the producer writes the slot THEN publishes it with a release store on head_;
//    the consumer observes head_ with acquire, reads the slot, THEN frees it with a release store on tail_;
//    the producer observes tail_ with acquire before overwriting a slot.
//  - never blocks, never allocates after construction; when full the frame is dropped and counted.
#pragma once
#include <atomic>
#include <cstdio>
#include <string>
#include <type_traits>
#include <vector>
#include "kinetra/common.hpp"

namespace kinetra {

struct TelemetryFrame {
  double t = 0;
  double q[kDof] = {}, qd[kDof] = {};
  double tau_req[kDof] = {}, tau_cmd[kDof] = {};
  double tcp[3] = {}, ref[3] = {};                // encoder-based TCP and reference position [m]
  double tcp_true[3] = {};                        // ground truth TCP (evaluation only)
  double ref_R[9] = {};                           // reference TCP orientation, column-major world rotation
  double pos_err = 0, rot_err = 0;                // |reference - encoder-based| [m], [rad]
  double f_est[3] = {};                           // estimated env-on-robot force, world [N]
  double f_true[3] = {};                          // ground-truth contact force on tool, world [N]
  double n_est[3] = {};                           // estimated env-on-robot torque about TCP, world [N m]
  double n_true[3] = {};                          // ground-truth contact torque about TCP, world [N m]
  double f_est_n = 0, f_true_n = 0, f_des_n = 0;  // along the task contact normal
  double ctrl_us = 0, tick_us = 0;                // controller / whole tick wall time [us]
  int32_t contact_state = 0, safety_state = 0, fault_bits = 0, phase = 0;
  int32_t in_contact_est = 0, saturated = 0, link_collision = 0, tool_contacts = 0;
  // 1 = the corresponding value was produced by a supervisor this tick. A consumer must render a
  // field with validity 0 as UNKNOWN, never as healthy/NORMAL.
  int32_t safety_valid = 1, fault_valid = 1;
};
static_assert(std::is_trivially_copyable_v<TelemetryFrame>, "frame must be POD-copyable");

template <typename T, size_t N>
class SpscRing {
  static_assert((N & (N - 1)) == 0, "capacity must be a power of two");
 public:
  bool tryPush(const T& v) {
    const size_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) == N) { dropped_.fetch_add(1, std::memory_order_relaxed); return false; }
    buf_[h & (N - 1)] = v;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool tryPop(T& out) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return false;
    out = buf_[t & (N - 1)];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
  size_t size() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
  uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  static constexpr size_t capacity() { return N; }
 private:
  std::vector<T> buf_ = std::vector<T>(N);
  alignas(64) std::atomic<size_t> head_{0};
  alignas(64) std::atomic<size_t> tail_{0};
  std::atomic<uint64_t> dropped_{0};
};

std::string telemetryCsvHeader();
std::string telemetryCsvRow(const TelemetryFrame& f);
const char* phaseName(int phase);

class CsvWriter {
 public:
  explicit CsvWriter(const std::string& path);
  ~CsvWriter();
  CsvWriter(const CsvWriter&) = delete;
  CsvWriter& operator=(const CsvWriter&) = delete;
  bool ok() const { return f_ != nullptr; }
  void write(const TelemetryFrame& f);
 private:
  FILE* f_ = nullptr;
};

}  // namespace kinetra
