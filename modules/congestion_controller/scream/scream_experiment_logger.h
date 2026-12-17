// Experiment instrumentation only; does not modify SCReAMv2 control decisions.
#ifndef MODULES_CONGESTION_CONTROLLER_SCREAM_SCREAM_EXPERIMENT_LOGGER_H_
#define MODULES_CONGESTION_CONTROLLER_SCREAM_SCREAM_EXPERIMENT_LOGGER_H_
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <string>
#include <utility>
#include <vector>
#include <unistd.h>

namespace webrtc {
class ScreamExperimentLogger {
 public:
  ScreamExperimentLogger() {
    std::fprintf(stderr, "C12_CONTROLLER_ACTIVE SCReAMv2-no-ECN\n");
    std::fprintf(stderr, "C12_ECN_DISABLED supports_ecn_adaptation=0\n");
    const char* mode = std::getenv("L4S_EXPORT_ON_REQUEST");
    request_only_ = mode && std::string(mode) == "1";
    std::fprintf(stderr, "METRICS_EXPORT_MODE request_only=%d\n", request_only_ ? 1 : 0);
  }
  ~ScreamExperimentLogger() {
    if (!samples_.empty()) ExportIfRequested(true);
  }
  // Called on the controller sequence; the collection is sequence confined.
  static int64_t UtcMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
  }
  void Record(const std::string& name, double value, int64_t utc) {
    if (std::isfinite(value)) samples_[name].emplace_back(utc, value);
  }
  // The transport-window calculations deliberately follow c8, including
  // retaining the last estimate when a new window is too short.
  void Sent(int64_t local_us, int64_t bytes) {
    sent_.emplace_back(local_us, bytes);
    while (!sent_.empty() && local_us - sent_.front().first > 500000)
      sent_.pop_front();
    if (sent_.size() > 1 && sent_.back().first - sent_.front().first >= 100000)
      send_mbps_ = Rate(sent_);
  }
  void Received(const std::vector<std::pair<int64_t, int64_t>>& packets) {
    for (const auto& packet : packets) received_.push_back(packet);
    if (received_.empty()) return;
    const int64_t latest = received_.back().first;
    while (!received_.empty() && latest - received_.front().first > 500000)
      received_.pop_front();
    if (received_.size() > 1 &&
        received_.back().first - received_.front().first >= 200000)
      actual_mbps_ = Rate(received_);
  }
  void Rtt(int64_t local_us, double rtt_ms) {
    if (!std::isfinite(rtt_ms) || rtt_ms <= 0) return;
    raw_rtt_ms_ = rtt_ms;
    Delay(local_us);
  }
  void LossReport(int64_t lost, int64_t received,
                  double receive_us, double start_us, double end_us) {
    const auto utc = UtcMs();
    Record("loss_report_lost_delta", lost, utc);
    Record("loss_report_received_delta", received, utc);
    Record("loss_report_receive_time_us", receive_us, utc);
    Record("loss_report_start_time_us", start_us, utc);
    Record("loss_report_end_time_us", end_us, utc);
    loss_fraction_ = lost + received > 0 ? double(lost) / (lost + received) : 0;
    packets_lost_ = lost;
  }
  void Feedback(int ce, int ect, bool ecn_supported) {
    if (ce + ect > 0) {
      const auto utc = UtcMs();
      Record("congestion_ect_count", ect, utc);
      Record("congestion_ce_count", ce, utc);
      Record("congestion_ratio", double(ce) / (ce + ect), utc);
    }
    if (!feedback_seen_) {
      feedback_seen_ = true;
      std::fprintf(stderr, "C12_TRANSPORT_FEEDBACK_RECEIVED\n");
    }
    if (ecn_supported && !ecn_seen_) {
      ecn_seen_ = true;
      std::fprintf(stderr, "C12_UNEXPECTED_ECN_FEEDBACK\n");
    }
  }
  void Tick(int64_t local_us, double target_mbps, double acked_mbps) {
    if (local_us - last_tick_us_ < 50000) return;
    last_tick_us_ = local_us;
    const int64_t utc = UtcMs();
    Record("target_rate_mbps", target_mbps, utc);
    Record("send_rate_mbps", send_mbps_, utc);
    Record("actual_rate_mbps", actual_mbps_, utc);
    Record("acked_rate_mbps", acked_mbps, utc);
    acked_stats_.Add(acked_mbps);
    if (raw_rtt_ms_ > 0 && local_us - last_delay_fallback_us_ >= 500000) {
      Delay(local_us);
      last_delay_fallback_us_ = local_us;
    }
    Record("packet_loss_fraction", loss_fraction_, utc);
    Record("packets_lost_count", packets_lost_, utc);
    loss_stats_.Add(loss_fraction_);
    if (local_us - last_summary_us_ >= 1000000) {
      last_summary_us_ = local_us;
      Summary("acked_rate_avg_mbps", "acked_rate_std_mbps", acked_stats_, utc);
      Summary("rtt_avg_ms", "rtt_std_ms", rtt_stats_, utc);
      Summary("delay_avg_ms", "delay_std_ms", delay_stats_, utc);
      Summary("packet_loss_avg_fraction", "packet_loss_std_fraction", loss_stats_, utc);
      // Same request-only export cadence as c8's one-second summary callback.
      ExportIfRequested();
    }
  }
  void ResetState() {
    sent_.clear(); received_.clear();
    send_mbps_ = actual_mbps_ = raw_rtt_ms_ = loss_fraction_ = 0;
    packets_lost_ = 0;
    // Keep collected samples/statistics, as the c8 collector survives route changes.
  }
  // Request token and atomic acknowledgement match experiment_common.py.
  void ExportIfRequested(bool force = false) {
    const std::string filename = "l4s_test_c12.json";
    FILE* request = std::fopen((filename + ".export_request").c_str(), "r");
    std::string token;
    bool valid = false;
    if (request) {
      int ch;
      while ((ch = std::fgetc(request)) != EOF && token.size() < 64)
        token.push_back(static_cast<char>(ch));
      valid = !std::ferror(request) && token.size() == 32;
      std::fclose(request);
    }
    for (char ch : token)
      valid = valid && ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'));
    if (!valid && request_only_ && !force) return;
    const std::string temp = filename + ".tmp";
    FILE* out = std::fopen(temp.c_str(), "w");
    if (!out) return;
    std::fprintf(out, "[\n");
    bool first = true;
    for (const auto& metric : samples_) {
      std::fprintf(out, "%s{\"name\":\"%s\",\"samples\":[", first ? "" : ",\n", metric.first.c_str());
      first = false;
      bool first_sample = true;
      for (const auto& sample : metric.second) {
        std::fprintf(out, "%s{\"timestamp_ms\":%lld,\"value\":%.10g}",
                     first_sample ? "" : ",", static_cast<long long>(sample.first), sample.second);
        first_sample = false;
      }
      std::fprintf(out, "]}");
    }
    std::fprintf(out, "\n]\n");
    bool ok = std::ferror(out) == 0;
    if (std::fflush(out) != 0) ok = false;
    if (::fsync(::fileno(out)) != 0) ok = false;
    if (std::fclose(out) != 0) ok = false;
    if (!ok || std::rename(temp.c_str(), filename.c_str()) != 0) return;
    if (!valid) return;
    const std::string ack = filename + ".export_ack";
    const std::string ack_temp = ack + ".tmp";
    out = std::fopen(ack_temp.c_str(), "w");
    if (!out) return;
    ok = std::fprintf(out, "%s\n", token.c_str()) > 0;
    if (std::fflush(out) != 0) ok = false;
    if (::fsync(::fileno(out)) != 0) ok = false;
    if (std::fclose(out) != 0) ok = false;
    if (ok && std::rename(ack_temp.c_str(), ack.c_str()) == 0) {
      std::remove((filename + ".export_request").c_str());
      std::fprintf(stderr, "METRICS_FINAL_EXPORT filename=l4s_test_c12.json\n");
    }
  }
 private:
  struct Stats {
    int64_t count = 0;
    double mean = 0, m2 = 0;
    void Add(double x) {
      ++count;
      double delta = x - mean;
      mean += delta / count;
      m2 += delta * (x - mean);
    }
    double StdDev() const { return count ? std::sqrt(std::max(0.0, m2 / count)) : 0; }
  };
  static double Rate(const std::deque<std::pair<int64_t, int64_t>>& window) {
    int64_t bytes = 0;
    for (const auto& point : window) bytes += point.second;
    // C8 constructs an integer bits-per-second rate before exporting Mbps.
    const int64_t bps = static_cast<int64_t>(bytes * 8.0 * 1000000.0 /
                                           (window.back().first - window.front().first));
    return bps / 1000000.0;
  }
  void Delay(int64_t local_us) {
    if (local_us - last_delay_us_ < 50000) return;
    last_delay_us_ = local_us;
    const int64_t utc = UtcMs();
    // C8 exports integer milliseconds via TimeDelta::ms().
    double rtt = static_cast<int64_t>(raw_rtt_ms_);
    double half = static_cast<int64_t>(raw_rtt_ms_ / 2);
    Record("rtt_ms", rtt, utc);
    Record("one_way_delay_ms", half, utc); // LEGACY RTT/2, not measured OWD.
    rtt_stats_.Add(rtt);
    delay_stats_.Add(half);
  }
  void Summary(const char* average, const char* stddev, const Stats& stats, int64_t utc) {
    if (!stats.count) return;
    Record(average, stats.mean, utc);
    Record(stddev, stats.StdDev(), utc);
  }
  std::map<std::string, std::vector<std::pair<int64_t, double>>> samples_;
  std::deque<std::pair<int64_t, int64_t>> sent_, received_;
  int64_t last_tick_us_ = -1000000000;
  int64_t last_delay_us_ = -1000000000;
  int64_t last_delay_fallback_us_ = -1000000000;
  int64_t last_summary_us_ = -1000000000;
  double raw_rtt_ms_ = 0, send_mbps_ = 0, actual_mbps_ = 0, loss_fraction_ = 0;
  int64_t packets_lost_ = 0;
  bool feedback_seen_ = false, ecn_seen_ = false;
  bool request_only_ = false;
  Stats acked_stats_, rtt_stats_, delay_stats_, loss_stats_;
};
}  // namespace webrtc
#endif
