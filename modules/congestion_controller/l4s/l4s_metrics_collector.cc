#include "modules/congestion_controller/l4s/l4s_network_controller.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <chrono>


#include <cstdio>
#include <unistd.h>

#include "rtc_base/checks.h"
#include "rtc_base/logging.h"
#include "chrono"

#include <cstdio>
#include <cstdlib>
#include <string>

namespace {
// Opt in per process while the experiment shutdown protocol is being validated.
bool RequestOnlyMetricsExportEnabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("L4S_EXPORT_ON_REQUEST");
    const bool result = value && std::string(value) == "1";
    RTC_LOG(LS_INFO) << "METRICS_EXPORT_MODE request_only=" << (result ? 1 : 0);
    return result;
  }();
  return enabled;
}

std::string ReadMetricsExportRequest(const std::string& filename) {
  const std::string request_path = filename + ".export_request";
  FILE* request = fopen(request_path.c_str(), "r");
  if (!request) return {};
  char buffer[64];
  const size_t count = fread(buffer, 1, sizeof(buffer), request);
  const bool failed = ferror(request) != 0;
  fclose(request);
  if (failed || count != 32) return {};
  for (size_t i = 0; i < count; ++i) {
    if (!((buffer[i] >= '0' && buffer[i] <= '9') ||
          (buffer[i] >= 'a' && buffer[i] <= 'f'))) return {};
  }
  return std::string(buffer, count);
}

bool AcknowledgeMetricsExport(const std::string& filename,
                              const std::string& token) {
  const std::string ack_path = filename + ".export_ack";
  const std::string ack_temp = ack_path + ".tmp";
  FILE* ack = fopen(ack_temp.c_str(), "w");
  if (!ack) return false;
  bool ok = fprintf(ack, "%s\n", token.c_str()) > 0;
  if (fflush(ack) != 0) ok = false;
  if (fsync(fileno(ack)) != 0) ok = false;
  if (fclose(ack) != 0) ok = false;
  if (!ok || rename(ack_temp.c_str(), ack_path.c_str()) != 0) {
    remove(ack_temp.c_str());
    return false;
  }
  remove((filename + ".export_request").c_str());
  return true;
}
}  // namespace

namespace webrtc {

L4SMetricsCollector::L4SMetricsCollector(test::MetricsLogger* logger,
                                         const std::string& test_case_name)
    : logger_(logger), test_case_name_(test_case_name) {
  RTC_CHECK(logger_);
  RTC_LOG(LS_INFO) << "L4SMetricsCollector initialized for test case: "
                   << test_case_name_;
}



void L4SMetricsCollector::LogBandwidthMetrics(
    Timestamp at_time,
    DataRate target_bitrate,
    DataRate actual_bitrate,
    std::optional<DataRate> acked_bitrate,
    std::optional<DataRate> send_rate) {
  if (at_time - last_bandwidth_log_ < kBandwidthLogInterval) {
    return;
  }
  last_bandwidth_log_ = at_time;

  // Grab the globally synced UTC Epoch time specifically for the plot data
  int64_t global_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()
).count();

  if (target_bitrate.IsFinite()) {
    logger_->LogSingleValueMetric(
        "target_rate_mbps", test_case_name_, target_bitrate.bps() / 1e6,
        webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kBiggerIsBetter,
        {{"timestamp_ms", std::to_string(global_utc_ms)}}); // Swapped here
  }

  DataRate tx_rate = send_rate.value_or(DataRate::Zero());
  logger_->LogSingleValueMetric(
      "send_rate_mbps", test_case_name_, tx_rate.bps() / 1e6,
      webrtc::test::Unit::kUnitless,
      webrtc::test::ImprovementDirection::kBiggerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}}); // Swapped here

  logger_->LogSingleValueMetric(
      "actual_rate_mbps", test_case_name_, actual_bitrate.bps() / 1e6,
      webrtc::test::Unit::kUnitless,
      webrtc::test::ImprovementDirection::kBiggerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}}); // Swapped here

  DataRate filtered_acked_rate = acked_bitrate.value_or(DataRate::Zero());
  UpdateThroughputStats(filtered_acked_rate);
  logger_->LogSingleValueMetric(
      "acked_rate_mbps", test_case_name_, filtered_acked_rate.bps() / 1e6,
      webrtc::test::Unit::kUnitless,
      webrtc::test::ImprovementDirection::kBiggerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}}); // Swapped here
}

void L4SMetricsCollector::LogDelayMetrics(Timestamp at_time,
                                          TimeDelta rtt,
                                          TimeDelta one_way_delay,
                                          TimeDelta jitter) {
  (void)jitter;
  if (at_time - last_delay_log_ < kDelayLogInterval) {
    return;
  }

  last_delay_log_ = at_time;
  UpdateDelayStats(rtt, one_way_delay);

  // Grab the globally synced UTC Epoch time specifically for the plot data
  int64_t global_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()
).count();


  logger_->LogSingleValueMetric(
      "rtt_ms", test_case_name_, rtt.ms(), webrtc::test::Unit::kMilliseconds,
      webrtc::test::ImprovementDirection::kSmallerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}});

  if (one_way_delay.IsFinite()) {
    logger_->LogSingleValueMetric(
        "one_way_delay_ms", test_case_name_, one_way_delay.ms(),
        webrtc::test::Unit::kMilliseconds,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"timestamp_ms", std::to_string(global_utc_ms)}});
  }
}

void L4SMetricsCollector::LogLossReport(const TransportLossReport& report) {
  if (!logger_) {
    return;
  }
  // UTC callback logging time aligns with existing JSON metrics. Transport
  // timestamps below are local clock values, not UTC timestamps.
  const int64_t utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto log = [&](const char* name, double value, webrtc::test::Unit unit = webrtc::test::Unit::kCount) {
    logger_->LogSingleValueMetric(
        name, test_case_name_, value, unit,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"timestamp_ms", std::to_string(utc_ms)}});
  };
  // Retain zero-loss reports too. Do not rate-limit or clamp these deltas.
  log("loss_report_lost_delta", static_cast<double>(report.packets_lost_delta));
  log("loss_report_received_delta", static_cast<double>(report.packets_received_delta));
  // Explicit names encode the units; these are diagnostic local clock values.
  if (report.receive_time.IsFinite())
    log("loss_report_receive_time_us", static_cast<double>(report.receive_time.us()), webrtc::test::Unit::kUnitless);
  if (report.start_time.IsFinite())
    log("loss_report_start_time_us", static_cast<double>(report.start_time.us()), webrtc::test::Unit::kUnitless);
  if (report.end_time.IsFinite())
    log("loss_report_end_time_us", static_cast<double>(report.end_time.us()), webrtc::test::Unit::kUnitless);
}

void L4SMetricsCollector::LogLossMetrics(Timestamp at_time,
                                         double loss_fraction,
                                         int packets_lost) {
  if (at_time - last_loss_log_ < kLossLogInterval) {
    return;
  }

  last_loss_log_ = at_time;
  UpdateLossStats(loss_fraction);



  // Grab the globally synced UTC Epoch time specifically for the plot data
  int64_t global_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();

  logger_->LogSingleValueMetric(
      "packet_loss_fraction", test_case_name_, loss_fraction,
      webrtc::test::Unit::kUnitless,
      webrtc::test::ImprovementDirection::kSmallerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}});

  logger_->LogSingleValueMetric(
      "packets_lost_count", test_case_name_, packets_lost,
      webrtc::test::Unit::kCount,
      webrtc::test::ImprovementDirection::kSmallerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}});
}

void L4SMetricsCollector::LogCongestionMetrics(Timestamp at_time,
                                               int ce_count,
                                               int ect_count,
                                               double congestion_ratio) {


  // Grab the globally synced UTC Epoch time specifically for the plot data
  int64_t global_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();

    
  logger_->LogSingleValueMetric(
    "congestion_ect_count", test_case_name_, ect_count,
    webrtc::test::Unit::kCount,
    webrtc::test::ImprovementDirection::kNeitherIsBetter,
    {{"timestamp_ms", std::to_string(global_utc_ms)}});
    
  logger_->LogSingleValueMetric(
      "congestion_ce_count", test_case_name_, ce_count,
      webrtc::test::Unit::kCount,
      webrtc::test::ImprovementDirection::kSmallerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}});

  logger_->LogSingleValueMetric(
      "congestion_ratio", test_case_name_, congestion_ratio,
      webrtc::test::Unit::kUnitless,
      webrtc::test::ImprovementDirection::kSmallerIsBetter,
      {{"timestamp_ms", std::to_string(global_utc_ms)}});
}

void L4SMetricsCollector::LogPeriodicSummary(Timestamp at_time) {
  if (at_time - last_summary_log_ < kSummaryLogInterval) {
    return;
  }

  last_summary_log_ = at_time;

    // Grab the globally synced UTC Epoch time specifically for the plot data
  int64_t global_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();


  if (throughput_stats_.NumSamples() > 0) {
    logger_->LogSingleValueMetric(
        "acked_rate_avg_mbps", test_case_name_, throughput_stats_.GetAverage() / 1e6,
        webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kBiggerIsBetter,
        {{"stat_type", "average"}, {"metric", "acked_rate"},{"timestamp_ms", std::to_string(global_utc_ms)}});
    logger_->LogSingleValueMetric(
        "acked_rate_std_mbps", test_case_name_,
        throughput_stats_.GetStandardDeviation() / 1e6,
        webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "std_dev"}, {"metric", "acked_rate"},{"timestamp_ms", std::to_string(global_utc_ms)}});
  }

  if (rtt_stats_.NumSamples() > 0) {
    logger_->LogSingleValueMetric(
        "rtt_avg_ms", test_case_name_, rtt_stats_.GetAverage(),
        webrtc::test::Unit::kMilliseconds,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "average"}, {"metric", "rtt"},{"timestamp_ms", std::to_string(global_utc_ms)}});
    logger_->LogSingleValueMetric(
        "rtt_std_ms", test_case_name_, rtt_stats_.GetStandardDeviation(),
        webrtc::test::Unit::kMilliseconds,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "std_dev"}, {"metric", "rtt"},{"timestamp_ms", std::to_string(global_utc_ms)}});
  }

  if (delay_stats_.NumSamples() > 0) {
    logger_->LogSingleValueMetric(
        "delay_avg_ms", test_case_name_, delay_stats_.GetAverage(),
        webrtc::test::Unit::kMilliseconds,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "average"}, {"metric", "delay"},{"timestamp_ms", std::to_string(global_utc_ms)}});
    logger_->LogSingleValueMetric(
        "delay_std_ms", test_case_name_, delay_stats_.GetStandardDeviation(),
        webrtc::test::Unit::kMilliseconds,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "std_dev"}, {"metric", "delay"},{"timestamp_ms", std::to_string(global_utc_ms)}});
  }

  if (loss_stats_.NumSamples() > 0) {
    logger_->LogSingleValueMetric(
        "packet_loss_avg_fraction", test_case_name_, loss_stats_.GetAverage(),
        webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "average"}, {"metric", "packet_loss"},{"timestamp_ms", std::to_string(global_utc_ms)}});
    logger_->LogSingleValueMetric(
        "packet_loss_std_fraction", test_case_name_,
        loss_stats_.GetStandardDeviation(), webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"stat_type", "std_dev"}, {"metric", "packet_loss"},{"timestamp_ms", std::to_string(global_utc_ms)}});
  }

  // Keep collecting in memory; copy and serialize only after an export request.
  const std::string filename = "l4s_test_c5.json";
  if (!RequestOnlyMetricsExportEnabled() ||
      !ReadMetricsExportRequest(filename).empty()) {
    ExportToJsonFile(filename);
  }
}


L4SMetricsCollector::~L4SMetricsCollector() {
  RTC_LOG(LS_INFO) << "Test complete. Safely exporting metrics to JSON...";
  ExportToJsonFile("l4s_test_c5.json");
}


void L4SMetricsCollector::ExportToJsonFile(const std::string& filename) {
  if (!logger_) {
    return;
  }

  const std::string export_token = ReadMetricsExportRequest(filename);
  auto metrics = logger_->GetCollectedMetrics();

  // Write to a temporary file first.
  std::string temp_filename = filename + ".tmp";

  FILE* f = fopen(temp_filename.c_str(), "w");
  if (!f) {
    RTC_LOG(LS_ERROR)
        << "Failed to open temporary metrics file: "
        << temp_filename;
    return;
  }

  fprintf(f, "[\n");

  for (size_t i = 0; i < metrics.size(); ++i) {
    const auto& m = metrics[i];

    fprintf(f, "  {\n");
    fprintf(f, "    \"name\": \"%s\",\n", m.name.c_str());
    fprintf(f, "    \"samples\": [");

    for (size_t j = 0; j < m.time_series.samples.size(); ++j) {
      const auto& s = m.time_series.samples[j];

      fprintf(
          f,
          "%s{\"timestamp_ms\": %lld, \"value\": %f}",
          (j > 0 ? ", " : ""),
          static_cast<long long>(s.timestamp.ms()),
          s.value);
    }

    fprintf(
        f,
        "]\n"
        "  }%s\n",
        (i + 1 < metrics.size()) ? "," : "");
  }

  fprintf(f, "]\n");

  // Do not acknowledge a snapshot after a buffered write error.
  if (ferror(f) != 0) {
    RTC_LOG(LS_ERROR) << "Failed to write temporary metrics file: " << temp_filename;
    fclose(f);
    return;
  }

  // Flush stdio buffers.
  if (fflush(f) != 0) {
    RTC_LOG(LS_ERROR)
        << "fflush failed for temporary metrics file: "
        << temp_filename;
    fclose(f);
    return;
  }

  // Flush kernel buffers to disk.
  if (fsync(fileno(f)) != 0) {
    RTC_LOG(LS_ERROR)
        << "fsync failed for temporary metrics file: "
        << temp_filename;
    fclose(f);
    return;
  }

  // Close the file.
  if (fclose(f) != 0) {
    RTC_LOG(LS_ERROR)
        << "Failed to close temporary metrics file: "
        << temp_filename;
    return;
  }

  // Atomically replace the old file with the new one.
  if (rename(temp_filename.c_str(), filename.c_str()) != 0) {
    RTC_LOG(LS_ERROR)
        << "Failed to rename "
        << temp_filename
        << " -> "
        << filename;

    remove(temp_filename.c_str());
    return;
  }

  // Only acknowledge after the JSON was flushed, synced, closed and renamed.
  if (!export_token.empty()) {
    if (!AcknowledgeMetricsExport(filename, export_token)) {
      RTC_LOG(LS_ERROR) << "METRICS_FINAL_EXPORT acknowledgement failed";
      return;
    }
    RTC_LOG(LS_INFO) << "METRICS_FINAL_EXPORT token=" << export_token
                     << " filename=" << filename;
  }

  // Heartbeat logging.
  static int export_call_count = 0;
  ++export_call_count;

  if (export_call_count % 100 == 0) {
    RTC_LOG(LS_INFO)
        << "[Metrics Heartbeat] JSON export completed successfully "
        << export_call_count
        << " times. Safely written to "
        << filename;
  }
}

void L4SMetricsCollector::UpdateThroughputStats(DataRate actual_bitrate) {
  throughput_stats_.AddSample(actual_bitrate.bps());
}

void L4SMetricsCollector::UpdateDelayStats(TimeDelta rtt,
                                           TimeDelta one_way_delay) {
  if (rtt.IsFinite()) {
    rtt_stats_.AddSample(rtt.ms());
  }
  if (one_way_delay.IsFinite()) {
    delay_stats_.AddSample(one_way_delay.ms());
  }
}

void L4SMetricsCollector::UpdateLossStats(double loss_fraction) {
  loss_stats_.AddSample(loss_fraction);
}

}  // namespace webrtc
// Observation-only forward delay estimator. The adapter clock offset cancels
// against a rolling baseline. Values are not absolute one-way latency and are
// not intended to reproduce SCReAM's filters or congestion decisions.
void webrtc::L4SMetricsCollector::ResetForwardQueueDelay() {
  forward_delay_minima_.clear();
  forward_delay_last_feedback_us_ = -1;
  forward_delay_start_us_ = -1;
}

void webrtc::L4SMetricsCollector::LogForwardQueueDelay(
    const TransportPacketsFeedback& feedback) {
  if (!feedback.feedback_time.IsFinite()) return;
  const int64_t now = feedback.feedback_time.us();
  if (forward_delay_last_feedback_us_ != -1 &&
      (now < forward_delay_last_feedback_us_ ||
       now - forward_delay_last_feedback_us_ > 60000000)) {
    ResetForwardQueueDelay();
  }
  double lo = std::numeric_limits<double>::infinity();
  double hi = -std::numeric_limits<double>::infinity();
  int count = 0;
  for (const auto& packet : feedback.packet_feedbacks) {
    if (!packet.receive_time.IsFinite() ||
        !packet.sent_packet.send_time.IsFinite()) continue;
    const double relative_ms =
        (packet.receive_time - packet.sent_packet.send_time).ms<double>();
    if (!std::isfinite(relative_ms)) continue;
    lo = std::min(lo, relative_ms);
    hi = std::max(hi, relative_ms);
    ++count;
  }
  if (!count) return;
  forward_delay_last_feedback_us_ = now;
  if (forward_delay_start_us_ == -1) forward_delay_start_us_ = now;
  while (!forward_delay_minima_.empty() &&
         forward_delay_minima_.front().first < now - 60000000)
    forward_delay_minima_.pop_front();
  while (!forward_delay_minima_.empty() &&
         forward_delay_minima_.back().second >= lo)
    forward_delay_minima_.pop_back();
  forward_delay_minima_.emplace_back(now, lo);
  const double baseline = forward_delay_minima_.front().second;
  const auto utc = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto log = [&](const char* name, double value) {
    logger_->LogSingleValueMetric(name, test_case_name_, value,
        webrtc::test::Unit::kUnitless,
        webrtc::test::ImprovementDirection::kSmallerIsBetter,
        {{"timestamp_ms", std::to_string(utc)}});
  };
  log("forward_queue_delay_batch_min_ms", std::max(0.0, lo - baseline));
  log("forward_queue_delay_batch_max_ms", std::max(0.0, hi - baseline));
  log("forward_delay_relative_batch_min_ms", lo);
  log("forward_delay_baseline_relative_ms", baseline);
  log("forward_delay_valid_packets", count);
  log("forward_delay_baseline_age_ms",
      (now - forward_delay_minima_.front().first) / 1000.0);
  log("forward_delay_observation_span_ms", (now - forward_delay_start_us_) / 1000.0);
}
