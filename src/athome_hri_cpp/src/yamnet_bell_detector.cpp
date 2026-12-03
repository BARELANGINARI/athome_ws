#include "athome_hri_cpp/yamnet_bell_detector.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

#ifdef HAVE_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace athome_hri_cpp
{

namespace
{
constexpr size_t kYamnetChunkSamples = 15600;  // 0.975 s @ 16 kHz -> 96 STFT frames
constexpr size_t kYamnetHopSamples = 7680;     // 0.48 s inference stride

#ifdef HAVE_ONNXRUNTIME
constexpr size_t kStftWindow = 400;            // 25 ms @ 16 kHz
constexpr size_t kStftHop = 160;               // 10 ms @ 16 kHz
constexpr size_t kFftSize = 512;
constexpr size_t kNumSpectrogramBins = kFftSize / 2 + 1;  // 257
constexpr size_t kNumMelFrames = 96;
constexpr size_t kNumMelBands = 64;
constexpr size_t kYamnetNumClasses = 521;
constexpr double kMelMinHz = 125.0;
constexpr double kMelMaxHz = 7500.0;
constexpr float kLogOffset = 0.001f;

std::string toLowerTrim(const std::string & raw)
{
  size_t start = 0;
  while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start]))) {
    ++start;
  }
  size_t end = raw.size();
  while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1]))) {
    --end;
  }
  std::string s = raw.substr(start, end - start);
  if (s.size() >= 2 && s.front() == '"' && s.back() == '"') {
    s = s.substr(1, s.size() - 2);
  }
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

std::string trimQuotes(const std::string & raw)
{
  size_t start = 0;
  while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start]))) {
    ++start;
  }
  size_t end = raw.size();
  while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1]))) {
    --end;
  }
  std::string s = raw.substr(start, end - start);
  if (s.size() >= 2 && s.front() == '"' && s.back() == '"') {
    s = s.substr(1, s.size() - 2);
  }
  return s;
}

struct TargetClassEntry
{
  int index{-1};
  std::string name;
};

enum class YamnetInputLayout
{
  WAVEFORM_1D,
  WAVEFORM_2D,
  MEL_2D_96x64,
  MEL_2D_64x96,
  MEL_3D_1_96_64,
  MEL_3D_1_64_96,
  MEL_4D_1_1_96_64,
  MEL_4D_1_96_64_1,
  MEL_4D_1_1_64_96,
  MEL_4D_1_64_96_1
};

std::string layoutToString(YamnetInputLayout layout)
{
  switch (layout) {
    case YamnetInputLayout::WAVEFORM_1D:      return "waveform [15600]";
    case YamnetInputLayout::WAVEFORM_2D:      return "waveform [1, 15600]";
    case YamnetInputLayout::MEL_2D_96x64:     return "log-mel [96, 64]";
    case YamnetInputLayout::MEL_2D_64x96:     return "log-mel [64, 96]";
    case YamnetInputLayout::MEL_3D_1_96_64:   return "log-mel [1, 96, 64]";
    case YamnetInputLayout::MEL_3D_1_64_96:   return "log-mel [1, 64, 96]";
    case YamnetInputLayout::MEL_4D_1_1_96_64: return "log-mel [1, 1, 96, 64]";
    case YamnetInputLayout::MEL_4D_1_96_64_1: return "log-mel [1, 96, 64, 1]";
    case YamnetInputLayout::MEL_4D_1_1_64_96: return "log-mel [1, 1, 64, 96]";
    case YamnetInputLayout::MEL_4D_1_64_96_1: return "log-mel [1, 64, 96, 1]";
  }
  return "unknown";
}

YamnetInputLayout detectInputLayout(const std::vector<int64_t> & shape)
{
  const size_t rank = shape.size();
  if (rank <= 1) {
    return YamnetInputLayout::WAVEFORM_1D;
  }
  if (rank == 2) {
    if (shape[0] == 96 || shape[1] == 64) {
      return YamnetInputLayout::MEL_2D_96x64;
    }
    if (shape[0] == 64 || shape[1] == 96) {
      return YamnetInputLayout::MEL_2D_64x96;
    }
    return YamnetInputLayout::WAVEFORM_2D;
  }
  if (rank == 3) {
    if (shape[1] == 64 || shape[2] == 96) {
      return YamnetInputLayout::MEL_3D_1_64_96;
    }
    return YamnetInputLayout::MEL_3D_1_96_64;
  }
  // Rank >= 4
  if (shape[1] == 64 && shape[2] == 96) {
    return YamnetInputLayout::MEL_4D_1_64_96_1;
  }
  if (shape[2] == 64 && shape[3] == 96) {
    return YamnetInputLayout::MEL_4D_1_1_64_96;
  }
  if (shape[1] == 96 && shape[2] == 64) {
    return YamnetInputLayout::MEL_4D_1_96_64_1;
  }
  return YamnetInputLayout::MEL_4D_1_1_96_64;
}

std::vector<TargetClassEntry> loadTargetClasses(
  const std::string & class_map_path,
  const std::vector<std::string> & target_names)
{
  std::vector<std::string> targets_lower;
  targets_lower.reserve(target_names.size());
  for (const auto & t : target_names) {
    const std::string lt = toLowerTrim(t);
    if (!lt.empty()) {
      targets_lower.push_back(lt);
    }
  }

  std::vector<TargetClassEntry> matched;
  if (!class_map_path.empty()) {
    std::ifstream ifs(class_map_path);
    if (ifs.good()) {
      std::string line;
      while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        const auto c1 = line.find(',');
        if (c1 == std::string::npos) continue;
        const auto c2 = line.find(',', c1 + 1);
        if (c2 == std::string::npos) continue;

        const std::string idx_str = trimQuotes(line.substr(0, c1));
        int idx = -1;
        try {
          idx = std::stoi(idx_str);
        } catch (...) {
          continue;
        }
        if (idx < 0 || idx >= static_cast<int>(kYamnetNumClasses)) {
          continue;
        }
        const std::string display_raw = trimQuotes(line.substr(c2 + 1));
        const std::string display_norm = toLowerTrim(display_raw);
        for (const auto & tgt : targets_lower) {
          if (display_norm == tgt) {
            matched.push_back(TargetClassEntry{idx, display_raw});
            break;
          }
        }
      }
    }
  }

  if (!matched.empty()) {
    return matched;
  }

  // Verified fallback indices from TensorFlow AudioSet yamnet_class_map.csv
  return {
    {349, "Doorbell"},
    {350, "Ding-dong"},
    {197, "Bell"},
    {198, "Church bell"},
    {199, "Jingle bell"},
    {200, "Bicycle bell"},
    {202, "Chime"},
    {384, "Telephone bell ringing"},
    {392, "Buzzer"}
  };
}

double hzToHtkMel(double hz)
{
  return 1127.0 * std::log(1.0 + hz / 700.0);
}

void radix2Fft(std::vector<std::complex<double>> & buf)
{
  const size_t n = buf.size();
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) {
      j ^= bit;
    }
    j ^= bit;
    if (i < j) {
      std::swap(buf[i], buf[j]);
    }
  }
  constexpr double kPi = 3.14159265358979323846;
  for (size_t len = 2; len <= n; len <<= 1) {
    const double ang = -2.0 * kPi / static_cast<double>(len);
    const std::complex<double> wlen(std::cos(ang), std::sin(ang));
    for (size_t i = 0; i < n; i += len) {
      std::complex<double> w(1.0, 0.0);
      for (size_t j = 0; j < len / 2; ++j) {
        const std::complex<double> u = buf[i + j];
        const std::complex<double> v = buf[i + j + len / 2] * w;
        buf[i + j] = u + v;
        buf[i + j + len / 2] = u - v;
        w *= wlen;
      }
    }
  }
}
#endif
}  // namespace

struct YamnetBellDetector::Impl
{
  YamnetBellConfig config;
  DetectionCallback on_detected;

  std::atomic<bool> ready{false};
  std::atomic<bool> running{false};
  std::atomic<bool> enabled{true};
  std::atomic<float> threshold{0.30f};
  std::atomic<double> cooldown_sec{3.0};

  std::string format_summary{"disabled"};

  std::mutex input_mutex;
  std::condition_variable input_cv;
  std::deque<float> ring_buffer;
  size_t samples_since_infer{0};
  std::vector<float> pending_chunk;
  bool has_pending_chunk{false};

  std::thread worker_thread;

#ifdef HAVE_ONNXRUNTIME
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "athome_yamnet_bell"};
  std::unique_ptr<Ort::Session> session;
  Ort::MemoryInfo mem_info{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
  std::string input_name;
  std::string output_name;
  YamnetInputLayout input_layout{YamnetInputLayout::WAVEFORM_1D};
  std::vector<TargetClassEntry> target_entries;

  // Precomputed YAMNet log-mel frontend
  std::vector<float> hann_window;
  std::vector<float> mel_filterbank;  // [kNumMelBands * kNumSpectrogramBins]
  std::vector<std::complex<double>> fft_scratch;
  std::vector<float> mel_96x64;
  std::vector<float> mel_64x96;

  std::chrono::steady_clock::time_point last_detect_tp{};
  bool has_detected_once{false};

  void initMelFrontend(int sample_rate)
  {
    constexpr double kPi = 3.14159265358979323846;
    hann_window.resize(kStftWindow);
    for (size_t n = 0; n < kStftWindow; ++n) {
      hann_window[n] = static_cast<float>(
        0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(n) / static_cast<double>(kStftWindow))));
    }

    const double mel_low = hzToHtkMel(kMelMinHz);
    const double mel_high = hzToHtkMel(kMelMaxHz);
    std::vector<double> edge_mels(kNumMelBands + 2);
    for (size_t i = 0; i < edge_mels.size(); ++i) {
      edge_mels[i] = mel_low +
        (mel_high - mel_low) * static_cast<double>(i) / static_cast<double>(kNumMelBands + 1);
    }

    mel_filterbank.assign(kNumMelBands * kNumSpectrogramBins, 0.0f);
    for (size_t k = 1; k < kNumSpectrogramBins; ++k) {
      const double freq_hz =
        static_cast<double>(k) * static_cast<double>(sample_rate) / static_cast<double>(kFftSize);
      const double bin_mel = hzToHtkMel(freq_hz);
      for (size_t m = 0; m < kNumMelBands; ++m) {
        const double lower_mel = edge_mels[m];
        const double center_mel = edge_mels[m + 1];
        const double upper_mel = edge_mels[m + 2];
        const double lower_slope = (bin_mel - lower_mel) / std::max(1e-9, center_mel - lower_mel);
        const double upper_slope = (upper_mel - bin_mel) / std::max(1e-9, upper_mel - center_mel);
        const double weight = std::max(0.0, std::min(lower_slope, upper_slope));
        mel_filterbank[m * kNumSpectrogramBins + k] = static_cast<float>(weight);
      }
    }

    fft_scratch.resize(kFftSize);
    mel_96x64.assign(kNumMelFrames * kNumMelBands, 0.0f);
    mel_64x96.assign(kNumMelBands * kNumMelFrames, 0.0f);
  }

  void computeLogMel(const std::vector<float> & chunk)
  {
    std::vector<float> mag(kNumSpectrogramBins, 0.0f);
    for (size_t frame = 0; frame < kNumMelFrames; ++frame) {
      const size_t start = frame * kStftHop;
      for (size_t n = 0; n < kStftWindow; ++n) {
        const float sample = (start + n < chunk.size()) ? chunk[start + n] : 0.0f;
        fft_scratch[n] = std::complex<double>(static_cast<double>(sample * hann_window[n]), 0.0);
      }
      for (size_t n = kStftWindow; n < kFftSize; ++n) {
        fft_scratch[n] = std::complex<double>(0.0, 0.0);
      }
      radix2Fft(fft_scratch);
      for (size_t k = 0; k < kNumSpectrogramBins; ++k) {
        mag[k] = static_cast<float>(std::abs(fft_scratch[k]));
      }
      for (size_t m = 0; m < kNumMelBands; ++m) {
        const float * fb = &mel_filterbank[m * kNumSpectrogramBins];
        double energy = 0.0;
        for (size_t k = 1; k < kNumSpectrogramBins; ++k) {
          energy += static_cast<double>(mag[k]) * static_cast<double>(fb[k]);
        }
        const float log_val = std::log(static_cast<float>(energy) + kLogOffset);
        mel_96x64[frame * kNumMelBands + m] = log_val;
        mel_64x96[m * kNumMelFrames + frame] = log_val;
      }
    }
  }

  void runInference(const std::vector<float> & chunk)
  {
    if (!session || chunk.size() < kYamnetChunkSamples) {
      return;
    }

    std::vector<int64_t> in_shape;
    float * data_ptr = nullptr;
    size_t data_size = 0;
    std::vector<float> waveform_copy;

    switch (input_layout) {
      case YamnetInputLayout::WAVEFORM_1D:
        waveform_copy = chunk;
        in_shape = {static_cast<int64_t>(waveform_copy.size())};
        data_ptr = waveform_copy.data();
        data_size = waveform_copy.size();
        break;
      case YamnetInputLayout::WAVEFORM_2D:
        waveform_copy = chunk;
        in_shape = {1, static_cast<int64_t>(waveform_copy.size())};
        data_ptr = waveform_copy.data();
        data_size = waveform_copy.size();
        break;
      case YamnetInputLayout::MEL_2D_96x64:
        computeLogMel(chunk);
        in_shape = {static_cast<int64_t>(kNumMelFrames), static_cast<int64_t>(kNumMelBands)};
        data_ptr = mel_96x64.data();
        data_size = mel_96x64.size();
        break;
      case YamnetInputLayout::MEL_2D_64x96:
        computeLogMel(chunk);
        in_shape = {static_cast<int64_t>(kNumMelBands), static_cast<int64_t>(kNumMelFrames)};
        data_ptr = mel_64x96.data();
        data_size = mel_64x96.size();
        break;
      case YamnetInputLayout::MEL_3D_1_96_64:
        computeLogMel(chunk);
        in_shape = {1, static_cast<int64_t>(kNumMelFrames), static_cast<int64_t>(kNumMelBands)};
        data_ptr = mel_96x64.data();
        data_size = mel_96x64.size();
        break;
      case YamnetInputLayout::MEL_3D_1_64_96:
        computeLogMel(chunk);
        in_shape = {1, static_cast<int64_t>(kNumMelBands), static_cast<int64_t>(kNumMelFrames)};
        data_ptr = mel_64x96.data();
        data_size = mel_64x96.size();
        break;
      case YamnetInputLayout::MEL_4D_1_1_96_64:
        computeLogMel(chunk);
        in_shape = {1, 1, static_cast<int64_t>(kNumMelFrames), static_cast<int64_t>(kNumMelBands)};
        data_ptr = mel_96x64.data();
        data_size = mel_96x64.size();
        break;
      case YamnetInputLayout::MEL_4D_1_96_64_1:
        computeLogMel(chunk);
        in_shape = {1, static_cast<int64_t>(kNumMelFrames), static_cast<int64_t>(kNumMelBands), 1};
        data_ptr = mel_96x64.data();
        data_size = mel_96x64.size();
        break;
      case YamnetInputLayout::MEL_4D_1_1_64_96:
        computeLogMel(chunk);
        in_shape = {1, 1, static_cast<int64_t>(kNumMelBands), static_cast<int64_t>(kNumMelFrames)};
        data_ptr = mel_64x96.data();
        data_size = mel_64x96.size();
        break;
      case YamnetInputLayout::MEL_4D_1_64_96_1:
        computeLogMel(chunk);
        in_shape = {1, static_cast<int64_t>(kNumMelBands), static_cast<int64_t>(kNumMelFrames), 1};
        data_ptr = mel_64x96.data();
        data_size = mel_64x96.size();
        break;
    }

    try {
      Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        mem_info, data_ptr, data_size, in_shape.data(), in_shape.size());
      const char * in_names[] = {input_name.c_str()};
      const char * out_names[] = {output_name.c_str()};
      auto outputs = session->Run(
        Ort::RunOptions{nullptr}, in_names, &input_tensor, 1, out_names, 1);

      if (outputs.empty() || !outputs[0].IsTensor()) {
        return;
      }

      const auto out_info = outputs[0].GetTensorTypeAndShapeInfo();
      const size_t total_elems = out_info.GetElementCount();
      if (total_elems < kYamnetNumClasses) {
        return;
      }
      const size_t num_patches = total_elems / kYamnetNumClasses;
      const float * scores = outputs[0].GetTensorData<float>();

      BellDetection best;
      for (const auto & entry : target_entries) {
        if (entry.index < 0 || entry.index >= static_cast<int>(kYamnetNumClasses)) {
          continue;
        }
        for (size_t p = 0; p < num_patches; ++p) {
          const float s = scores[p * kYamnetNumClasses + static_cast<size_t>(entry.index)];
          if (s > best.score) {
            best.score = s;
            best.class_index = entry.index;
            best.class_name = entry.name;
          }
        }
      }

      const float thr = threshold.load();
      if (best.class_index >= 0 && best.score >= thr) {
        const auto now_tp = std::chrono::steady_clock::now();
        const double cd = cooldown_sec.load();
        if (!has_detected_once ||
            std::chrono::duration<double>(now_tp - last_detect_tp).count() >= cd)
        {
          has_detected_once = true;
          last_detect_tp = now_tp;
          if (on_detected) {
            on_detected(best);
          }
        }
      }
    } catch (const std::exception & e) {
      std::cerr << "[YamnetBellDetector] Inference error: " << e.what() << "\n";
    }
  }

  void workerLoop()
  {
    while (running.load()) {
      std::vector<float> chunk;
      {
        std::unique_lock<std::mutex> lock(input_mutex);
        input_cv.wait(lock, [this]() {
          return has_pending_chunk || !running.load();
        });
        if (!running.load() && !has_pending_chunk) {
          break;
        }
        chunk = std::move(pending_chunk);
        has_pending_chunk = false;
      }
      if (enabled.load() && !chunk.empty()) {
        runInference(chunk);
      }
    }
  }
#endif
};

YamnetBellDetector::YamnetBellDetector(
  const YamnetBellConfig & config,
  DetectionCallback on_detected)
: impl_(std::make_unique<Impl>())
{
  impl_->config = config;
  impl_->on_detected = std::move(on_detected);
  impl_->enabled.store(config.enabled);
  impl_->threshold.store(config.threshold);
  impl_->cooldown_sec.store(config.cooldown_sec);

#ifdef HAVE_ONNXRUNTIME
  if (config.model_path.empty()) {
    impl_->format_summary = "no model_path configured";
    return;
  }
  std::ifstream ifs(config.model_path, std::ios::binary);
  if (!ifs.good()) {
    std::cerr << "[YamnetBellDetector] Model not found at: " << config.model_path << "\n";
    impl_->format_summary = "model missing (" + config.model_path + ")";
    return;
  }

  try {
    Ort::SessionOptions opts;
    opts.SetIntraOpNumThreads(1);
    opts.SetInterOpNumThreads(1);
    opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

    impl_->session = std::make_unique<Ort::Session>(impl_->env, config.model_path.c_str(), opts);
    if (impl_->session->GetInputCount() == 0 || impl_->session->GetOutputCount() == 0) {
      std::cerr << "[YamnetBellDetector] Invalid ONNX graph (missing inputs/outputs)\n";
      impl_->session.reset();
      return;
    }

    Ort::AllocatorWithDefaultOptions alloc;
    impl_->input_name = impl_->session->GetInputNameAllocated(0, alloc).get();
    const auto in_shape = impl_->session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    impl_->input_layout = detectInputLayout(in_shape);

    // Choose output tensor whose last dim == 521 (fallback to output 0)
    impl_->output_name = impl_->session->GetOutputNameAllocated(0, alloc).get();
    const size_t num_outputs = impl_->session->GetOutputCount();
    for (size_t i = 0; i < num_outputs; ++i) {
      const auto out_shape =
        impl_->session->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
      if (!out_shape.empty() && out_shape.back() == static_cast<int64_t>(kYamnetNumClasses)) {
        impl_->output_name = impl_->session->GetOutputNameAllocated(i, alloc).get();
        break;
      }
    }

    impl_->target_entries = loadTargetClasses(config.class_map_path, config.target_classes);
    impl_->initMelFrontend(config.sample_rate > 0 ? config.sample_rate : 16000);

    std::ostringstream oss;
    oss << layoutToString(impl_->input_layout)
        << ", classes=" << impl_->target_entries.size()
        << ", thr=" << config.threshold;
    impl_->format_summary = oss.str();

    impl_->ready.store(true);
    impl_->running.store(true);
    impl_->worker_thread = std::thread(&Impl::workerLoop, impl_.get());
  } catch (const std::exception & e) {
    std::cerr << "[YamnetBellDetector] Init failed: " << e.what() << "\n";
    impl_->session.reset();
    impl_->ready.store(false);
    impl_->format_summary = "init failed";
  }
#else
  impl_->format_summary = "ONNX Runtime not linked";
#endif
}

YamnetBellDetector::~YamnetBellDetector()
{
  if (impl_) {
    impl_->running.store(false);
    impl_->input_cv.notify_all();
    if (impl_->worker_thread.joinable()) {
      impl_->worker_thread.join();
    }
  }
}

bool YamnetBellDetector::isReady() const
{
  return impl_->ready.load();
}

std::string YamnetBellDetector::inputFormatSummary() const
{
  return impl_->format_summary;
}

void YamnetBellDetector::pushSamples(const float * samples, size_t count)
{
  if (!impl_->ready.load() || !impl_->enabled.load() || samples == nullptr || count == 0) {
    return;
  }

  std::lock_guard<std::mutex> lock(impl_->input_mutex);
  for (size_t i = 0; i < count; ++i) {
    impl_->ring_buffer.push_back(samples[i]);
  }
  while (impl_->ring_buffer.size() > kYamnetChunkSamples) {
    impl_->ring_buffer.pop_front();
  }
  impl_->samples_since_infer += count;

  if (impl_->ring_buffer.size() >= kYamnetChunkSamples &&
      impl_->samples_since_infer >= kYamnetHopSamples)
  {
    impl_->pending_chunk.assign(impl_->ring_buffer.begin(), impl_->ring_buffer.end());
    impl_->has_pending_chunk = true;
    impl_->samples_since_infer = 0;
    impl_->input_cv.notify_one();
  }
}

void YamnetBellDetector::updateRuntimeConfig(bool enabled, float threshold, double cooldown_sec)
{
  impl_->enabled.store(enabled);
  impl_->threshold.store(threshold);
  impl_->cooldown_sec.store(std::max(0.1, cooldown_sec));
}

}  // namespace athome_hri_cpp
