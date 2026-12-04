#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace athome_hri_cpp
{

struct YamnetBellConfig
{
  bool enabled{true};
  std::string model_path;
  std::string class_map_path;
  int sample_rate{16000};
  float threshold{0.30f};
  double cooldown_sec{3.0};
  std::vector<std::string> target_classes{
    "Doorbell",
    "Ding-dong",
    "Bell",
    "Chime",
    "Ding",
    "Church bell",
    "Jingle bell",
    "Bicycle bell",
    "Telephone bell ringing",
    "Buzzer"
  };
};

struct BellDetection
{
  std::string class_name;
  int class_index{-1};
  float score{0.0f};
};

/**
 * @brief CPU-only YAMNet ONNX acoustic doorbell/bell detector (1 thread, non-blocking).
 *
 * Consumes 16 kHz mono PCM frames from AudioCapture and performs asynchronous sliding-window
 * inference on a dedicated worker thread. Automatically detects whether the ONNX model expects
 * a raw waveform ([N] / [1, N]) or a 96x64 log-mel spectrogram patch ([1, 1, 96, 64] / variants).
 */
class YamnetBellDetector
{
public:
  using DetectionCallback = std::function<void(const BellDetection &)>;

  YamnetBellDetector(const YamnetBellConfig & config, DetectionCallback on_detected);
  ~YamnetBellDetector();

  YamnetBellDetector(const YamnetBellDetector &) = delete;
  YamnetBellDetector & operator=(const YamnetBellDetector &) = delete;

  bool isReady() const;
  std::string inputFormatSummary() const;
  void pushSamples(const float * samples, size_t count);
  void updateRuntimeConfig(bool enabled, float threshold, double cooldown_sec);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace athome_hri_cpp
