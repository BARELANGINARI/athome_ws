# Analisis Arsitektur Pembagian Komputasi CPU vs GPU (`task/receptionist/launch/run.sh`)

Dokumen ini menganalisis bagaimana beban komputasi dibagi antara **CPU** dan **GPU** ketika menjalankan skrip peluncuran [run.sh](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/run.sh), berdasarkan audit kode sumber, file konfigurasi, *linked libraries* pada binary hasil build, serta spesifikasi perangkat keras target.

---

## 1. Profil Perangkat Keras & Topologi Eksekusi

### Spesifikasi Mesin Target
* **CPU:** 11th Gen Intel(R) Core(TM) i7-1165G7 @ 2.80 GHz (**4 core fisik / 8 thread**)
* **RAM:** 15 GiB (+ 4.0 GiB Swap)
* **GPU:** NVIDIA GeForce **RTX 2060** (**6144 MiB / 6 GB VRAM**, driver `595.99.02`) — sekaligus berperan sebagai **OpenGL renderer** (`NVIDIA GeForce RTX 2060/PCIe/SSE2`)

### Topologi Peluncuran
Saat [run.sh](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/run.sh) dijalankan, [terminator.config](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/terminator.config) membuka 6 terminal pane secara paralel (dengan *staggered delay* 0–5 detik) yang menjalankan sekitar **±24 proses ROS 2** aktif secara bersamaan:

```mermaid
flowchart LR
    subgraph CPU["CPU: Intel i7-1165G7 (4 Core / 8 Thread)"]
        HW["Pane 1: Hardware\nnucleo (33.33 Hz) + RPLiDAR + 2x Static TF"]
        NAV["Pane 2: Navigation (Nav2 - 14 proses)\nAMCL, DWB 20 Hz, Costmap, BT Navigator"]
        FACE["Pane 3: Face Display\nHTTP :8080 + WebSocket :8766"]
        VCPU["Pane 4: Vision (CPU side)\nYuNet, CIE-Lab, 2x PointCloud Copy"]
        HCPU["Pane 5: HRI (CPU side)\nPortAudio, Adaptive VAD, Spectral FFT,\nSilero VAD (1T), Piper TTS, FSM Manager"]
        ARM["Pane 6: Arm Server\nDynamixel Serial 50 Hz"]
    end

    subgraph GPU["GPU: NVIDIA GeForce RTX 2060 (6 GB VRAM)"]
        ZED["ZED SDK (CUDA + TensorRT)\nDepth PERFORMANCE HD720 30FPS + BODY_34 + PosTrack"]
        ORT["Vision ONNX Runtime (CUDA EP)\nYOLOv8n, SegFormer, CLIP,\nGenderAge, Color, Hair"]
        WHISP["whisper.cpp (GGML CUDA)\nlarge-v3-turbo Q5_0 + FlashAttn"]
        OGL["OpenGL / Display\nRViz2 + OpenCV POV 30FPS"]
    end

    VCPU <-->|"PCIe DMA + Default Stream"| ZED
    VCPU <-->|"Default Stream"| ORT
    HCPU -->|"Burst per ucapan"| WHISP
    NAV -.->|"TF/Map/Costmap"| OGL
```

---

## 2. Pembagian Komputasi per Subsistem

| Pane | Launch File | Node / Komponen Utama | Eksekutor | Karakteristik Beban & Detail Teknis |
| :--- | :--- | :--- | :--- | :--- |
| **1. Hardware** | [hardware.launch.py](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/hardware.launch.py) → [nucleo.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_base/launch/nucleo.launch.py) | `nucleo`, `rplidar_composition`, 2× `static_transform_publisher` | **100% CPU** | **Kontinu, ringan, sensitif latensi.** Loop kontrol UDP & odometri berjalan pada `33.33 Hz` ([main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_base/main.cpp#L38-L40)) ditambah pembacaan scan LiDAR 2D. |
| **2. Navigation** | [motion.launch.py](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/motion.launch.py) → [navigation.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_navigation/launch/navigation.launch.py) | **Nav2 Stack (14 proses terpisah)** + `receptionist_node` | **100% CPU** | **Tinggi saat robot bergerak.** `use_composition=False` memisahkan `amcl`, `map_server`, `controller_server`, `planner_server`, `smoother_server`, `route_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother`, `collision_monitor`, `opennav_docking`, dan 2× `lifecycle_manager` ke proses terpisah. |
| **2. Visualisasi** | [navigation.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_navigation/launch/navigation.launch.py#L191-L203) | `rviz2` (`rviz:=true`, `rviz_software:=false`) | **CPU + GPU (OpenGL)** | **Kontinu.** Rendering 3D menggunakan akselerasi hardware RTX 2060. |
| **3. Face** | [face.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_face_display/launch/face.launch.py) | `robot_face_node` ([face_node.py](file:///home/cyan/Documents/athome-ws/src/athome_face_display/athome_face_display/face_node.py)) | **100% CPU** | **Sangat ringan / event-driven.** Server HTTP (`:8080`) + WebSocket bridge (`:8766`), dengan `browser:=false` secara default. |
| **4. Camera / Vision** | [camera.launch.py](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/camera.launch.py) → [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp) | **ZED SDK** (Depth `PERFORMANCE`, `HD720` 30 FPS, Positional Tracking, `HUMAN_BODY_FAST` `BODY_34`) | **GPU (CUDA & TensorRT)** | **Kontinu, beban GPU utama.** Dipacu oleh `zed_.grab()` di thread utama timer `5 ms` ([main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L3361-L3362), [L6441-L6494](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L6441-L6494)). |
| **4. Camera / Vision** | [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L766-L864), [receptionist_params.yaml](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/receptionist_params.yaml#L181-L239) | **ONNX Runtime CUDA EP:** `yolov8n_sim.onnx` (13 MB), `segformer_face_parsing.onnx` (325 MB), `clip_vision_hairstyle.onnx` (336 MB), `genderage.onnx` (1.3 MB), `color_model.onnx` (2.3 MB), `hair_model.onnx` (15 KB) | **GPU (CUDA/cuDNN) + 2T CPU/sesi** | **Periodik / Burst di `inferenceWorkerLoop`.** Setiap `OrtModel` memakai `IntraOpNumThreads(2)`, `InterOpNumThreads(1)`, dan CUDA EP (`device_id=0`). YOLO jalan tiap `yolo_stride=2` siklus; atribut orang jalan tiap `person_attr_frame % 3 == 0` ([main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L4324)). |
| **4. Camera / Vision** | [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L1174-L1211), [L6398](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L6398) | **YuNet (`cv::FaceDetectorYN`)**, CIE-Lab, depth masking, **2× memcpy point cloud**, `cv::imshow("POV")` | **CPU + GPU (OpenGL)** | **Sedang–Tinggi.** YuNet memakai backend default OpenCV (**CPU**). `debug_window: true` merender jendela POV 30 FPS via OpenGL GPU. |
| **5. HRI (STT)** | [hri.launch.py](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/hri.launch.py) → [stt_engine_node.cpp](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/src/stt_engine_node.cpp) | PortAudio + Adaptive VAD + Denoiser Spectral FFT + **Silero VAD ONNX** (`silero_vad.onnx`, 2.2 MB) | **100% CPU** | **Ringan & terisolasi.** Silero VAD dikunci ke `IntraOpNumThreads(1)` dan `InterOpNumThreads(1)` ([neural_vad.cpp](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/src/neural_vad.cpp#L42-L45)). |
| **5. HRI (STT)** | [whisper_asr.cpp](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/src/whisper_asr.cpp), [params.yaml](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/config/params.yaml#L56-L66) | **`whisper.cpp` (`ggml-large-v3-turbo-q5_0.bin`, 548 MB)** | **GPU (GGML CUDA) + 2T CPU** | **Resident di VRAM, komputasi *burst* saat ada ucapan.** Terverifikasi ter-link dengan `libggml-cuda.so.1`, `whisper_use_gpu: true`, `whisper_flash_attn: true`, dan `whisper_n_threads: 2`. |
| **5. HRI (TTS & FSM)** | [tts_engine.py](file:///home/cyan/Documents/athome-ws/src/athome_hri/athome_hri/tts_engine.py), [receptionist_manager.cpp](file:///home/cyan/Documents/athome-ws/src/task/receptionist/src/receptionist_manager.cpp) | **Piper TTS ONNX** (`en_US-lessac-medium.onnx`, 61 MB) + `receptionist_manager` | **100% CPU** | **Ringan / Burst.** `tts_use_cuda: false` ([params.yaml](file:///home/cyan/Documents/athome-ws/src/athome_hri/config/params.yaml#L86)) agar tidak memakai VRAM; kalimat yang pernah diucapkan diambil dari disk WAV cache. |
| **6. Arm** | [arm.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_arm/launch/arm.launch.py) | `arm_motion_server` ([arm_motion_server.cpp](file:///home/cyan/Documents/athome-ws/src/athome_arm/src/arm_motion_server.cpp)) | **100% CPU** | **Sangat ringan (I/O-bound).** Komunikasi serial Dynamixel 1 Mbps (50 Hz saat eksekusi gerak). |

---

## 3. Analisis Arsitektural: Pola Beban, Risiko, & Bottleneck

Secara keseluruhan, desain sistem sudah memanfaatkan **pemisahan fase (*time-division multiplexing*)**:
* Saat robot **bernavigasi** (beban CPU Nav2 tinggi), `whisper.cpp` dalam kondisi *idle* dan Piper TTS tidak aktif.
* Saat robot **berdialog** (beban GPU `whisper.cpp` dan ekstraksi atribut Vision aktif), Nav2 dalam kondisi *idle*, serta mikrofon otomatis di-*mute* ketika TTS berbicara.
* Model audio ringan (**Silero VAD**, **Denoiser**, **Piper TTS**) sengaja diletakkan di **CPU** agar tidak memperebutkan VRAM RTX 2060.

Namun, terdapat **4 area risiko dan bottleneck utama** yang teridentifikasi dari kode dan konfigurasi:

### 3.1. Tekanan VRAM RTX 2060 (6 GB) Sangat Tipis (*Near-OOM Risk*)
Walaupun model minuman dan aksesoris (`hat`, `glasses`) dinonaktifkan di [receptionist_params.yaml](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/receptionist_params.yaml#L195-L225), total pemakaian VRAM tetap tinggi karena:
1. **ZED SDK** (HD720 Depth `PERFORMANCE` + Positional Tracking + TensorRT `BODY_34`): ~**1.0 – 1.5 GB** *(estimasi tipikal SDK)*.
2. **`whisper.cpp`** (`ggml-large-v3-turbo-q5_0.bin` 548 MB + buffer komputasi/KV cache di proses `stt_engine_node`): ~**0.9 – 1.2 GB**.
3. **Vision ONNX Runtime CUDA (multi-sesi terpisah)**:
   * Di [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L3629-L3651), **`segformer_face_parsing.onnx` (325 MB)** dan **`clip_vision_hairstyle.onnx` (336 MB)** dimuat **secara hardcoded** ke GPU CUDA untuk mode `receptionist`, meskipun tidak dideklarasikan di YAML.
   * Setiap `OrtModel` membuat `Ort::Session` terpisah tanpa *shared allocator*, sehingga masing-masing mengalokasikan BFC arena & cuDNN workspace sendiri.
4. **OpenGL (`rviz2` + OpenCV `POV` + Desktop/X11)**: ~**0.3 – 0.6 GB**.

Akibatnya, puncak penggunaan VRAM mendekati batas **6 GB**, menyisakan *headroom* yang sempit saat semua subsistem aktif bersamaan.

### 3.2. Kontensi GPU Antar-Proses & CUDA Default Stream
* Tiga konsumen CUDA berjalan di `GPU 0` secara independen: **ZED SDK**, **ONNX Runtime (Vision)**, dan **`whisper.cpp` (HRI)**, ditambah **OpenGL (`rviz2` & `POV`)**.
* Semua `OrtModel` di `athome_vision` memakai `cuda_opts.do_copy_in_default_stream = 1` ([main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L788)), yang menserialisasi transfer memori dan eksekusi kernel pada *default stream*. Node vision mengompensasi perebutan resource GPU ini dengan jeda manual `15 ms` di akhir siklus `inferenceWorkerLoop` ([main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L6550)).

### 3.3. Potensi *CPU Starvation* pada i7-1165G7 (4 Core)
1. **DWB Local Planner Oversampling:** Di [nav2_params.yaml](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/nav2_params.yaml#L118-L127), konfigurasi `vx_samples: 20`, `vy_samples: 15`, `vtheta_samples: 61` (hingga **18.300 kombinasi trajektori**) dengan `short_circuit_trajectory_evaluation: False` pada **20 Hz** menghasilkan beban CPU tinggi (terlihat dari komentar di baris 50 bahwa `default_server_timeout` dinaikkan dari 20 ms ke 1000 ms untuk mencegah *false timeout* saat *CPU spikes*).
2. **Nav2 Non-Composed & Node Tidak Terpakai:** `use_composition=False` membuat 14 proses terpisah dengan overhead serialisasi DDS, termasuk node yang tidak dipakai pada skenario Receptionist seperti `opennav_docking` (50 Hz), `route_server`, dan `collision_monitor` (pass-through).
3. **Double Memcpy Point Cloud:** Di [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L6476-L6510), tiap siklus inferensi melakukan `retrieveMeasure` (GPU→CPU untuk `1280×720` `XYZ` float4 ≈ 14.7 MB), kemudian `zed_point_cloud_.copyTo(worker_cloud_)`, lalu disalin lagi di worker thread (`worker_cloud_.copyTo(cloud)`).

### 3.4. Temuan Audit Konfigurasi vs Runtime Aktual
1. **ArcFace tidak termuat dari folder `receptionist/`:** File [arcface_w600k_r50.onnx](file:///home/cyan/Documents/athome-ws/src/athome_vision/models/receptionist/arcface_w600k_r50.onnx) saat ini berupa **pointer Git LFS (134 byte)**, sementara file biner aslinya (167 MB) berada di [arcface_w600k_r50.onnx](file:///home/cyan/Documents/athome-ws/src/athome_vision/models/arcface_w600k_r50.onnx).
2. **DeepFilterNet2 fallback ke Spectral FFT:** [params.yaml](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/config/params.yaml#L37) meminta `stt_denoiser_backend: "deepfilternet2"`, namun hasil `ldd` pada `stt_engine_node` menunjukkan `libdf` dan `librnnoise` tidak ter-link, sehingga [audio_enhancer.cpp](file:///home/cyan/Documents/athome-ws/src/athome_hri_cpp/src/audio_enhancer.cpp#L218-L243) otomatis menggunakan **STFT Spectral Subtraction (CPU)**.
3. **YAMNet Bell non-aktif otomatis:** Parameter `yamnet_bell_enabled: true` di YAML HRI tidak memakan CPU karena file `models/yamnet.onnx` tidak tersedia di direktori model.

---

## 4. Rekomendasi Optimasi Arsitektur

1. **Ringankan Beban CPU Nav2 (Prioritas Tinggi):**
   * Perkecil grid sampling DWB di [nav2_params.yaml](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/nav2_params.yaml#L118-L127) (misalnya `vx_samples: 12`, `vy_samples: 7`, `vtheta_samples: 25`, dan evaluasi ulang `short_circuit_trajectory_evaluation: True` jika jalur tetap stabil) untuk memangkas evaluasi trajektori hingga ~8× lebih ringan.
   * Uji pengaktifan `use_composition:=True` di [navigation.launch.py](file:///home/cyan/Documents/athome-ws/src/athome_navigation/launch/navigation.launch.py#L270) agar node Nav2 berjalan dalam satu kontainer proses dengan komunikasi *intra-process*.
2. **Amankan Headroom VRAM RTX 2060:**
   * Tambahkan flag parameter YAML untuk mengontrol pemuatan **SegFormer (325 MB)** dan **CLIP Hairstyle (336 MB)** di [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L3629-L3651) (atau jalankan secara *on-demand* / CPU hanya saat fase atribut tamu) untuk menghemat **>1 GB VRAM**.
   * Saat mode kompetisi/produksi, matikan rendering visual yang tidak diperlukan: `rviz:=false` di [motion.launch.py](file:///home/cyan/Documents/athome-ws/src/task/receptionist/launch/motion.launch.py#L44) dan `debug_window: false` di [receptionist_params.yaml](file:///home/cyan/Documents/athome-ws/src/task/receptionist/config/receptionist_params.yaml#L228).
3. **Hilangkan Double Copy Point Cloud di `athome_vision`:**
   * Ubah pola `copyTo` ganda pada `worker_cloud_` di [main.cpp](file:///home/cyan/Documents/athome-ws/src/athome_vision/src/main.cpp#L6480-L6510) menjadi *double-buffering / swap* untuk mengurangi beban bandwidth memori CPU dan durasi *mutex lock*.
4. **Batasi Thread CPU Piper TTS:**
   * `PiperVoice.load(..., use_cuda=False)` di [tts_engine.py](file:///home/cyan/Documents/athome-ws/src/athome_hri/athome_hri/tts_engine.py#L94) menggunakan pengaturan thread default ONNX Runtime. Membatasi thread CPU ke 2 akan mencegah lonjakan CPU sesaat saat *cache miss*.
5. **Selesaikan Pointer Git LFS ArcFace:**
   * Pulihkan file biner 167 MB ke [arcface_w600k_r50.onnx](file:///home/cyan/Documents/athome-ws/src/athome_vision/models/receptionist/arcface_w600k_r50.onnx) (misalnya lewat `git lfs pull` atau salin dari model induk) dan pantau puncak VRAM dengan `nvidia-smi` saat fase deteksi wajah + STT berjalan bersamaan.
