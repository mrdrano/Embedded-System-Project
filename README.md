# Real-Time Fan Vibration Anomaly Detection

A real-time vibration monitoring and anomaly detection system built on **Raspberry Pi 5** running a **PREEMPT_RT Linux** kernel. The system samples 3-axis acceleration from an **MPU6050** IMU at 1 kHz, extracts time- and frequency-domain vibration features, and flags mechanical anomalies with deterministic real-time scheduling.

---

## Hardware Setup

| Component | Specification | Notes |
| :--- | :--- | :--- |
| Host | Raspberry Pi 5 | Linux with `PREEMPT_RT` kernel |
| Sensor | MPU6050 (6-axis IMU) | I2C bus 1 (`/dev/i2c-1`), address `0x68` |
| Trigger | Tactile push button | GPIO 17 (active-low to GND) for manual fault injection |

```text
Raspberry Pi 5
 ├── I2C-1 (SDA / SCL) ──> MPU6050 (0x68)
 └── GPIO 17           ──> Button ──> GND
```

---

## System Overview

- **Device Tree & Driver (`mpu6050-overlay.dts`, `mpu6050_driver.c`)**: Registers the MPU6050 on I2C-1 via a DT overlay, verifies `WHO_AM_I` on startup, wakes the sensor, and performs burst reads of raw 16-bit 3-axis acceleration (`X`, `Y`, `Z`).
- **Real-Time Loop (`main.c`)**: Runs a `SCHED_FIFO` POSIX thread (`pthread` / `sched.h`) sampling at 1 kHz while measuring per-frame scheduling latency and real-time event counts.
- **Feature Extraction & Detection**:
  - **Baseline calibration**: Uses the first 512 frames to establish normal operating statistics.
  - **Features**: Vibration RMS ($\sqrt{\frac{1}{N}\sum x^2}$), dominant frequency via FFT, harmonic-to-fundamental ratio, and a weighted anomaly score.
  - **Alerting**: Compares live metrics against the baseline and raises an alert when thresholds are exceeded.

---

## Repository Layout

```text
ESProject/
├── main.c                              # Real-time acquisition, DSP, and anomaly detection
├── mpu6050_driver.c                    # MPU6050 I2C interface
├── mpu6050-overlay.dts                 # Device Tree overlay source
├── mpu6050.dtbo                        # Compiled Device Tree overlay
├── plot_fan_log.py                     # Offline multi-metric chart generator
├── plot_score_from_log.py              # Anomaly score plotter
├── plot_score_live.py                  # Live anomaly score monitor
├── fan_log.txt                         # Sample runtime log
├── fan_log_charts/                     # Generated plots (score, frequency, RMS, harmonics, RT latency)
├── Embedded System proposal.pptx       # Project proposal slides
└── project_result_presentation.pptx    # Final presentation slides
```

---

## Build & Run

### 1. Load the Device Tree Overlay
```bash
cd ESProject
dtc -@ -I dts -O dtb -o mpu6050.dtbo mpu6050-overlay.dts
sudo dtoverlay mpu6050.dtbo

# Verify sensor presence at 0x68
i2cdetect -y 1
```

### 2. Compile
```bash
gcc -O2 -Wall -Wextra -pthread main.c -lm -o fan_vibration_rt
```

### 3. Run
Root privileges are required for `SCHED_FIFO` priority, `/dev/i2c-1`, and GPIO access:
```bash
sudo ./fan_vibration_rt > fan_log.txt

# Or run in the background
sudo nohup ./fan_vibration_rt > fan_log.txt 2>&1 &
```

---

## Log Format & Visualization

Sample lines from `ESProject/fan_log.txt`:
```text
[Frame 1] RMS: 12.45 Hz: 150.2 Score: 0.85 Latency: 2.3ms Events: 0
...
[Frame 512] Baseline complete, entering detection mode
[Frame 513] RMS: 12.52 Hz: 150.2 Score: 0.89 Latency: 2.2ms Events: 0
```

Generate offline analysis plots (`score_line.png`, `frequency_line.png`, `rms_vibration_line.png`, `harmonic_ratio_line.png`, `harmonic_amplitude_line.png`, `rt_latency_line.png`, `rt_event_counts.png`):
```bash
python3 plot_fan_log.py fan_log.txt --config-frame 512 --out-dir fan_log_charts
```

Monitor the anomaly score in real time:
```bash
python3 plot_score_live.py fan_log.txt
```

<p align="center">
  <img src="ESProject/fan_log_charts/score_line.png" alt="Anomaly score over time" width="48%" />
  <img src="ESProject/fan_log_charts/rt_latency_line.png" alt="Real-time scheduling latency" width="48%" />
</p>

---

## Key Parameters (`ESProject/main.c`)

```c
#define SAMPLING_RATE      1000   // 1 kHz
#define BASELINE_FRAMES    512    // Frames used for baseline calibration
#define ANOMALY_THRESHOLD  2.5    // Composite anomaly score threshold
#define RMS_THRESHOLD      1.5    // RMS vibration threshold
#define REALTIME_PRIORITY  50     // SCHED_FIFO priority
#define LATENCY_WARN_MS    10     // Latency warning threshold (ms)
```

---

## Slides

- [Project Proposal](./ESProject/Embedded%20System%20proposal.pptx)
- [Final Presentation](./ESProject/project_result_presentation.pptx)
