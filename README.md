<div align="center">

<img src="./docs/media/studio-console-zh.jpg" alt="RDK-Dino Studio Web Console" width="92%" />

# RDK-Dino Studio

**Zero-Install Web Console & ONNX Policy Deployment Interface for the Hiwonder RDK-Dino Robot**

[![License: AGPL-3.0](https://img.shields.io/badge/Code-AGPL--3.0-blue.svg)](LICENSE)
[![3D Model: CC BY-NC-SA 4.0](https://img.shields.io/badge/3D%20GLB-CC%20BY--NC--SA%204.0-orange.svg)](console/web/public/assets/imu-viewer-resources/CC-BY-NC-SA-4.0.txt)
[![Main Repo](https://img.shields.io/badge/Runtime-Hiwonder%2Frdk--dino-black.svg)](https://github.com/Hiwonder/rdk-dino)
[![RL Stack](https://img.shields.io/badge/RL-Hiwonder%2Frdk--dino__rl-FF7A2F.svg)](https://github.com/Hiwonder/rdk-dino_rl)

[**Open in Browser (`http://DEVICE_IP:8090`)**](#overview) · [**Online Simulator**](https://wonderrl.hiwonder.com/WonderDuck/Simulator/) · [**Main Robot Repo**](https://github.com/Hiwonder/rdk-dino) · [**RDK-Dino RL**](https://github.com/Hiwonder/rdk-dino_rl) · [**Community Forum**](https://forum.hiwonder.com/)

**English** | [简体中文](README_zh.md)

</div>

---

## Overview

**RDK-Dino Studio** is the onboard zero-install web console running on the **RDK-Dino** bipedal robot (`http://DEVICE_IP:8090`). Built with a lightweight Python backend (`console/server.py`), a Vite + Three.js frontend (`console/web/`), and a Rust web gamepad bridge (`webpadd/`), Studio lets you operate, calibrate, and deploy ONNX policies to RDK-Dino from any browser over Wi-Fi.

> [!NOTE]
> Use the console on a trusted local network. For full robot firmware updates, OTA recovery, and cross-compilation instructions, see the main repository **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)** ([Gitee Mirror](https://gitee.com/hiwonder_official/rdk-dino)).

---

## RDK-Dino Open-Source Ecosystem

| Component | Repository / Link | Role |
| :--- | :--- | :--- |
| **Onboard Control Runtime** | **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)** | Rust control daemons (`robotd`, `padd`, `mediad`, `tofd`, `updater`), integrates Studio as a git submodule |
| **Web Console (Studio)** | **[Hiwonder/rdk-dino_studio](https://github.com/Hiwonder/rdk-dino_studio)** *(this repo)* | Robot web console (`:8090`), 3D pose viewer, servo/IMU calibration, OTA & ONNX model deployment |
| **RL Training Stack** | **[Hiwonder/rdk-dino_rl](https://github.com/Hiwonder/rdk-dino_rl)** | MuJoCo Warp PPO training & ONNX policy export for direct upload into Studio |
| **Online Simulator** | **[wonderrl.hiwonder.com](https://wonderrl.hiwonder.com/WonderDuck/Simulator/)** | Zero-install browser sandbox for quick try-out of built-in policies |

---

## Key Capabilities

- **Motion Control & Low-Latency WebRTC FPV**: Dual virtual joysticks + head-pose control, `4:3` hardware-encoded H.264 WebRTC camera feed (`IMX219` on RDK X5), one-click RL skill triggers (`Sit`, `Ground Pick`, `Kick Left/Right`, `Rest`), jaw opening slider, dinosaur sound effects (`dino1`–`dino16`), and built-in autonomous modes (target tracking, line following, person following, ToF obstacle avoidance).
- **Real-Time Device Status & 3D Digital Twin**: Interactive Three.js 3D robot pose viewer synchronized with onboard IMU orientation, live control-loop period/delay/timeout telemetry, max servo temperature, CPU load, and battery voltage monitoring.
- **IMU Calibration & Servo Debugging**: Guided IMU calibration workflows, per-joint offset trimming across all 15 `HX-08LCM` servos, torque release/enable toggles, and live runtime parameter tuning.
- **Visual Action Editor**: Timeline-based keyframe editor to author, preview, and play back custom multi-joint action groups.
- **ONNX Model Management (Sim-to-Real)**: Upload custom `.onnx` policies exported from **[rdk-dino_rl](https://github.com/Hiwonder/rdk-dino_rl)** or fetch official online RDK-Dino models directly in Studio (`model_deploy.py`), binding them to behavior slots without reflashing firmware.
- **Network & Visual OTA Updates**: Configure Wi-Fi STA/AP settings, view Bluetooth MAC for PS3 controller pairing, and run rollback-safe Online or Offline software updates in **Settings → Software version** (Studio 0.2.0+).

---

## Repository Structure

| Path | Description |
| :--- | :--- |
| `console/server.py` | Console HTTP/API server (`:8090`) bridging the web UI with `robotd`, network settings, online models & OTA |
| `console/model_deploy.py`, `console/robot_model_deploy.py` | Validation and slot deployment pipeline for `.onnx` RL policies on-device |
| `console/web/` | Vite + Three.js (`0.180.0`) frontend source (`src/`) and prebuilt assets (`build/`) |
| `console/tests/` | Automated tests for console backend and model deployment flows |
| `webpadd/` | Rust web-gamepad daemon & systemd unit (`webpadd`) |

---

## Frontend Development & Deployment

`rdk-dino_studio` is mounted inside **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)** at `extensions/rdk-dino_studio`.

```bash
cd console/web
npm ci
npm run build   # outputs to console/web/build/
```

To cross-compile `webpadd` and deploy updated Studio builds to your physical RDK-Dino, follow the [Update, Build & Deployment Guide](https://github.com/Hiwonder/rdk-dino/blob/main/docs/update-and-deployment.md#cross-compile-on-a-computer).

---

## Licenses

- Studio console and backend source code is licensed under [AGPL-3.0](LICENSE).
- The bundled RDK-Dino 3D GLB model for the IMU viewer is licensed under **CC BY-NC-SA 4.0**: [Attribution and modifications](console/web/public/assets/imu-viewer-resources/NOTICE.txt) · [License text](console/web/public/assets/imu-viewer-resources/CC-BY-NC-SA-4.0.txt).

## Related Links

- **GitHub**: https://github.com/Hiwonder/rdk-dino_studio
- **Gitee (China Mirror)**: https://gitee.com/hiwonder_official/rdk-dino_studio
- **Community Forum**: https://forum.hiwonder.com/
