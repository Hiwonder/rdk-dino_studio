<div align="center">

<img src="./docs/media/studio-console-zh.jpg" alt="RDK-Dino Studio 网页控制台" width="100%" />

# RDK-Dino Studio

**RDK-Dino 双足恐龙机器人板端免安装 Web 控制台与 ONNX 策略部署中心**

[![License: AGPL-3.0](https://img.shields.io/badge/Code-AGPL--3.0-blue.svg)](LICENSE)
[![3D Model: CC BY-NC-SA 4.0](https://img.shields.io/badge/3D%20GLB-CC%20BY--NC--SA%204.0-orange.svg)](console/web/public/assets/imu-viewer-resources/CC-BY-NC-SA-4.0.txt)
[![Main Repo](https://img.shields.io/badge/主控仓库-Hiwonder%2Frdk--dino-black.svg)](https://github.com/Hiwonder/rdk-dino)
[![RL Stack](https://img.shields.io/badge/RL训练-Hiwonder%2Frdk--dino__rl-FF7A2F.svg)](https://github.com/Hiwonder/rdk-dino_rl)

[**浏览器直接访问（`http://设备IP:8090`）**](#简介) · [**体验在线仿真器**](https://wonderrl.hiwonder.com.cn/RDKDino/Simulator/) · [**板端主仓库**](https://github.com/Hiwonder/rdk-dino) · [**RDK-Dino RL**](https://github.com/Hiwonder/rdk-dino_rl) · [**中文社区**](https://forum.hiwonder.com.cn/)

[English](README.md) | **简体中文**

</div>

---

## 简介

**RDK-Dino Studio** 是运行在 **RDK-Dino** 双足恐龙机器人（RDK X5）板端的免安装网页控制台。机器人开机后，在同一局域网内的浏览器打开 `http://设备IP:8090` 即可直接使用。前端基于 Vite + Three.js（`console/web/`），配合轻量 Python 后端（`console/server.py`）和 Rust 网页手柄服务（`webpadd/`），一站式提供运动控制、实时图传、三维姿态监控、参数校准与强化学习模型管理。

> [!NOTE]
> 请在可信的局域网环境中使用控制台。机器人的固件升级、OTA 回滚保护与电脑交叉编译部署流程，请参阅主仓库 **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)**（[Gitee 镜像](https://gitee.com/hiwonder_official/rdk-dino)）。

---

## RDK-Dino 全栈开源生态联动

| 组件 | 仓库 / 入口 | 职责定位 |
| :--- | :--- | :--- |
| **板端主控运行时** | **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)** | Rust 核心守护进程（`robotd`、`padd`、`mediad`、`tofd`、`updater`），以子模块集成 Studio |
| **Web 控制台 (Studio)** | **[Hiwonder/rdk-dino_studio](https://github.com/Hiwonder/rdk-dino_studio)** *（本仓库）* | `:8090` 网页控制台、3D 姿态可视化、舵机与 IMU 标定、OTA 及 `.onnx` 模型部署 |
| **强化学习训练工程** | **[Hiwonder/rdk-dino_rl](https://github.com/Hiwonder/rdk-dino_rl)** | MuJoCo Warp PPO 训练并导出 `.onnx` 策略，可直接上传到 Studio 在真机运行 |
| **在线浏览器仿真器** | **[wonderrl.hiwonder.com.cn](https://wonderrl.hiwonder.com.cn/RDKDino/Simulator/)** | 免安装浏览器快速体验双足 RL 动作策略 |

---

## 核心功能模块

- **运动控制与 WebRTC 实时图传**：提供双虚拟摇杆与头部姿态控制、RDK X5 硬件 H.264 编码 `4:3` 低延迟摄像头图传、一键触发内置强化学习动作库（坐下、地面拾取、左踢、右踢、休息）、嘴部开合与趣味恐龙音效播放（`dino1`–`dino16`），以及目标追踪、自主巡线、行人跟随与 ToF 自动避障玩法。
- **设备状态与 3D 数字孪生**：基于 Three.js 实时渲染 RDK-Dino 三维姿态模型，同步展示控制周期/延迟/超时指标、舵机最高温度、CPU 温度/占用、内存与电池电压状态。
- **IMU 校准与舵机调试**：内置 IMU 标定流程、全身 15 路 `HX-08LCM` 关节偏置微调、一键关节卸力/上力切换与在线运行参数调优。
- **动作编辑器**：可视化关键帧时间轴编辑，轻松编排并试运行自定义关节动作组。
- **ONNX 模型管理（Sim-to-Real 部署入口）**：支持将 **[rdk-dino_rl](https://github.com/Hiwonder/rdk-dino_rl)** 训练导出的 `.onnx` 策略文件直接上传到真机并绑定动作槽位（`model_deploy.py`），亦支持一键拉取官方在线模型更新，无需重新编译固件。
- **网络管理与可视化 OTA**：支持 Wi-Fi 局域网/热点切换、查看蓝牙 MAC 地址（用于 PS3 手柄配对），并在「系统设置 → 软件版本」中完成带异常自动回滚保护的在线或离线软件升级（Studio 0.2.0+）。

---

## 目录结构

| 路径 | 说明 |
| :--- | :--- |
| `console/server.py` | Studio 后端服务（`:8090`），对接 `robotd` 控制接口、网络配置、在线模型与 OTA 更新 |
| `console/model_deploy.py`、`console/robot_model_deploy.py` | 自定义 ONNX 策略的校验与板端槽位部署模块 |
| `console/web/` | 基于 Vite + Three.js（`0.180.0`）的网页前端源码（`src/`）与构建产物（`build/`） |
| `console/tests/` | Studio 后端与模型部署自动化测试 |
| `webpadd/` | Rust 网页虚拟手柄服务（`webpadd`）及 systemd 配置 |

---

## 前端本地构建与联调

`rdk-dino_studio` 作为子模块挂载在主仓库 **[Hiwonder/rdk-dino](https://github.com/Hiwonder/rdk-dino)** 的 `extensions/rdk-dino_studio` 目录下：

```bash
cd console/web
npm ci
npm run build   # 构建输出至 console/web/build/
```

如需交叉编译 `webpadd` 并同步部署到 RDK-Dino 实机，请参阅主仓库的 [更新、编译与部署指南](https://github.com/Hiwonder/rdk-dino/blob/main/docs/update-and-deployment_zh.md#在电脑上交叉编译)。

---

## 开源协议

- 控制台与服务端源码采用 [AGPL-3.0 许可证](LICENSE)。
- 控制台三维视图中使用的 RDK-Dino GLB 模型采用 **CC BY-NC-SA 4.0**：[署名和修改说明](console/web/public/assets/imu-viewer-resources/NOTICE.txt) · [许可证全文](console/web/public/assets/imu-viewer-resources/CC-BY-NC-SA-4.0.txt)。

## 相关资源

- **GitHub 仓库**：https://github.com/Hiwonder/rdk-dino_studio
- **Gitee 国内镜像**：https://gitee.com/hiwonder_official/rdk-dino_studio
- **技术交流社区**：[Hiwonder 中文社区](https://forum.hiwonder.com.cn/)
