# AprilTag 板卡定位与位置闭环

板卡主程序位于 [apriltag-cpp/](apriltag-cpp/)。它通过 USB V4L2 相机识别 `tag36h11`，计算毫米位姿，并通过 Web UI、HTTP 和 SSE 输出坐标。Web UI 提供视频预览、相机设置、性能测试、系统日志、位置闭环、SO-ARM101 机械臂追踪和标定工作台。位置与速度闭环在板端计算，通过 MAVLink 与 PX4 通信。

2026-12-11 核对了 Orange Pi 板卡 [192.168.31.147 的 Web UI](http://192.168.31.147:5001/)。主服务 `apriltag-cpp.service` 正在运行，工作目录为 `/opt/apriltag-cpp`，使用 `build-orangepi/apriltag-cpp`。相机配置为已标定的 1280×720、YUY2、请求 120 FPS。机械臂标定服务 `aptag-arm-calibration.service` 按需启动。标准安装脚本将主程序构建到 `build/apriltag-cpp`。

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| [apriltag-cpp/src/](apriltag-cpp/src/) 和 [include/](apriltag-cpp/include/) | C++17 采集、识别、位姿、Web 服务、位置闭环和 MAVLink |
| [apriltag-cpp/web/](apriltag-cpp/web/) | 板卡 Web UI |
| [apriltag-cpp/arm/](apriltag-cpp/arm/) | SO-ARM101 标定工作台及追踪查表数据生成 |
| [apriltag-cpp/tests/](apriltag-cpp/tests/) | 识别、坐标系、检测并行和控制回归测试 |
| [apriltag-cpp/scripts/](apriltag-cpp/scripts/) 和 [deploy/](apriltag-cpp/deploy/) | 板端构建、安装、systemd 服务与配置说明 |
| [calibration/](calibration/) | 相机内参、机械臂标定状态、反向查表数据和棋盘格标定结果 |
| [app.py](app.py)、[calibrate.py](calibrate.py)、[deploy/](deploy/) | 旧版 Python Web 服务、棋盘格标定和板卡回退资料 |

## Linux 构建与测试

在 Ubuntu/Debian 安装依赖后，从仓库根目录运行以下命令。构建脚本会执行 CTest。

```sh
sudo apt-get install build-essential cmake pkg-config libopencv-dev libapriltag-dev libcpp-httplib-dev nlohmann-json3-dev
cd apriltag-cpp
sh scripts/build.sh
```

新板卡部署时，在 `apriltag-cpp/` 目录执行 `sudo sh scripts/install.sh`，再用 `sudo systemctl start apriltag-cpp` 启动。已有 Python 服务占用同一摄像头时，先释放摄像头。安装细节、配置迁移和回退见 [C++ 部署说明](apriltag-cpp/README.md#板卡安装与启动)。

## 配置与接口

首次安装从 [config.example.json](apriltag-cpp/config.example.json) 创建 `config.json`。按实际设备设置相机格式、内参和 Tag 黑框边长。位置控制及飞控串口默认关闭。板端配置文件位于 `/opt/apriltag-cpp/config.json`。现有相机和机械臂的标定文件及恢复方法见 [标定归档](calibration/README.md)。

| 入口 | 用途 |
| --- | --- |
| `GET /` | Web UI |
| `GET /api/status` | 识别状态、相机设置和流水线指标 |
| `GET /api/coordinates` | 最新坐标快照 |
| `GET /api/coordinates/stream` | SSE 坐标流 |
| `GET /api/detections/stream` | 含 Tag 角点和位姿的 SSE 检测流 |
| `GET /api/control` | 位置闭环和飞控状态 |
| `GET /api/arm` | 机械臂追踪、工作空间和串口状态 |
| `GET /api/arm/calibration` | 标定服务状态 |
| `GET /video_feed` | MJPEG 预览 |

坐标约定见 [机腹标签与 FRD 姿态](apriltag-cpp/deploy/aircraft-frd.md)。闭环状态和配置字段见 [位置闭环说明](apriltag-cpp/deploy/landing-control.md)。本机标定和旧版启动方法见 [Python Web 服务与棋盘格标定](deploy/python-web.md)。
