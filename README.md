# AprilTag 板卡定位与位置闭环

板卡主程序位于 [apriltag-cpp/](apriltag-cpp/)。它通过 USB V4L2 相机识别 `tag36h11`，计算毫米位姿，并通过 Web UI、HTTP 和 SSE 输出坐标。Web UI 提供视频预览、相机设置、性能测试、系统日志、SO-ARM101 机械臂追踪和标定工作台。

## 2026-12-30 板卡 192.168.1.221

[当前工程](apriltag-cpp/) 包含机械臂 J6 夹爪控制、抓取事件记录和演示页面。[板卡快照](calibration/board-1.221/) 保存了主配置、夹爪参数、标定工作台、运行查表、回收与取机轨迹以及三个 systemd 单元。取机轨迹新增「插槽1放入靠近」示教点。请查阅[快照校验与恢复说明](calibration/README.md)。

## 2026-12-28 板卡 192.168.1.242

[板卡归档](calibration/board-1.242/) 保存了运行配置、相机和机械臂标定、运行表、两套轨迹及 systemd 单元。当前目标为 Tag 0，黑框边长 40 mm。板卡界面为 [192.168.1.242:5001](http://192.168.1.242:5001/)。[回收](apriltag-cpp/RECOVERY.md)和[子机释放](apriltag-cpp/LAUNCH.md)分别保存「抓取到槽1」和「槽位1取机」。恢复路径和校验方法见[归档说明](calibration/README.md)。

本次构建使用板端 CMake 配置，仅保留相机到停机坪的坐标转换，未编入 PX4 飞控闭环。仓库保留了历史版本的飞控源码、测试和文档。旧文档中的板卡地址和飞控接口适用于对应历史版本。

## 2026-12-24 板卡同步

板端源码来自 `/opt/apriltag-cpp`。[板卡归档](calibration/board-32.100/) 包含实际使用的两个 systemd 单元、config.json、arm-settings.json 和 arm-recovery.json。运行表、相机内参和标定状态与 12 月 17 日归档一致。

目标为 Tag 0，高度范围 270–600 mm。自动抓取已配置，抓取后采用半自动模式，保存了 5 个示教点和「抓取到槽1」轨迹。恢复前请停止服务，备份原配置，核对设备、标定实例和运动范围。config.json、arm-runtime.json 和 arm-recovery.json 在板端位于同一目录。保留 arm_only_control=true，飞控串口配置仍在文件中。服务单元使用 build-orangepi 目录，安装前核对可执行文件路径。

## 2026-12-17 板卡版本

当时的 [Orange Pi Web UI](http://192.168.32.100:5001/) 使用 `apriltag-cpp.service`，工作目录为 `/opt/apriltag-cpp`，可执行文件为 `build-orangepi/apriltag-cpp`。标准安装脚本构建到 `build/apriltag-cpp`。机械臂标定服务 `aptag-arm-calibration.service` 按需启动。

- [机械臂跟踪和抓取](apriltag-cpp/README.md#运行总览中的追踪) 支持跟踪偏移、低高度回原点、越界等待、手动或速度达标自动抓取，以及开爪回原点。抓取后锁定精确点，在「抓取后行为」中设置停留时间和返回姿态。
- [底座单侧扩展](apriltag-cpp/README.md#底座单侧扩展) 另存新实例，保留历史样本，只补采新增 Yaw 切片。
- [32.100 标定归档](calibration/README.md) 包含 1280×1024 相机内参、机械臂标定工作台数据、跟踪设置和运行反向表。请先核对设备和安装条件，再恢复对应快照。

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
| `POST /api/arm/recovery` | 回收与子机释放控制 |
| `GET /api/arm` | 机械臂追踪、工作空间和串口状态 |
| `GET /api/arm/calibration` | 标定服务状态 |
| `GET /video_feed` | MJPEG 预览 |

### 视觉参考系对齐

工作台的「关节原点」按 ID 1–6 输入整数 ticks。保存仅更新本实例的回零目标，点击「强制回原点」并确认才会运动。保存后，采集动捕原点和水平参考、平面与补采、Yaw 切片、视觉对齐共用 ID 5、6 的保存值。位置不符时须先调回目标。ID 1–4 的回零目标不会改写原有标定几何和扫描网格。尚未保存自定义原点时，可继续使用下述手动模式。

整轮夹紧标定时，在六轴关节调好腕旋转和夹爪，勾选静态平面的“保持当前腕旋转和夹爪开度”。页面同时勾选二维补采、yaw 和视觉选项。手动模式下，回原点只移动 ID 1–4。平面、yaw 和视觉采样各自记录开始时的 ID 5、6 回读，续采时检查是否一致。重新打开页面后请核对各项勾选状态。若改变了刚体安装位置，请在相同末端姿态下重采原点及水平参考。

主页“跟踪距离、自动抓取与工作流”保存飞机追踪偏移，标定工作台“飞机 Tag 实时追踪”独立设置当次参数。以机械臂 Tag 为起点，沿扇形中心到 Tag 的三维射线外伸 `extension_mm`，绕竖直轴从上往下看逆时针转 `extension_deg` 度，再向上平移 `extension_z_mm` 得到飞机位置。右转和下降填负数。运行时按相反顺序反算。默认外伸约 125.843 mm，角度和高度均为零。三项均为零时直接对齐 Tag。

标定工作台运行时，`GET /arm-calibration/api/vision/live` 返回当前目标的 `corners_px`（四组全图像素坐标 `[x, y]`）、`resolution`（宽、高）、`edge` 和 `edge_margin_px`。未完成对齐时也能查看角点。任一角点到最外侧像素行或列的距离 ≤ 10 px 时，保留角点供诊断，返回空位姿并重置采样窗口。原始相机检测流保留全部检测。标定状态 `GET /arm-calibration/api/vision` 显示最近有效配对的角点和因贴边跳过的位置数 `edge_skipped`。

每个位置最多等待视觉 3 秒，至少 5 个连续有效帧覆盖 200 毫秒且各点距中位数不超过 2 mm。实时动捕在视觉采样前后分别检查 8 帧、5 帧，每次最多等 15 秒。旧版未完成的配对没有角点，需要重新标定。

动捕设备或底座移动后，回到采样时的六轴原点，停稳后重新采集动捕原点。工作台通过原点位姿补偿平移与旋转，保留原有行程、水平参考与历史采样。若相机与底座相对位置发生变化，需重新进行视觉对齐。

坐标约定见 [机腹标签与 FRD 姿态](apriltag-cpp/deploy/aircraft-frd.md)。闭环状态和配置字段见 [位置闭环说明](apriltag-cpp/deploy/landing-control.md)。本机标定和旧版启动方法见 [Python Web 服务与棋盘格标定](deploy/python-web.md)。
