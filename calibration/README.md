# 相机与机械臂标定归档

## 2026-12-30 板卡 192.168.1.221

[board-1.221/](board-1.221/) 保存了本次采集的文件。使用本次提交的 [apriltag-cpp/](../apriltag-cpp/) 源码和网页。在仓库根目录执行以下命令，核对工程和快照。

```sh
sha256sum -c calibration/board-1.221/SHA256SUMS
```

| 快照文件 | 板端位置或用途 |
| --- | --- |
| `config.json`、`arm-runtime.json`、`arm-gripper.json` | 位于 `/opt/apriltag-cpp/`，分别保存运行配置、反向查表和夹爪参数 |
| `arm-recovery.json`、`arm-launch.json` | 同目录的回收及取机轨迹。各有 9 步，分别保存 5 和 6 个示教点 |
| `arm-state/` | 对应 `/var/lib/aptag-arm-calibration/`，包括动捕设置、各项标定与隐藏目录 `.workflows/`。空实例目录由 `.gitkeep` 占位 |
| `camera.json`、`arm-settings.json` | 从主配置提取的相机内参与机械臂参数，供单独核对 |
| 三个 `.service` 文件 | 对应 `/etc/systemd/system/` 下的主程序、标定工作台和 CPU 性能服务 |

快照不含可执行文件。恢复前停止相关服务并备份原文件，按服务路径将程序编译到 `/opt/apriltag-cpp/build-orangepi/apriltag-cpp`，准备标定 Python 环境。使用配套的配置、标定和轨迹，保留状态目录的权限及属主。启用自动抓取前核对机械臂、相机安装位置、串口和运动净空。工程文本沿用仓库的 LF 换行，快照中的板端文件保留原始字节。现场日志、旧备份、缓存、虚拟环境和中间编译产物未归档。

## 2026-12-28 板卡 192.168.1.242

[board-1.242/](board-1.242/) 对应板端 `/opt/apriltag-cpp` 和本次提交的 [C++ 工程](../apriltag-cpp/)。相机为 1280×1024，Tag 0 黑框边长 40 mm，检测超时 500 ms。工作台保存了 125 个静态点、3196 个自动采样点、52 个补点和 25 个 Yaw 样本。

| 归档内容 | 恢复位置或用途 |
| --- | --- |
| [config.json](board-1.242/config.json)、[arm-runtime.json](board-1.242/arm-runtime.json) | 主配置和运行查表数据，放入 `/opt/apriltag-cpp/` |
| [arm-recovery.json](board-1.242/arm-recovery.json)、[arm-launch.json](board-1.242/arm-launch.json) | 与主配置放在同一目录。回收「抓取到槽1」和释放「槽位1取机」各 9 步，共用 5 个示教点。两份文件均保留自己的点位和带载补偿 |
| [arm-state/](board-1.242/arm-state/) | 完整标定状态、动捕设置和隐藏的 `.workflows/`，恢复到 `/var/lib/aptag-arm-calibration/`，保留状态目录的属主和权限 |
| [camera.json](board-1.242/camera.json)、[arm-settings.json](board-1.242/arm-settings.json) | 从主配置提取的相机标定和机械臂参数，供单独导入或对照 |
| 三个 `.service` 文件 | 主程序、标定服务及 CPU 性能设置的现场副本。主程序使用 `build-orangepi/apriltag-cpp`，标准脚本输出到 `build/apriltag-cpp` |

恢复前先备份目标板数据并停止标定和主服务。将同一快照的主配置、运行表、两份轨迹及工作台数据配套恢复。自动抓取已配置，启用前核对机械臂、串口、相机安装和各段净空。释放库的固定收回点为「停机坪上方水平」。

在这次提交的仓库根目录执行 `sha256sum -c calibration/board-1.242/SHA256SUMS`，可核对本次板端源码和归档。源码统一为 LF 并清理了新增的文件末尾空行。运行配置、标定、轨迹和服务单元保留板端原始字节。

## 2026-12-24 板卡同步

板端源码来自 `/opt/apriltag-cpp`。[板卡归档](board-32.100/) 包含实际使用的两个 systemd 单元、config.json、arm-settings.json 和 arm-recovery.json。运行表、相机内参和标定状态与 12 月 17 日归档一致。

目标为 Tag 0，高度范围 270–600 mm。自动抓取已配置，抓取后采用半自动模式，保存了 5 个示教点和「抓取到槽1」轨迹。恢复前请停止服务，备份原配置，核对设备、标定实例和运动范围。config.json、arm-runtime.json 和 arm-recovery.json 在板端位于同一目录。保留 arm_only_control=true，飞控串口配置仍在文件中。服务单元使用 build-orangepi 目录，安装前核对可执行文件路径。

## 32.100 归档文件

| 文件 | 内容 |
| --- | --- |
| [camera.json](board-32.100/camera.json) | 1280×1024 相机内参和畸变系数，主点约为 (619.01, 516.02) px |
| [arm-state/](board-32.100/arm-state/) | 实例目录、关节端点、原点、水平参考、125 个静态点、3196 个自动采样点、5 片共 25 个 Yaw 样本、平面模型和视觉对齐数据 |
| [arm-runtime.json](board-32.100/arm-runtime.json) | 板端运行反向表，底座标定范围为 813–3290 ticks |
| [arm-settings.json](board-32.100/arm-settings.json) | 运行参数快照，包含精确点偏移、跟踪距离、高度下限、速度门限及抓取后行为 |

恢复时使用同一目录的文件。先按下文恢复工作台和运行表，再在跟踪已停止的状态下核对串口、限位与现场安装。可将 `arm-settings.json` 的内容作为 `POST /api/arm/config` 的 JSON 请求体，保留其他系统配置。2026-12-24 快照包含完整运行配置和 [动捕连接设置](board-32.100/arm-state/mocap-settings.json)，未保存 SSH 登录密码。恢复动捕设置时请核对现场地址及刚体名称。

## 历史归档

[board-31.147/](board-31.147/) 保存 2026-12-11 从 Orange Pi 192.168.31.147 读取的标定数据。[chessboard/](chessboard/) 保存 Windows 棋盘格 GUI 导出的 JSON、OpenCV YAML 和 TXT 报告，沿用原始会话目录和文件名。GUI 和采样照片存放在独立的本机工作目录。

| 标定文件 | 用途 |
| --- | --- |
| [board-31.147/camera.json](board-31.147/camera.json) | 历史版本的 1280×720 相机内参和五项畸变系数。它与 `chessboard_calibration_20261123_180025.json` 的相机参数一致 |
| [board-31.147/arm-state/](board-31.147/arm-state/) | SO-ARM101 关节端点、静态采样、平面反向表、补点、自动采样、yaw 切片和视觉对齐，以及实例索引 |
| [board-31.147/arm-runtime.json](board-31.147/arm-runtime.json) | 2026-12-11 的机械臂追踪查表数据 |

## 相机内参导入

在 Web UI 的「相机与检测」选择「导入标定文件」，选中对应的 JSON 并保存。按归档版本匹配分辨率。按实际相机确认采集格式和帧率。相机、镜头、分辨率、裁剪或对焦设置变化后，使用对应内参或重新标定。新标定可用 [棋盘格脚本](../deploy/python-web.md#棋盘格标定) 或 Windows 棋盘格 GUI 导出。

## 机械臂标定恢复

在同一台机械臂或同一安装条件下恢复。恢复前先备份板端数据，再停止机械臂标定服务和主服务。将 `arm-state/` 中的内容（含隐藏目录 `.workflows/`）按原目录结构恢复到 `/var/lib/aptag-arm-calibration/`，沿用该 systemd 状态目录的属主和权限。如果通过工作台维护标定，可在恢复后打开标定工作台并导出工作流。

恢复运行查表数据时，将 `arm-runtime.json` 放在主服务的 `config.json` 同目录，31.147 上为 `/opt/apriltag-cpp/`。确认串口、舵机 ID、限位和安装坐标系后再启用追踪。若重新导入了工作流，服务会重新生成这份查表数据。恢复工作台后，在「动捕设置」填写现场 SSE 地址和刚体名称。现有视觉标定使用标识 `camera-optical@192.168.1.242:5001`，板卡上的检测数据经本机 `/api/detections/stream` 读取。

后续标定将可复用的内参、报告和机械臂状态归档到本目录，并在对应板卡或会话目录中注明设备、分辨率和采集日期。构建文件和临时报告由各环境维护。
