# 相机与机械臂标定归档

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
