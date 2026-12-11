# Python Web 服务与棋盘格标定

坐标输出和网页显示现已统一为**毫米（mm）**，显示3位小数，例如 `40.123 mm`。
API协议版本2的 `pose.x/y/z` 及 `T_camera_tag` 平移列均为毫米，距离使用 `distance_mm`；SI值保留在明确命名的 `_m` 字段中。
显示小数位不等于实际测量精度。协议和兼容说明见 [毫米坐标输出](millimetres.md)。

## 低延迟坐标模式

已增加动态 ROI、直接灰度采集、驱动时间戳和坐标逐帧 SSE 推送。网页默认关闭视频，坐标表改为事件驱动更新。
运行 `python coordinates_client.py`，或连接 Python 服务的 `/api/coordinates/stream` 获取每帧坐标。
驱动到坐标指标与旧“解码后帧龄”是不同测量边界，不能直接比较数值大小。详见 [低延迟接口和时间戳说明](low-latency.md)。

## 网页性能测试

网页“性能测试”区域可选择 1～120 秒（默认 30 秒），点击“开始性能测试”后自动结束，也可手动提前结束。
直接在服务端采集、检测、预览线程逐帧记录，不依赖网页轮询频率。表格显示每个环节的样本数、最小值、最大值、平均值、P50、P90、P95、P99 和总体标准差，时间单位为 ms。
采集读取、检测等待、灰度、AprilTag 检测、位姿、检测总耗时、绘制、JPEG 编码及两路帧龄分别统计。
P99 按 `(N-1)*0.99` 位置做线性插值；少量样本的尾延迟估计参考性有限。

测试期间会锁定配置，摄像头停止或异常会提前结束测试并标记原因。无人观看视频时，没有绘制和编码样本，显示“—”。
每条流水线按实际完成的帧独立采样，样本数不同，异步耗时不能直接相加。测试开始前已在执行的阶段不计入；达到截止时间后不再接收样本。
JSON 报告包含配置、统计和每帧耗时；CSV 提供汇总统计，可用 Excel 打开。只在服务内存保留最近一次测试，重新测试或服务重启前请下载，不保存摄像头图像。

接口：`POST /api/performance/start`（`{"duration_s":30}`）、`POST /api/performance/stop`、`GET /api/performance`、`GET /api/performance/report.json`、`GET /api/performance/report.csv`。

## ARM64 板卡部署

已适配 Ubuntu 22.04 / Python 3.10，使用 V4L2 读取 USB 摄像头。
旧版板卡工程目录为 `/opt/apriltag-web`，服务启用后使用 HTTP 端口 5000。
`apriltag-web.service` 提供后台运行和开机启动，配置保存在板卡的 `settings.json`。
当前板卡使用摄像头 0、640×360、MJPEG 30 FPS，保留原工程 0.2 m Tag 边长；请按实际标签修改。
2026-11-17 实测：驱动实际返回 25 FPS，在线处理约 25 FPS，网页和视频流可通过局域网访问；
优化版 15 项测试通过，包含真实 AprilTag 检测器、ROI 坐标与位姿一致性、目标丢失回退、周期发现新标签及慢编码丢帧验证。实际画面暂未检测到标签。

板卡安装 Python venv 组件后，将源码及 `deploy/` 上传到上述目录，执行：

```sh
sh deploy/install.sh
systemctl status apriltag-web
journalctl -u apriltag-web -n 50 --no-pager
systemctl restart apriltag-web
```

板卡使用 `requirements-board.txt`，复用板卡已有 OpenCV 4.11.0 和 NumPy 1.26.4，
其余依赖安装到 `.venv`；ARM64 的 pupil-apriltags 可能需要从源码编译，需 gcc、g++、cmake。
电脑仍使用原 `requirements.txt`。
`APRTAG_HOST` 和 `APRTAG_PORT` 控制监听地址，默认 `127.0.0.1:5000`，板卡服务设置为 `0.0.0.0:5000`。
`board_remote.py` 是本机 SSH 上传、下载和执行辅助工具。可通过 `--host` 或 `BOARD_HOST` 指定板卡地址，密码通过 `BOARD_PASSWORD` 或 `--password` 提供。

本机 Python Web UI 使用 OpenCV 采集 USB 摄像头，pupil-apriltags（AprilTag 3）检测 **tag36h11**，OpenCV IPPE 求解相对相机的三维位姿。

## 启动

首次使用时，在仓库根目录创建虚拟环境并安装依赖：

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

双击 `start.bat`，或在仓库根目录运行：

```powershell
.\.venv\Scripts\python.exe app.py
```

打开 http://127.0.0.1:5000 。服务启动会连接编号 0 的摄像头；可在界面修改编号、分辨率、帧率，保存后重新连接。服务只监听本机。终端按 Ctrl+C 退出；界面“停止”释放摄像头。多摄像头环境中编号 0 可能是内置摄像头，请选择 USB 设备对应编号。

## 得到有意义的空间坐标

1. 选择 tag36h11，填写真实黑色外框边长（毫米，不含外围白边）；默认 50 mm 仅为示例。
2. 输入相机 fx、fy、cx、cy 和畸变参数，勾选“使用已标定内参”；内参对应表单中的采集分辨率。可导入 `calibration.json`，然后保存。
3. 未标定时以图像宽度作为近似焦距，界面明确显示“估算”，不能作为精确测量结果。勾选标定只是使用输入值，并不会自动标定。

坐标是 **Tag 中心在相机光心坐标系中的位置**：X 向画面右、Y 向下、Z 沿光轴向前，输出单位毫米。距离是欧氏距离。输出的 `T_camera_tag` 满足 `p_camera = R * p_tag + t`，两端点坐标均使用毫米；不是全局世界坐标，也不是相机在 Tag 坐标系中的位置。若需反向变换：`R_inv = R.T`，`t_inv = -R.T @ t`。

彩色坐标轴：红 X、绿 Y、蓝 Z。平面位姿可能存在双解，尤其正对相机、距离较远时；当前选择正深度且重投影误差较低的解。低重投影误差本身不保证真实尺度或准确标定。

## 速度调节

默认使用 2× 检测降采样、4 个检测线程、JPEG 质量 80；界面可以调整。降采样发生在 AprilTag 内部，角点仍在原图细化，位姿使用原分辨率相机模型。远处或很小的 Tag 漏检时使用“精细 · 原图”；线程数并非越多越快。JPEG 质量只影响网页画面，不影响检测输入。

采集线程持续读取摄像头，检测线程只获取最新帧，处理较慢时丢弃积压帧以降低延迟。检测与网页绘制、编码使用不同线程；预览只保留最新待处理帧，不积压任务，无人观看视频时不绘制或编码。预览默认 15 FPS，可单独调整到 30 FPS，检测仍按采集与目标帧率运行。MJPEG 用条件通知推送新帧。

默认启用 ROI 局部搜索：先全图识别，随后搜索已知标签周围的扩展区域；标签丢失或接近裁剪边界时在同一帧立即恢复全图搜索。默认每 10 帧强制扫描全图，发现局部区域外的新标签；25 FPS 下新标签最迟约 0.4 秒后进入下一次全图检测，实际还受采集与处理延迟影响。多标签区域过大时直接使用全图。可取消“局部搜索加速”，或把全图扫描间隔设为 1，恢复逐帧全图检测。ROI 角点还原到原图坐标后求位姿，继续使用原图内参与畸变参数。

状态接口增加 `gray_ms`（灰度与相机模型准备）、`detector_ms`（AprilTag 检测，包含回退）、`pose_ms`（位姿与结果整理）、`draw_ms`（复制与叠加）、`scan_mode`（full/roi/fallback）、`roi_area_ratio`（本帧成功搜索范围比例）。`detect_ms` / `processing_ms` 是检测线程总处理耗时，不再包含绘制与编码。`fps` 表示检测帧率；`preview_fps` 为实际编码输出帧率。`timestamp` / `frame_age_ms` 对应检测结果；`preview_timestamp` / `preview_frame_age_ms` 对应画面，两条异步流水线的耗时不能直接相加。帧率按最近最多 30 帧的时间窗口计算，帧龄不包含驱动内部缓存和浏览器渲染时间。

使用 `python profile_optimization.py --output benchmark-roi-comparison.json`，在同一摄像头 JPEG 背景上叠加合成标签，对比全图和 ROI 的耗时、检出数量与位姿差异；图像只保留在内存中。它不是实际距离精度或真实场景召回率测试。`python verify_live.py` 验证无人观看、观看视频和断开连接时的在线状态。

保持原摄像头编号、Tag 尺寸和标定设置；旧配置自动补全性能参数。实际帧率还受设备、曝光时间、USB 带宽与场景复杂度影响。可运行 `python benchmark.py` 测量在线帧率，并在内存中对同一张摄像头画面比较检测参数（不保存图像）；检测器对比使用的是网页 JPEG 解码画面，仅作参数速度参考。

默认摄像头采集格式为 MJPEG（驱动 FourCC 为 `MJPG`）。先设置分辨率和帧率，最后设置 FourCC，避免 DirectShow 重新协商时回退到 YUY2。主程序检查驱动实际返回的格式，切换失败时明确报错；界面显示实际输入格式和驱动帧率，处理帧率单独显示。网页本身的 MJPEG 视频流与 USB 输入格式是两个独立环节。

`python probe_camera.py` 可临时独占当前摄像头，对比默认与 MJPEG 的实际采集速度，结束后恢复采集服务。当前 USB Camera 驱动最高提供 30 FPS 的 MJPEG 模式；640×360 实测约 29.3 FPS。此前 1280×720 下约 12.5 FPS 是 YUY2 采集结果，并非硬件最高帧率。实际速度随曝光、场景、USB 带宽和系统负载变化。使用已标定参数时，更改分辨率须同步换用对应内参。

## 棋盘格标定

先在 Web UI 停止摄像头。准备 9×6 **内角点**棋盘格（10×7 格），测量方格边长，例如 25 mm：

```powershell
.\.venv\Scripts\python.exe calibrate.py --camera 0 --cols 9 --rows 6 --square 0.025 --width 1280 --height 720
```

按空格取样，改变棋盘角度、远近和画面位置，覆盖中心与边缘，至少拍 15 张。按 S 标定并在仓库根目录保存 `calibration.json`，按 Esc 退出。检查输出 RMS 后将结果导入界面。如果摄像头的裁剪、视场或对焦发生变化，应重新标定。有效的标定结果可按设备或会话归档到 [calibration/](../calibration/README.md)。

## 接口与验证

- `GET /api/status`：最新检测、XYZ、距离、旋转矩阵、4×4 变换、重投影误差、更新时间。
- `GET /video_feed`：叠加检测结果的 MJPEG 视频。
- `POST /api/camera/start`、`POST /api/camera/stop`：控制采集。
- `POST /api/config`：完整配置对象（字段见状态接口的 `config`）。保存到本机 `settings.json`。
- 多个网页共享同一个摄像头采集线程；关闭网页不会自动停止采集。

```powershell
.\.venv\Scripts\python.exe -m unittest -v test_app.py test_optimization.py test_performance.py test_latency.py
.\.venv\Scripts\python.exe -m pip check
```

环境重建（需可用的 Python 3.12 x64）：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

无法打开设备时检查 Windows“隐私和安全性 → 摄像头 → 允许桌面应用访问摄像头”、USB 连接和设备编号，并退出占用摄像头的软件。后端优先使用 DirectShow，打开失败时尝试 Media Foundation。

参考：[AprilTag 官方坐标与尺寸说明](https://github.com/AprilRobotics/apriltag)、[pupil-apriltags](https://github.com/pupil-labs/apriltags)。
