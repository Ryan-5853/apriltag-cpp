# AprilTag C++ 独立工程

Linux / C++17；运行时无需 Python、原工程或虚拟环境。支持 USB V4L2 相机、tag36h11、带畸变的 IPPE_SQUARE 位姿、毫米坐标、SSE 坐标输出、可选 MJPEG 预览、性能测试及 CSV/JSON 报告。

新增固定地面相机的停机坪定位、可配置重心偏移、板端位置/速度 PID、板载串口 MAVLink 2 姿态与总推力输出与完整 WebUI 参数。默认目标重心在坪中心上方 300 mm，串口与控制默认关闭；详见 [停机坪控制与 PX4 接入](deploy/landing-control.md)。

当前机腹标签场景采用相机仰视、画面上为北的视觉 NED / 机体 FRD 姿态：预览单独绘制黄色机头箭头与实测 Roll/Pitch/Yaw，机头为 Tag 红绿正轴夹角平分线反向。相机位置表使用飞机 FRD，正常下方相机的 D 为正。安装关系、符号、API 和测量限制见 [机腹标签与仰视 FRD 姿态](deploy/aircraft-frd.md)。旧版水平目标板坐标及曝光对照保留在 [历史相机位置与采集延迟诊断](deploy/camera-position-and-capture.md)，其印刷面朝上的假设不用于当前机腹安装。

新 USB 3.0 摄像头默认使用 640×480、YUYV（配置值 `YUY2`）、400 FPS、手动曝光 1 ms，关闭自动曝光动态帧率；网页预览保持 15 FPS。前后端支持 1～400 FPS。使用 8 个 V4L2 缓冲并排空旧帧，处理结果始终优先最新图像。新相机尚未标定，默认关闭“使用已标定内参”；占位内参仅用于估算，重新标定后再导入。

相机中心 300 mm 的保守 Offboard 初值、0.30 悬停推力、无磁力计视觉航向桥接与只构造帧的工具，见 [相机中心控制](deploy/camera-center-offboard.md)。

## 板卡安装与启动

面向当前 8 核 Cortex-A55 板卡。将本目录单独复制到板卡，执行：

```sh
sudo sh scripts/install.sh /opt/apriltag-web/settings.json
# 上面的路径仅用于一次性迁移旧内参与相机设置；新机器可省略参数。
sudo systemctl disable --now apriltag-web
sudo systemctl start apriltag-cpp
sudo systemctl status apriltag-cpp --no-pager
```

WebUI：`http://板卡IP:5001`。配置文件为 `/opt/apriltag-cpp/config.json`，示例配置默认未标定、Tag 黑框边长 50 mm；迁移时保留实际标定与边长，检测工作线程调整为 3。API 坐标为 mm，网页保留三位小数，显示分辨率不等于测量精度。

WebUI 的「系统日志」复用当前页面收到的坐标流、系统状态、控制、运行诊断和性能数据，同时记录操作与连接错误。点击「开始记录」后保持页面打开，点击「停止并保存」会触发浏览器下载 JSONL。每行包含客户端接收时间和数据来源。板卡无需新增采样、网络请求或日志写盘。

```sh
systemctl restart apriltag-cpp
systemctl stop apriltag-cpp
journalctl -u apriltag-cpp -f
sh /opt/apriltag-cpp/scripts/rollback.sh  # 返回原 Python 服务
```

## 手动编译

```sh
sudo apt-get install build-essential cmake pkg-config libopencv-dev libapriltag-dev libcpp-httplib-dev nlohmann-json3-dev
sh scripts/build.sh
cp config.example.json config.json
./build/apriltag-cpp --config config.json --web-root web --runtime /tmp/apriltag-cpp --port 5001
```

默认绑核适用于 8 核板卡。其他机器需修改 CPU 列表或设置 `"bind_cores": false`。迁移命令拒绝覆盖现有配置：

```sh
./build/apriltag-cpp --import-config /path/to/settings.json --output config.json
```

## 独立实时预览

视频预览直接订阅最新采集帧，不依赖是否找到目标或坐标是否通过发布截止检查。无目标、全部检测超时或暂时没有合格坐标时，预览继续更新。新鲜检测结果仅在它对应的原始图像上绘制标记，过期结果不会叠到新图像上，预览帧号不会倒退。坐标的顺序发布与超时丢弃规则保持不变。

预览标注使用独立的 `preview_overlay_timeout_ms`（默认 100 ms，可在 WebUI 设置 10～1000 ms），从驱动时间戳到预览选帧计时；坐标继续使用独立的 `detection_timeout_ms`（当前 30 ms）。预览接收已完成的检测结果，包括坐标发布已超时的结果；并行路中的迟到旧帧不会覆盖更新的预览结果。窗口放宽不允许把旧框贴到新图像上，也不允许预览帧号倒退。

状态中的 `preview_detection_age_ms` 是选帧时的标注帧龄，`preview_tag_count` 为对应检测的目标数；两者为空表示等待结果，不等于检测未找到目标。只有完成检测且目标数为 0 时，界面才显示本帧未检出。视频编码、传输和浏览器显示还有后续耗时。

`preview_frame_id`、`preview_frames`、`preview_overlay_frames` 状态字段记录最近预览帧、预览总数和带检测标注的预览数；无目标时状态仍更新这些字段。预览仍需勾选开启，无观看者时停止预览绘制和编码。

## 多帧并行、顺序发布与截止时间

`detection_workers` 为并行检测路数（1～4，默认 2），每路有独立 AprilTag 检测器和 ROI 历史。`detector_threads` 为每路的内部线程上限，实际线程数按检测 CPU 分组限制，防止多路各自创建完整线程池造成争抢。默认 CPU 组为 [3,4]、[5,6]，每路最多 2 个内部线程。

采集帧轮流交给空闲检测路；所有路忙时只保留最新一个待处理帧。按派发帧号注册最多 `2 × detection_workers` 个在途/已完成任务；完成顺序可以不同，坐标按注册顺序发布，允许跳过未派发或已过期的帧，不允许倒序或重复。

`detection_timeout_ms` 是驱动单调时间戳到坐标发布的截止时间（默认 30 ms，WebUI 可调）。驱动时间戳无效时改用取帧单调时间。超时的前帧不再阻塞后帧；迟到结果不重新进入输出。序列化前预留 3 ms 发布预算，序列化后再次检查截止。超时不强行打断正在执行的原生检测调用，其结果会被丢弃；下一任务继续使用该路自身的跟踪历史。采集规格、标定和原图角点精度保持原配置。

`detection_pipeline` 状态包含输入数、派发数、等待帧覆盖、待处理过期、任务过期、迟到结果、发布前丢弃、已发布数、帧池不足及实际发布越限计数。超过截止的结果不计入输出延迟统计，因此评估必须同时查看丢弃数和输出帧率。30 ms 是软件截止检查，不是操作系统硬实时保证；`publication_deadline_overruns` 记录检查后实际完成发布仍超过截止的情况。

增加 `detection_queue_ms`（解码完成到开始检测）和 `result_order_wait_ms`（检测完成到开始发布）逐帧指标。检测统计支持多路并发写入，原始行可能按完成顺序排列，分析时应按帧 ID 对齐。帧和结果采用租用式固定对象池，最后一个使用者释放后归还，空闲结果不会继续占用图像。

## 并行与延迟

| 板上任务 | CPU | 工作 |
| --- | --- | --- |
| WebUI 和发布 | 0 | HTTP、SSE、坐标序列化、预览绘制与 JPEG 编码 |
| 后台全图发现 | 1、6 | 两个线程协作搜索同一张最新图像 |
| 采集和解码 | 2 | V4L2 取帧、JPU 解码和灰度输出 |
| 前台检测 | 3、4、5 | 一路检测，三个线程协作处理同一帧 ROI |
| 控制线程 | 7 | MAVLink 收发及位置环计算，由 `control_cpu` 配置 |

MJPEG 默认优先使用 X5 JPU，通过动态加载 `libspcdev.so` 复用解码通道，逐帧提交并取得 NV12 输出后，仅复制亮度平面到原分辨率灰度图。无额外压缩帧队列，不缩放图像。库不可用、通道初始化失败或宽高不能按 16 像素对齐时，启动时回退 OpenCV，并在 `/api/status` 的 `decode_backend`、`decode_fallback_reason` 中说明；运行中硬解码错误会明确停止采集。JPEG 输入头的尺寸在提交前校验，停止采集时释放通道。JPU 与 OpenCV 的整数舍入可能有差异，测试同时验证灰度图、交替帧顺序和标签位姿。

`APTAG_JPEG_BACKEND=opencv` 可在启动进程时强制使用旧软件解码，`APTAG_JPEG_BACKEND=x5` 强制板载解码并在不可用时报错，默认值为 `auto`。无需修改摄像头和标定配置。不依赖 X5 SDK 头文件或链接库构建，其他 Linux 平台保留软件路径。

MJPEG 采集线程仍使用配置的采集核心和 SCHED_OTHER，避免软件回退时耗尽实时预算；YUYV 采集及检测、坐标发布保留原有实时优先级。内核实时保护、时间戳和各阶段统计边界保持不变。

`discovery_worker_cpus` 指定后台同帧并行所用的 CPU 列表。留空时沿用 `discovery_cpu` 单核，使用列表时需包含协调线程所在的 `discovery_cpu`。

启用后台发现并启用 ROI 时，后台持续执行全图搜索，每次处理最新捕获的图像。前台平时跟踪 ROI，重获时以后台候选位置为起点，在当前帧重新检测并计算位姿。无有效候选或验证失败时，本帧返回空检测；全图搜索留给后台。关闭后台发现时，前台使用 `roi_full_scan_interval` 周期扫描，并在局部搜索失败时同步回退。

帧和检测结果使用固定对象池。处理跟不上时，待处理的旧帧会被更近的帧替换。后台全图线程使用普通调度，避免持续满载耗尽实时线程配额。

systemd 启动时保存 cpufreq 原值，将各 policy 的最小/最大请求频率设为硬件最大值，退出时恢复。默认 `SCHED_OTHER`，可以通过配置 `realtime_scheduling` 开启有限优先级的 SCHED_FIFO（需要权限）。CPU affinity 不等于独占核心；系统任务、中断、USB、相机曝光与热降频仍会产生抖动。此工程没有修改启动参数、IRQ 亲和性或关闭温控，因此不保证硬实时。

板卡开启 `realtime_scheduling` 时，YUYV 采集用 FIFO 20，前台检测用 FIFO 15，发布用 FIFO 12。MJPEG 采集、后台全图、MAVLink 控制线程和 WebUI 使用普通调度，预览额外设置 nice=10。启用单帧内部并行的配置可使用 FIFO 14 的 AprilTag worker。服务使用已有 `LimitRTPRIO=25`，未关闭内核 RT 带宽限制。实时线程就绪时可抢占普通线程，详见 [Linux 调度手册](https://man7.org/linux/man-pages/man7/sched.7.html)；这不等于消除中断、缺页或所有阻塞。其他机器上的示例配置仍默认关闭实时调度，需按权限和实际负载验证后开启。Web 进程的 CPU 列表在进程启动时应用，修改 `web_cpus` 后应重启服务；引擎内各线程在摄像头重连时应用。

关闭锁频：`systemctl edit apriltag-cpp` 加入 `[Service]` 与 `Environment=APTAG_LOCK_FREQUENCY=0`，再重启服务。

## API 与测试

* `GET /api/coordinates`：最新坐标，毫米；保留显式 `_m` 别名便于兼容。
* `GET /api/coordinates/stream`：SSE，事件名 `coordinates`，最多 4 个连接。
* `GET /api/status`：完整角点、变换矩阵、配置和逐帧耗时。
* `GET /api/runtime`：真实进程/线程、允许 CPU 列表与 cpufreq 状态。
* `POST /api/config`：部分更新配置，校验后重连相机；失败恢复旧配置。
* `POST /api/camera/start`、`POST /api/camera/stop`。
* `GET /video_feed`：MJPEG，最多 2 个连接。
* `POST /api/performance/start`，body `{"duration_s":30}`；`POST /api/performance/stop`。
* `GET /api/performance`：活动测试仅返回进度，结束后返回缓存统计。
* `GET /api/performance/report.json`、`report.csv`：结束后下载最近一次报告。

每环节独立采样，固定容量 8192 帧/流，测试 1～120 秒，记录溢出数。统计含 min/max/mean/stddev/P50/P90/P95/P99/P99.9；分位数采用 `(N-1)*p` 线性插值。JSON 包含原始逐帧样本及帧号，用于关联采集、检测与发布。新测试或服务重启覆盖上次报告；需及时下载。

新增 `discovery` 采样流和 `discovery_ms`，单独显示后台全图搜索的真实耗时；该工作仍存在，但不要求当前帧坐标等待其完成。JSON 的 `statistics_by_scan` 分别给出前台 full/roi/fallback 搜索、处理和端到端指标的分位数，便于判断尖峰来自哪种模式。后台结果不包含用于输出的位姿；后台与前台帧数不同，耗时不能相加。

重点指标：`driver_to_output_ms`（驱动时间戳到共享内存发布完成，包含输出排队及序列化），`driver_to_coordinates_ms`（到位姿就绪），`frame_age_ms`（灰度解码完成到位姿就绪）。其中驱动指标仅在 V4L2 标记单调时钟时有效，需同时看 `driver_timestamp_source`：若为 end_of_frame，不包含此前曝光/传感器读出；所有指标均不含网络和客户端处理。坐标 JSON 中的 `driver_to_output_ms` 标记序列化前发布时间，报告值测到共享内存发布完成，后者更完整。

预览和统计不参与检测进程的关键路径，但仍共享内存带宽与系统资源。性能应在相同分辨率、曝光、Tag 场景、预热和预览状态下比较；短测的 P99.9 可靠性有限，温度和调度尖峰应做长测验证。

SSE 使用精确的 `text/event-stream` MIME，不附加 charset，避免板卡 cpp-httplib 0.10.x 将其误判为可压缩文本，造成 gzip/Brotli 缓冲；同时开启 TCP_NODELAY。服务运行时可执行 `./build/aptag-http-tests 127.0.0.1 5001`，以浏览器的 gzip/br 请求头验证首事件和持续推送。原生算法与采样测试由 `ctest --test-dir build --output-on-failure` 执行。

## 工程结构

`src/capture.cpp` 采集；`src/vision.cpp` 搜索与位姿；`src/engine.cpp` 流水线；`src/ipc.cpp` 共享内存/采样；`src/web.cpp` HTTP/统计；`web/` 页面；`tests/` 原生回归；`deploy/` 服务；`scripts/` 独立构建、安装、锁频与回退。
