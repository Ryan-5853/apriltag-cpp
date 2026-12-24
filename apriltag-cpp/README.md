# AprilTag C++ 独立工程

Linux / C++17。主服务支持 USB V4L2 相机、tag36h11、带畸变的 IPPE_SQUARE 位姿、毫米坐标、SSE 坐标输出、可选 MJPEG 预览、性能测试及 CSV/JSON 报告。机械臂标定工作台和工作流导入需要 Python，实时查表和串口控制由 C++ 执行。

新增固定地面相机的停机坪定位、可配置重心偏移、板端位置/速度 PID、板载串口 MAVLink 2 姿态与总推力输出与完整 WebUI 参数。默认目标重心在坪中心上方 300 mm，串口与控制默认关闭；详见 [停机坪控制与 PX4 接入](deploy/landing-control.md)。

### 机械臂专用模式

在 `config.json` 顶层设置 `"arm_only_control": true` 后重启服务。此模式不创建 MAVLink 和位置闭环线程，不打开飞控串口，仍输出 Tag 坐标。启用绑核时，机械臂线程在 `control_cpu` 上执行查表和舵机控制。当前板卡使用 CPU 4，保持采集、检测和发布的绑核设置不变。恢复飞控功能时将该项改回默认值 `false` 并重启服务，原 `landing` 参数会重新生效。

查表索引随标定表加载到内存，无需转换已有标定。可在工程目录用以下命令离线验证。分别链接新旧版本的静态库，使用相同的测试源码和标定文件，将两次标准输出保存为不同文件后用 `cmp` 比较。耗时统计输出到标准错误，单位为微秒。双查表测试包含精确点、跟踪点与可达性检查，越界最近点搜索单独计时。网页的 `lookup_ms` 还包括速度和状态判断。

```sh
g++ -O2 -std=c++17 -Iinclude $(pkg-config --cflags opencv4 apriltag) tests/lookup_bench.cpp build-orangepi/libaptag_core.a $(pkg-config --libs opencv4 apriltag) -lpthread -ldl -o lookup-bench
taskset -c 4 ./lookup-bench arm-runtime.json > /tmp/lookup-new.txt
```

### 机腹标签与姿态

当前机腹标签场景采用相机仰视、画面上为北的视觉 NED / 机体 FRD 姿态：预览单独绘制黄色机头箭头与实测 Roll/Pitch/Yaw，机头为 Tag 红绿正轴夹角平分线反向。相机位置表使用飞机 FRD，正常下方相机的 D 为正。安装关系、符号、API 和测量限制见 [机腹标签与仰视 FRD 姿态](deploy/aircraft-frd.md)。旧版水平目标板坐标及曝光对照保留在 [历史相机位置与采集延迟诊断](deploy/camera-position-and-capture.md)，其印刷面朝上的假设不用于当前机腹安装。

示例配置请求 640×480、YUYV（配置值 `YUY2`）、400 FPS 和 1 ms 手动曝光，网页预览上限为 15 FPS。采集线程使用 8 个 V4L2 缓冲并排空旧帧，优先处理最新图像。示例内参用于估算。当前板卡归档使用 1280×1024 相机内参。手动曝光字段为 `exposure_ms`。内参的导入路径和适用条件见 [标定归档](../calibration/README.md)。

相机中心 300 mm 的保守 Offboard 初值、0.30 悬停推力、无磁力计视觉航向桥接与只构造帧的工具，见 [相机中心控制](deploy/camera-center-offboard.md)。

## 板卡安装与启动

默认绑核布局面向 8 核板卡。将本目录单独复制到板卡后，可按下列步骤安装。若已有旧版 Python 服务占用相机，先停止该服务。

```sh
sudo sh scripts/install.sh /opt/apriltag-web/settings.json
# 上面的路径仅用于一次性迁移旧内参与相机设置；新机器可省略参数。
sudo systemctl disable --now apriltag-web
sudo systemctl start apriltag-cpp
sudo systemctl status apriltag-cpp --no-pager
```

打开浏览器访问板卡的 5001 端口。配置文件为 `/opt/apriltag-cpp/config.json`，示例配置默认未标定、Tag 黑框边长 50 mm。迁移会保留实际标定与边长，并将检测工作线程调整为 3。API 坐标以 mm 输出，网页显示三位小数。

WebUI 分为「运行总览」「抓取后行为」「相机与检测」「位置闭环」「诊断与日志」「机械臂标定」六个页签。预览仅在「运行总览」开启时占用视频流。相机与闭环参数分别保存，保存任一组都会启动或重连相机，并停止当前设定值流。

「诊断与日志」中的「系统日志」记录当前页面收到的坐标、控制、运行诊断和性能数据，以及操作和连接错误。点击「开始记录」后可在同一页面切换页签，点击「停止并保存」会下载 JSONL。每行包含客户端接收时间和数据来源。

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

在相机参数的“检测与坐标发布”中可调整 `roi_margin_scale`（ROI 边距倍率，范围 1–4，默认 1）。它放大跟踪框和后台候选框每侧的留白，用于包住快速移动的标签。调大可能增加检测耗时。候选区域达到全图面积的 85% 时会跳过局部搜索，有后台发现时由后台继续全图搜索。

帧和检测结果使用固定对象池。处理跟不上时，待处理的旧帧会被更近的帧替换。后台全图线程使用普通调度，避免持续满载耗尽实时线程配额。

systemd 启动时保存 cpufreq 原值，将各 policy 的最小/最大请求频率设为硬件最大值，退出时恢复。默认 `SCHED_OTHER`，可以通过配置 `realtime_scheduling` 开启有限优先级的 SCHED_FIFO（需要权限）。CPU affinity 不等于独占核心；系统任务、中断、USB、相机曝光与热降频仍会产生抖动。此工程没有修改启动参数、IRQ 亲和性或关闭温控，因此不保证硬实时。

板卡开启 `realtime_scheduling` 时，YUYV 采集用 FIFO 20，前台检测用 FIFO 15，发布用 FIFO 12。MJPEG 采集、后台全图、MAVLink 控制线程和 WebUI 使用普通调度，预览额外设置 nice=10。启用单帧内部并行的配置可使用 FIFO 14 的 AprilTag worker。服务使用已有 `LimitRTPRIO=25`，未关闭内核 RT 带宽限制。实时线程就绪时可抢占普通线程，详见 [Linux 调度手册](https://man7.org/linux/man-pages/man7/sched.7.html)；这不等于消除中断、缺页或所有阻塞。其他机器上的示例配置仍默认关闭实时调度，需按权限和实际负载验证后开启。Web 进程的 CPU 列表在进程启动时应用，修改 `web_cpus` 后应重启服务；引擎内各线程在摄像头重连时应用。

关闭锁频：`systemctl edit apriltag-cpp` 加入 `[Service]` 与 `Environment=APTAG_LOCK_FREQUENCY=0`，再重启服务。

## API 与测试

* `GET /api/coordinates`：最新坐标，毫米；保留显式 `_m` 别名便于兼容。
* `GET /api/coordinates/stream`：SSE，事件名 `coordinates`，最多 4 个连接。
* `GET /api/detections/stream`：实时检测 SSE，事件名 `detections`，独立支持 4 个连接。`data` 包含 `stream_id`、`frame_id`、`timestamp` 和 `tags`。每个标签包含 ID、中心 `center_px`、四角 `corners_px`、检测质量及可用时的毫米位姿 `pose`。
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

SSE 使用精确的 `text/event-stream` MIME，避免板卡 cpp-httplib 0.10.x 将其误判为可压缩文本并缓冲 gzip/Brotli 输出，同时开启 TCP_NODELAY。服务运行且相机正在采集时，可执行 `./build/aptag-http-tests 127.0.0.1 5001`，以浏览器的 gzip/br 请求头验证首事件和持续推送。原生算法与采样测试由 `ctest --test-dir build --output-on-failure` 执行。

```sh
curl -N http://192.168.32.100:5001/api/detections/stream
```

浏览器可以使用 `EventSource('/api/detections/stream')`，通过 `addEventListener('detections', ...)` 读取 `JSON.parse(event.data)`。新连接先收到最新结果。慢客户端会跳过积压结果并追上最新帧，断线重连也从最新结果继续。相机停止时会收到 `running: false`，运行中当前帧未检出时 `tags` 为空。空闲期间每秒发送一次 SSE 心跳注释。

## 板载机械臂追踪

### 机械臂标定

在新板卡完成主程序安装后，可另行安装按需启动的标定服务。标定工作台使用独立的 Python 虚拟环境。

```sh
sudo apt-get install python3-venv
sudo /usr/bin/python3 -m venv /opt/apriltag-cpp/arm/calibration-venv
sudo /opt/apriltag-cpp/arm/calibration-venv/bin/pip install --only-binary=:all: -r /opt/apriltag-cpp/arm/calibration/requirements.txt
sudo install -m 644 /opt/apriltag-cpp/deploy/aptag-arm-calibration.service /etc/systemd/system/aptag-arm-calibration.service
sudo systemctl daemon-reload
```

打开 aptag WebUI 的「机械臂标定」栏目并点击「启动标定服务」。标定工作台沿用 SO-ARM101 的实例、六轴关节、平面标定、yaw 切片和视觉对齐页面。完成后点击「停止标定服务」，释放串口并关闭标定后端和页面。aptag 启动时标定服务处于停止状态，标定与运行总览中的机械臂追踪互斥。

在工作台的「动捕设置」填写完整 SSE 地址（例如 `http://主机:8080/api/v1/stream`）、机械臂刚体名称，以及需要动捕跟踪时的目标刚体名称。名称对应每条 SSE 消息的 `poses` 下的键。机械臂位姿沿用毫米位置和 XYZW 四元数。视觉标定读取板卡本机的 `/api/detections/stream`。

标定实例、采样和动捕设置保存在板卡 `/var/lib/aptag-arm-calibration`。标定流程可通过工作台导出，供运行总览中的机械臂追踪导入。可在 `/etc/default/aptag-arm-calibration` 覆盖板载串口 `APTAG_ARM_SERIAL`、本机检测地址 `APTAG_CALIBRATION_TAG_URL` 和原标定使用的光学坐标系标识 `APTAG_CALIBRATION_OPTICAL_FRAME`。

重新保存关节端点后，采样、平面、yaw 和视觉标定继续使用原始 tick。工作台按新端点显示归一化范围和查表结果。缩窄归一化区间时，旧标定范围的显示值可能超出 0–1。既有自动任务沿用采样时保存的 tick 行程。夹爪卡片的「自动捕获」将 ID 6 移到当前标定的左端（归一化 0）。

### 底座单侧扩展

只在舵机配置、末端安装及相机与底座相对位置保持一致时复用标定。先导出当前工作流，核对动捕原点和机械行程。

1. 在「六轴关节」重新标定 ID 1，只采集需扩展的一端，填写新增切片数，点击「保留另一端并扩展」。系统保留原实例，另存新实例并断开串口。
2. 重新连接设备，确认末端姿态和运动范围。在 Yaw 区点击「仅补采新增切片」。中断后可续采。「重新采集新增部分」只重置新增样本。
3. 拟合成功后点击「生成反向表并应用到跟踪」。停止标定服务后才能开始跟踪。回退时切回原实例并重新生成反向表。

### 运行总览中的追踪

在「运行总览 → 机械臂追踪 → 跟踪距离、自动抓取与工作流」导入真机工作流 JSON。系统 Python 需安装 `python3-numpy` 和 `python3-scipy`。导入器按样本量分批生成反向表，CPU 时间软上限为 120 秒。反向表保存为 `arm-runtime.json`，参数写入 `config.json` 的 `arm` 对象。当前板卡使用 `/dev/ttyS6`，程序默认串口为 `/dev/ttyS7`。工作流需包含原点和水平标定。启动跟踪时核对六轴舵机配置。

| 情况 | 控制行为 |
| --- | --- |
| 目标可达 | 用原标定偏移反算精确点，再叠加跟踪偏移。左、上为正 |
| 目标可见但超出行程 | 在扇形边界附近选择可查表、可调平的候选点。相邻边界投影的过渡步长限制为 10 mm |
| 精确点或跟踪点 H 低于下限，或高度无效 | 禁止抓取，立即水平回程。发完原点指令后才恢复跟踪 |
| 丢标或帧过期 | 按最大帧龄判断并回原点 |
| 手动或自动抓取 | 锁定触发时的精确点，伸出并收紧夹爪，后续不跟随 Tag。最后一步伸出指令发出后计时，保持夹紧返回指定姿态 |

| 参数 | 程序默认值 | 32.100 快照 |
| --- | --- | --- |
| 跟踪后退、左移、上移（mm） | 40 / 0 / 0 | 20 / 0 / −20 |
| 回原点高度下限 `min_height_mm` | 250 mm | 270 mm |
| 自动抓取 `auto_grasp` | 关闭 | 关闭 |
| 水平、垂直速度上限（mm/s） | 60 / 40 | 50 / 30 |
| 连续达标时间 `stable_ms` | 200 ms | 500 ms |
| 跟踪、抓取速度（ticks/s） | 300 / 2400 | 1500 / 2400 |

自动抓取要求精确点可达，两项速度连续达标。每次启动最多自动抓取一次。「抓取后行为」默认停留 1000 ms，以 1000 ticks/s 回标定原点。自定义 U/V/H 使用查表坐标，保存时检查高度、可达性和水平腕部行程。开启下一轮需先停止发送，再开始跟踪。

**操作区别**

- 「快速松开」优先向 ID 6 发送开爪目标，取消本轮自动抓取。收紧和松开均使用 2400 ticks/s、加速度 254。回读确认目标寄存器，实际夹持情况需现场核对。
- 「急停 · 开爪并回原点」打断跟踪或抓取，跳过停留和自定义姿态，按最高速度水平回原点并锁定。此操作依赖网页、网络和舵机通信，仍会产生运动，不能替代硬件急停。
- 「停止发送」停止后续指令，保持已下发的目标和扭矩状态。

水平运动按各轴位移比例分配速度和加速度，腕部自动补偿。界面显示指令俯仰角和回程指令状态，未测量实际末端是否到位。

`GET /api/arm` 读取状态，`GET /api/arm/slice/{index}` 查看 0–48 号高度切片。以下操作均使用 `POST /api/arm/` 加对应路径。

| 路径 | 用途 |
| --- | --- |
| `import` / `clear` | 导入工作流或按 `workflow_key` 清除反向表 |
| `config` | 停止跟踪后保存参数 |
| `start` / `stop` | 开始跟踪或停止发送 |
| `grasp` / `release` / `emergency` | 手动抓取、快速松开、开爪回原点 |

## 工程结构

| 路径 | 用途 |
| --- | --- |
| `src/capture.cpp`、`src/vision.cpp`、`src/engine.cpp` | 相机采集、搜索、位姿和检测流水线 |
| `src/ipc.cpp`、`src/web.cpp`、`web/` | 共享内存、采样统计、HTTP、SSE 和 Web UI |
| `src/arm_control.cpp`、`src/arm_lookup.cpp`、`arm/` | 机械臂控制、反向查表和标定工作台 |
| `tests/` | C++ 回归测试 |
| `deploy/`、`scripts/` | systemd 服务、板端构建、安装、锁频和回退 |
