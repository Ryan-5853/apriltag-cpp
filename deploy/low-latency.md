# 低延迟坐标通道

板卡启动服务方式不变：`systemctl start apriltag-web`。
默认不打开网页视频，后台持续逐帧检测；可单独勾选“开启视频预览”。

## 获取坐标

推荐长连接 SSE，每个处理完成的图像立即推送一个 `coordinates` 事件：

```sh
curl -N http://192.168.31.169:5000/api/coordinates/stream
```

也可运行本工程的客户端：

```sh
python coordinates_client.py --url http://192.168.31.169:5000
```

`GET /api/coordinates` 返回最新坐标，原 `/api/status` 保留完整状态和变换矩阵。
坐标流包含 `stream_id`、`frame_id`、时间戳、标签 ID、XYZ、距离和质量参数。
同一个 `stream_id` 内 `frame_id` 递增；摄像头重连会更换 `stream_id`，帧序号可能重新计数。
慢消费者仅获取最新结果，不在应用层积压坐标；这不消除网络和客户端自己的缓冲。
停止摄像头、异常或丢失目标时会明确发布无效状态/空标签列表，不复用旧坐标。
每帧仍调用 AprilTag 并重新解码标签，没有以光流预测代替识别结果。

## 时间戳含义

Linux 默认使用本工程的 V4L2 mmap 模块，申请两个缓冲区，并以驱动实际分配数为准。
读取最新已完成缓冲区，灰度解码后立即交给检测线程；慢处理时跳过旧帧。
帧率在格式设置后协商，状态接口显示实际协商值；检测线程不再人为 sleep 限帧。

- `capture.driver_timestamp_ns`：V4L2 驱动时间戳，单位 ns。
- `capture.driver_timestamp_clock`：只有 `monotonic` 时才计算驱动侧延迟。
- `capture.driver_timestamp_source`：驱动标注的 `start_of_exposure` / `end_of_frame`，未知时不冒充曝光时间。
- `capture.dequeued_monotonic_ns`：应用从驱动取出缓冲区时刻。
- `capture.decoded_monotonic_ns`：灰度解码完成时刻。
- `published_monotonic_ns`：结果就绪、进入坐标序列化和通知之前的时刻。
- `driver_to_coordinates_ms`：驱动时间戳到坐标就绪的耗时，不包含随后序列化、网络和客户端处理。
- `output_ms`：性能报告中单独记录的坐标序列化和通知耗时。
- `frame_age_ms`：解码完成到坐标就绪的耗时，继续与旧版本指标对应。

板卡实测驱动标志为单调时钟、曝光开始。它仍是驱动提供的时间戳，并非经过外部仪器校准的光学端到端延迟。跨电脑的单调时钟不能直接相减。
Windows、未编译原生模块或 `APRTAG_CAPTURE=opencv` 时使用 OpenCV 路径，驱动时间戳指标为空。

服务运行期间默认将可用 CPU 调频策略设为 `performance`，减少低负载下自动降频造成的延迟波动；这会增加功耗。
停止服务时恢复启动前策略。设置服务环境变量 `APRTAG_CPU_PERFORMANCE=0` 可关闭这项行为，不禁用温控或突破硬件频率上限。

## 搜索优化

ROI 根据最近标签包围框运动做预测，稳定时每侧基础余量18%，初始30%，并加入运动余量；过大时恢复全图。
每10帧扫描全图发现新标签；丢失、裁剪边缘风险时同帧全图回退。`roi_skip_reason` 显示原因。
原生 AprilTag 直接借用灰度图/ROI 内存，省去输入分配和复制；结果角点在释放原生检测结果前复制，保持生命周期独立。

性能测试增加等待驱动、灰度解码、驱动到解码、驱动到坐标、坐标输出耗时，以及 ROI 原因和时间戳来源计数。
使用 `python -m unittest -v test_app.py test_optimization.py test_performance.py test_latency.py` 验证。
