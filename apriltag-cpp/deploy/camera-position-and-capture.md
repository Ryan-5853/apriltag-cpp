# 相机在板坐标系中的位置与采集延迟诊断

## 坐标定义

原来的 `pose.x/y/z` 表示 Tag 黑框中心在相机坐标系中的位置，继续保持不变。新增 `pose.camera_in_board`，单位 mm，WebUI 单独显示 X/Y/Z 高度、水平距离与到板心距离，保留三位小数。

设原位姿为 `P_camera = R_camera_tag * P_tag + t_camera_tag`，则：

```text
R_tag_camera = transpose(R_camera_tag)
C_tag = -transpose(R_camera_tag) * t_camera_tag
S = diag(1, -1, -1)
C_board = S * C_tag
R_board_camera = S * transpose(R_camera_tag)
```

板坐标原点为当前 Tag 黑框中心。假定印刷面水平朝上，X 沿 Tag 原 X，Y 与 Tag 原 Y 相反，Z 朝印刷面外侧（向上），组成右手系。该变换与 AprilTag 原生 Z 朝印刷面内部的约定相对应，见 [AprilTag 坐标系说明](https://github.com/AprilRobotics/apriltag#coordinate-system)。每个 Tag 分别建立自己的板坐标系；多个 Tag 组成同一块板时，仍需提供它们的布局才能统一原点。

新增 API 数据：

* `tags[].pose.camera_in_board.x/y/z`、`x_mm/y_mm/z_mm`：相机光心在板坐标系中的位置。
* `height_mm`：带符号 Z 高度；`horizontal_distance_mm`：到原点的水平距离；`distance_mm`：到板中心的直线距离。
* `tags[].pose.camera_in_tag`：未经 Z 朝上转换的原生 Tag 坐标，通常相机在印刷面前时 Z 为负。
* 完整 `/api/status` 中保留 `pose.T_tag_camera`、`T_tag_camera_m`，以及 `pose.camera_in_board.T_board_camera`、`T_board_camera_m` 与旋转矩阵。
* SSE/轻量坐标接口保留位置，省略大型矩阵。

相机绕光心纯转动时，R 和 t 同时变化，求逆后的位置理论上不变。已通过四组不同旋转下固定光心位置的数学回归，并检查正逆变换乘积为单位矩阵；实机 API 与这些关系一致。没有用滤波或锁定位置伪造不变性。机械支架转轴偏离光心会产生真实位移；标定误差、角点噪声、运动模糊和单平面位姿双解仍可能造成位置抖动。未执行物理转动相机的实测。

## 新增采集诊断

新增采集指标 `driver_to_dequeue_ms`、`driver_frame_interval_ms`、`arrival_interval_ms`。逐帧 JSON 同时记录驱动序号、序号缺口、排空旧帧数和 `encoded_bytes`。测试配置内的 `capture_device` 保存输入格式、相机控制值及时间戳生成方式。

曝光配置与 WebUI 控件：

| 字段 | 取值 |
| --- | --- |
| `exposure_mode` | `keep` / `auto` / `manual` |
| `exposure_us` | 手动模式曝光时间，单位为微秒，允许输入 1 μs 起；V4L2 相机实际控制步进以设备能力为准，常见为 100 μs |
| `exposure_dynamic_framerate` | `keep` / `on` / `off` |

默认 keep 不干预设备设置。当前板卡最终选择自动曝光、动态帧率 off，以保留不同照明下的适应性并禁止自动主动降帧；没有强制保留手动 5 ms。配置在启动/重连时应用；关闭采集或启动失败会恢复本次打开前的控制值。只在启动时查询控制值，避免对每帧额外发 USB 控制请求。自动模式下 inactive 的曝光 getter 可能只是预置值，不能当作传感器真实曝光时间。控制语义见 [V4L2 Camera Control Reference](https://docs.kernel.org/userspace-api/media/v4l/ext-ctrls-camera.html)。

## 板卡与链路

板卡型号 D-Robotics RDK X5 V1.0。相机为 `0c45:636b Microdia USB 2.0 Camera`，通过 USB 2.0 Hub 连接，链路速率 480 Mbit/s，uvcvideo 6.1.83。当前格式 1280×720 MJPG，请求 30 FPS，实测约 29.15～29.2 FPS。设备枚举的 MJPG 最高为 30 FPS；1280×720 YUYV 最高仅 10 FPS，因此简单切换到未压缩格式会显著降低出帧速度。

四组同分辨率、同标定、同 ROI/后台/FIFO 设置的 20 秒测试，预览无采样：

| 模式 | 到完整压缩帧平均 / ms | 灰度解码平均 / ms | 驱动到发布平均 / ms | 检出帧 / 检测帧 |
| --- | ---: | ---: | ---: | ---: |
| 自动曝光，允许动态帧率 | 34.076 | 7.913 | 45.364 | 583 / 583 |
| 自动曝光，关闭动态帧率 | 34.049 | 7.962 | 45.388 | 583 / 583 |
| 手动曝光 10 ms，关闭动态帧率 | 34.076 | 7.740 | 45.415 | 583 / 583 |
| 手动曝光 5 ms，关闭动态帧率 | 34.051 | 7.249 | 44.981 | 584 / 584 |

各组驱动序号缺口与排空旧帧数均为 0，未看到应用积压。帧到达间隔约 34.285 ms，并呈约 32/36 ms 的离散节拍；更短曝光没有降低约 34 ms 的完整帧交付阶段。输入 MJPEG 平均约 92～104 KiB，每秒约 3 MB，不能将其简单归因于 480 Mbit/s 总线带宽耗尽。

进一步临时开启 FRAME 驱动日志 1 秒，29 个完成事件均为 `Frame complete (EOF found)`，未见依赖下一帧 FID 才完成的情形；随后已将 trace 恢复为 0。debugfs 统计本次运行 errors=0、invalid=0。证据支持主要等待发生在相机/UVC 交付完整帧的阶段，之后还有约 8 ms 软件 JPEG 灰度解码，前台检测约 2 ms，加序列化发布合计约 45 ms。当前证据不能继续精确拆分相机内部读出、固件、USB 分包和 URB 完成各自的占比。

“采集读取耗时”从等待下一帧开始，包含节拍等待；它与驱动到出队/到发布的时间区间重叠，不能再次相加。单帧 34 ms 的时间跨度也不等于 CPU 花了 34 ms。

## 时间戳口径修正

板卡 `/sys/module/uvcvideo/parameters/hwtimestamps` 为 0，clock 为 CLOCK_MONOTONIC。虽然 buffer flags 标记 SOE，按 [上游 Linux v6.1 UVC 实现](https://github.com/torvalds/linux/blob/v6.1/drivers/media/usb/uvc/uvc_video.c)，未启用硬件 PTS 校正时使用帧开始接收时的主机时间；硬件 PTS/SCR 校正路径会被跳过。因此这里的“驱动到输出”不能当作经验证的真实曝光起点到输出的光学延迟。

界面与接口新增 `timestamp_reference=uvc_host_timestamp_without_hw_refinement`，保留原始 SOE flags 供诊断；没有为了让统计数字下降而改写时间戳、开启硬件校正或减去固定偏移。真实光学端到端延迟仍需 LED/光电或可控画面测试确认。厂商内核可能与上游有差异，此处结论按当前参数与上游实现解释。

原始对照数据位于 `reports/capture-auto-dynamic.json`、`capture-auto-fixed-rate.json`、`capture-manual-10ms.json`、`capture-manual-5ms.json`；保留 Tag 决策裕量和相机板坐标的抽样状态。原生回归、API 求逆校验、SSE gzip/br 回归、前端 JS 语法检查通过；浏览器确认新位置表、曝光控件与诊断指标正常显示。
