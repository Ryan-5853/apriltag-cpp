# 毫米坐标输出

网页的 X、Y、Z、距离及视频叠加文字统一显示毫米，固定保留3位小数，例如 `40.123 mm`。
显示分辨率为0.001 mm，不表示相机定位已经达到0.001 mm或亚毫米测量精度。

## JSON / SSE 协议版本2

`/api/status`、`/api/coordinates`、`/api/coordinates/stream` 的输出包含：

```json
{"coordinate_unit":"mm","coordinate_schema_version":2}
```

标签 `pose` 的字段：

- `unit` 为 `mm`；`x`、`y`、`z` 为毫米，同时提供同值的 `x_mm`、`y_mm`、`z_mm`。
- `distance_mm` 为毫米距离。
- `T_camera_tag` 的平移列使用毫米，旋转部分和齐次矩阵最后一行不变（完整矩阵由 `/api/status` 提供）。
- 保留明确以米命名的 `x_m`、`y_m`、`z_m`、`distance_m`、`T_camera_tag_m`，供需要SI值的程序读取。
- 旋转向量仍为弧度，重投影误差仍为像素，所有 `_ms` 耗时仍为毫秒。

API浮点数不按显示位数舍入，消费者可读取完整数值精度。已有程序若按米解释 `x/y/z`，请改读 `x_m/y_m/z_m`，或根据 `coordinate_unit` 处理。

网页 Tag 黑框边长也改为毫米输入，例如210代表210 mm。
内部位姿求解、现有 `settings.json` 的 `tag_size_m` 仍使用米，网页自动换算，不改动已经保存的实际尺寸、相机内参或畸变系数。
