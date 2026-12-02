# 机腹标签与仰视 FRD 姿态

2026-11-30：固定相机从下向上看飞机机腹标签，光轴假定竖直向上，画面不镜像。

- 相机光学系 C：X 画面右，Y 画面下，Z 从相机指向飞机。
- 视觉参考 VIEW_NED：N 为画面上、E 为画面左、D 朝向相机。`R_view_camera=[[0,-1,0],[-1,0,0],[0,0,-1]]`。仰视时画面右侧为西；把右侧当东会引入反射，无法构成该场景的右手 NED。
- 机体 FRD：F 为红色 Tag +X 和绿色 Tag +Y 的三维夹角平分线反向，`F=(-X-Y)/sqrt(2)`；`D=-Tag.Z` 指向机腹外侧；`R=D×F=(-X+Y)/sqrt(2)`。标签必须贴平机腹，印刷面向下。
- `R_camera_body=R_camera_tag*R_tag_body`，`R_view_body=R_view_camera*R_camera_body`。欧拉角为 `Rz(yaw) Ry(pitch) Rx(roll)`，单位度；正横滚为右翼下沉，正俯仰为抬头，航向北0、东+90，输出范围 ±180。俯仰±90度时 roll/yaw 为空，并提供 `euler_singular`。

预览黄色 NOSE F 箭头通过三维投影绘制，避免倾斜与透视导致二维红绿线等分角的误差。HUD 的 R/P/Y 是同一预览帧的视觉测量。WebUI 实测姿态表由坐标 SSE 更新，可能与视频时刻不同。未标定的估算明确显示 EST。

API 每个 `pose.aircraft_attitude` 提供参考系、机体系、roll/pitch/yaw、奇异标志、估算标志及机头相机系向量；完整状态还提供 `rotation_matrix`。`pose.camera_in_body` 是以标签中心为原点的相机 FRD 坐标，正常水平仰视时相机 D 为正，D 不是绝对离地高度。原有光学位置、矩阵与 `camera_in_board` 保留供旧客户端兼容；旧 `camera_in_board` 的“印刷面朝上”假设不适用于当前安装，WebUI 不再使用。

画面北是人为定义，未测量重力、地理北或相机倾角；倾斜安装会引入姿态偏差。visual_hold / visual_fixed 模式使用新鲜 PX4 ATTITUDE 遥测，将视觉航向转换到飞控局部 yaw 参考。visual_hold 使用启用后首个有效观测中的视觉机头方向。px4_fixed 保留手动静态对齐方式。详见 camera-center-offboard.md。

回归 `aircraft-frd` 覆盖航向与仰视左右、正负横滚/俯仰组合、旋转矩阵行列式、奇异点、相机 D、空位姿及 SSE；`aptag-aircraft-tests /tmp/frd-preview.png` 输出可检查的预览样例。
