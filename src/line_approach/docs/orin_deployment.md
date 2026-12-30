# Jetson Orin Nano 部署方案

目标平台是 Jetson Orin Nano 8GB、JetPack 5、Ubuntu 20.04 和 ROS Noetic。当前仓库只使用 CPU 版本的导线识别和接近控制，不依赖 CUDA、TensorRT 或桌面图形环境。视觉仍使用 OpenCV CPU 前端，雷达点云由 ROS 消息输入。

## 部署前检查

在板端从仓库根目录运行。脚本只读检查系统和依赖，不修改功耗模式、时钟或 ROS 参数。

```bash
git submodule update --init --recursive
source /opt/ros/noetic/setup.bash
bash src/line_approach/tools/orin_preflight.sh
```

检查内容包括 aarch64、Ubuntu 20.04、ROS Noetic、Catkin、编译器、`nvpmodel`、`tegrastats`、line_approach、diff_planner 和 px4ctrl 子模块。

## 低负载构建

```bash
JOBS=2 bash src/line_approach/tools/orin_build.sh
```

`LINE_NATIVE_OPT` 和 `DIFF_NATIVE_OPT` 只在 aarch64 目标上启用 `-mcpu=native -mtune=native`。默认开发机构建不启用这两个选项。构建使用两个并行任务，给 faster-lio、ROS 通信和系统服务保留 CPU。

脚本会运行核心 CTest、Mid-360 合成识别和 RSS 记录。`orin-smoke-*` 目录保存输出。识别结果应与开发机的正确率和拒识率单独比较，不能只看平均延迟。

## 运行顺序

1. 启动 faster-lio 和雷达驱动，先确认 `/laserMapping/cloud_registered_body`、`/ekf/ekf_odom` 和消息头时间连续。
2. 启动 `px4ctrl_lio.launch`，确认它订阅 `/command_mux/cmd`。
3. 启动 `approach.launch`，先将 `enable_vision` 设为 `false`，验证纯雷达链路。
4. 确认 `line_detector/sighting` 的状态、`core_ms`、时间戳和拒识原因。
5. 在地面静态测试中验证 `command_mux` 的来源切换、手动接管和急停。
6. 记录 `tegrastats --interval 1000`、节点日志、点云频率、识别延迟 P95、最长间隔、丢帧和 RSS。
7. 纯雷达稳定后，再启动 USB 单目摄像头并重复同一组记录。

示例启动方式如下。配置中的测绘点、围栏、相机内外参（含 `distortion`）和机体外参必须替换为实测值。若 IMU 与机体系重合则传 `imu_is_body:=true`；若存在安装偏移，则在 `surveyed.yaml` 中填写 `imu_translation_body` 和 `imu_rotation_body`（若 `/ekf/ekf_odom` 本身在 IMU 帧下，另加 `odom_is_imu:=true`；此时姿态仍须经 PX4 `SENS_BOARD_ROT` 与机体对齐）。

```bash
roslaunch line_approach px4ctrl_lio.launch
roslaunch line_approach usb_camera_mono.launch video_device:=/dev/video0
roslaunch line_approach approach.launch \
  config:=/path/to/surveyed.yaml \
  approach_config:=/path/to/approach.yaml \
  enable_vision:=false \
  imu_is_body:=true \
  max_clock_lead:=0.05
```

遥控开关通道和阈值可在 `approach.launch` 中通过 `rc_mode_channel`、`rc_cmd_channel`（0 起始索引，默认 `4`/`5` 对应遥控第 5/6 通道）、`rc_threshold`、`rc_invert_mode`、`rc_invert_cmd` 覆盖；反向开关按对称阈值 `3000 - rc_threshold` 判定，且自动拒收 `[800, 2200]` 以外的失联/无效 PWM 值。

## 记录门槛

板端第一次地面测试只判断数据链路和稳定性。建议先满足以下条件，再接入飞行控制闭环。

- 点云、里程计和控制指令时间戳单调，消息间隔没有持续增长
- `line_detector` 核心处理 P95 小于雷达周期的 25%
- 点云到 sighting 的最大延迟小于 `max_age`
- `command_mux` 没有 stale、handover 或 manual takeover 异常
- 运行 10 分钟时没有 OOM、节点重启和 ROS 队列持续增长
- 纯雷达和视觉两种模式分别完成同一组录包回放

## 当前验证边界

仓库已经完成固定步长阶段 4 的 20/20 仿真。Orin 预检和低负载构建脚本已加入主分支。当前环境无法完成板端 SSH 登录，因此尚未取得 Orin Nano 上的真实延迟、温度、内存、点云丢帧和 faster-lio 并行负载记录。真实雷达、USB 单目摄像头、MAVROS 和 PX4 仍需在地面测试中验证。
