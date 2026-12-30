# 悬停改进

本分支已在 WSL2 Ubuntu 20.04 + ROS Noetic 下完成编译、单元测试（`CTest` 9/9）、带感知仿真（`approach_sim --perception` 120/120）、在线 14 项 ROS 闭环场景与在线 8 帧回放，以及 Stage 4 `full 620` 完整任务独立审计。尚未在真实 Jetson Orin Nano 与实机传感器上运行。

## 1. 运行中调悬停高度

```bash
rosservice call /approach/set_target_gap "gap: 1.3"
```

- 任何阶段都可调用，包括悬停中。
- 范围：`min_gap + gap_margin + max_trim_z + hover_gap_tol < gap <= max_target_gap`。范围外、NaN 一律拒绝，返回 `success: false` 和原因。
- 指令高度按 `gap_rate`（默认 0.02 m/s）慢慢移向新值。悬停中改高度不会触发后退。
- `ceiling`、最小间隙、围栏检查仍用实测几何，不受影响。
- `/approach/status` 新增 `target_gap`，是当前指令高度。
- 改后的值只在节点运行期间有效，重启回到 yaml 的 `target_gap`。

## 2. 阈值进配置

`config/approach.yaml` 新增 `jump_*`、`cone_*`、`hover_gap_tol`、`hover_speed_tol`、`start_margin`、`final_slack`、`hover_trim_boost`、`fence_retreat_margin`。默认值等于原来写死的数。

## 3. 导线估计用卡尔曼滤波

横向偏移、高度、航向各一个标量滤波器（随机游走模型）。参数 `kf_meas_*`（测量噪声）和 `kf_proc_*`（过程噪声）。默认值在 10 Hz 下稳态增益约 0.3，与原固定混合一致；采样间隔变化时增益随之变化。跳变拒绝（`jump_*`）保留。

## 4. 亮线识别

`vision_bright_lines: true`（检测器 yaml）。默认 `false`，只认暗线。开启后暗线、亮线都认。

## 5. 点选目标线

检测器发布 `/line_detector/candidates`（`LineCandidates`），列出当前范围内所有导线。

```bash
rostopic echo -n1 /line_detector/candidates
rosservice call /approach/select_line "{foot: {x: 0.0, y: 1.2, z: 4.0}, yaw: 0.0, clear: false}"
rosservice call /approach/select_line "{clear: true}"   # 回到 yaml 里的先验
```

- 请求值要和某条候选线接近（横向 0.15 m、高度 0.15 m、方向 0.1 rad 内）。没有或有多条匹配则拒绝。
- 只在 approach 空闲（未启动）时接受。
- 所选线成为检测器的先验。歧义检查、连续确认、相机一致性检查都照常，不降低。
- 候选线只包含与当前先验方向相近的导线（检测区域按先验方向取）。

## 编译和测试命令

在 WSL / Ubuntu 20.04 + ROS Noetic：

```bash
git checkout feat/wire-hover-improvements
git submodule update --init src/realflight_modules/px4ctrl   # 只有 ROS 节点需要
```

仅核心代码和单元测试（不需要 ROS，最快）：

```bash
cd src/line_approach
build=$(mktemp -d)
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release -DLINE_WITH_ROSBAG=OFF
cmake --build "$build" -j4 2>&1 | tee "$build/build.log"
(cd "$build" && ctest --output-on-failure)
```

这一步覆盖 `approach.cpp`、`perception.cpp`、`vision.cpp`、`config.cpp` 和 `approach_checks`、`line_checks`。ROS 节点、消息、服务不在其中。

完整构建（含节点、消息、服务、全部测试）：

```bash
source /opt/ros/noetic/setup.bash
bash src/line_approach/tools/verify.sh
```

节点编译出错时，先看 `catkin.log` 里 `nodes/approach.cpp`、`nodes/line_detector.cpp` 和 `CMakeLists.txt` 的报错。
