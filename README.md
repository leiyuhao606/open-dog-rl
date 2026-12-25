# D1 四足控制（地瓜派 S100）

把 [NavBotHub/D1_rl_sar](https://github.com/NavBotHub/D1_rl_sar) 的强化学习四足控制栈移植到地瓜派 S100（aarch64、ROS 2 Humble、ONNX Runtime）。上游源码原样放在 `upstream/rl_sar/`，S100 适配层在 `port/`。

数据流：`can0`（前腿）+ `can1`（后腿）+ DM IMU → 12 轴状态与姿态 → D1 状态机（Passive / GetUp / RLLocomotion / GetDown）→ 每 4 个周期一次 ONNX 推理 → 12 个关节目标 → MIT 帧 → 逐帧发送并回读。

## 快速开始

```bash
# 1) 首次准备（只需一次）
cd upstream/rl_sar
mkdir -p library/inference_runtime/onnxruntime
tar xzf third_party/onnxruntime/onnxruntime-linux-aarch64-1.22.0.tgz --strip-components=1 -C library/inference_runtime/onnxruntime
for x in src/* src/rl_sar_zoo/*; do
  if [ -f "$x/package.ros2.xml" ] && [ ! -e "$x/package.xml" ]; then ln -s package.ros2.xml "$x/package.xml"; fi
done
cd ../..

# 2) 构建
bash fix_lcm.sh      # 给上游 CMakeLists 打补丁，并 colcon 构建上游静态库
bash build_port.sh   # 校验上游 → 生成适配代码 → 构建 adapter-build/d1_s100

# 3) 运行（手柄实机）
bash run.sh live     # 等手柄按 A 才使能；LB+X 回被动（本次会话结束，重新等 A）
```

### 依赖

- 基础构建工具与系统库：ROS 2 Humble、colcon、CMake、yaml-cpp、TBB、Boost（`libboost-dev`，`dmbot_serial` 依赖）、Python 3 开发头。ONNX Runtime 使用上游压缩包中的 aarch64 版本。
- `build_original.sh` 构建上游全量 ROS 2 包所需的包：`ament_cmake`、`ament_lint_auto`、`rclcpp`、`rclpy`、`std_msgs`、`std_srvs`、`geometry_msgs`、`sensor_msgs`、`rcl_interfaces`、`rosidl_default_generators`、`rosidl_default_runtime`、`urdf`、`xacro`、`tf2`、`tf2_ros`、`tf2_geometry_msgs`、`pluginlib`、`control_toolbox`、`realtime_tools`、`hardware_interface`、`controller_interface`、`joint_state_broadcaster`、`robot_state_publisher`。
- 运行时工具：`psmisc`（`fuser`）、`util-linux`（`flock`）、`procps`（`pgrep`）、`iproute2`（`ip`）。

`can0` 与 `can1` 需在启动前拉起（见 `systemd/`）。板端开机自启模板见 `systemd/d1-control.service`，安装前需把其中的 `/opt/open-dog-rl` 替换为板端实际仓库路径。

## 根目录

| 文件 | 作用 |
|---|---|
| `build_port.sh` | 校验上游 12 个文件（`d1.sha256`）→ 运行 `port/generate.py` 生成适配代码 → CMake 构建 `adapter-build/d1_s100` → `ldd` 检查 |
| `build_original.sh` | 在 `upstream/rl_sar` 里用 colcon 构建上游全部包，产出 `port/` 要链接的静态库（joystick、motion_loader、observation_buffer、inference_runtime）；并去掉原生 `rl_real_d1` 的执行位，避免误启动 |
| `fix_lcm.sh` | 给上游 `src/rl_sar/CMakeLists.txt` 打补丁：`rl_real_d1` 不再链接 Unitree A1 库（原文件备份为 `CMakeLists.txt.orig`），然后调用 `build_original.sh` |
| `run.sh` | 运行入口。先抢 `logs/board.lock`、确认设备没被旧服务或进程占用、校验上游哈希，再执行 `adapter-build/d1_s100 <模式>`；`live` 是手柄实机模式 |
| `d1.sha256` | 上游 12 个关键文件的 SHA-256 清单（策略模型与配置、状态机、命令整形、原生入口、达妙协议、推理、观测缓冲、rl_sdk、ONNX Runtime 包） |
| `README.md` | 本文件 |

## `port/`：S100 适配层

| 文件 | 作用 |
|---|---|
| `main.cpp` | 入口。`D1` 类继承上游 `RL`：读 `base.yaml`、预加载 ONNX、创建 D1 状态机；`GetState` 把 12 轴反馈和 IMU 交给上游，`SetCommand` 把关节目标编码成 12 帧 MIT。主循环 200 Hz，每 4 个周期推理一次（50 Hz） |
| `hardware.hpp` / `hardware.cpp` | 板端输入。can0 前腿、can1 后腿，用 0x7FF 单请求轮询 12 轴；启动时校验电机 ID、看门狗、MIT 模式、P/V/T_MAX，并要求全部失能；DM IMU 串口（921600）解码成四元数和角速度。提供 `sample()`（12 轴 + IMU）、`refresh_imu()`（只刷 IMU）、`watchdog_checked()` |
| `can_tx.hpp` / `can_tx.cpp` | 运动输出。12 帧 MIT（can_id 1..6，CAN FD，BRS）整组校验后逐帧发送；每周期必须有 `TxPermit`（序号、12 轴掩码、截止时间）才发；实机必须带逐帧回读回调 |
| `motor_session.hpp` / `motor_session.cpp` | 电机会话。`preflight()` 查 12 轴失能、温度、位置和速度；`start()` 逐轴使能；`exchange()` 逐帧发送并回读、逐轴检查；`stop()` 锁死发送，多轮发失能并查询，连续两轮确认 12 轴失能才算成功 |
| `live.hpp` | 手柄实机会话。等 IMU → 预检 → 等操作员按 A → 使能 → 200 Hz 循环（读手柄、读 `/cmd_vel`、跑状态机和策略、逐帧发送）；LB+X 回被动；任何异常都先失能再退出 |
| `pads.hpp` | 手柄扫描与读取（`/dev/input/event*`）：按键映射、摇杆死区、速度整形、连接检测 |
| `generate.py` | 构建时从上游生成适配代码：`s100_sdk.cpp`（预加载模型的 rl_sdk）、`inference.inc`（推理与命令整形）、`buttons.inc`、`mapping.hpp`（关节方向、MIT 量程与位打包） |
| `CMakeLists.txt` | 构建 `adapter-build/d1_s100`，链接上游静态库、ONNX Runtime、yaml-cpp、TBB、Python 和 rclcpp |

## `board/protocol.hpp`

反馈帧与 IMU 解码：`decode_feedback()`（16 位位置、12 位速度、12 位力矩、状态位、两路温度）、`effort_payload()` / `command_payload()` / `query_payload()`（控制帧与查询帧）、`ImuDecoder`（3×19 字节包 + CRC）。`port/hardware.cpp` 和 `port/motor_session.cpp` 依赖它。

## `systemd/`：CAN 接口拉起与自启服务

`port/hardware.cpp` 只按名字打开 `can0` / `can1`，不配速率、不拉接口；两个接口由下面三个文件拉起（can0 前腿、can1 后腿），`d1-control.service` 为开机启动 `live` 模式的单元模板。

| 文件 | 作用 |
|---|---|
| `open-dog-can.service` | 开机 oneshot 单元，`ExecStart=/usr/local/bin/open-dog-can-setup`，`Before=open-dog-monitor@sunrise.service` |
| `open-dog-can-setup` | 找 USB VID:PID `1d50:606f` 的 gs_usb 适配器（最多等 20 s），逐个 `ip link set type can bitrate 1000000 dbitrate 5000000 fd on sample-point 0.75 dsample-point 0.875 restart-ms 0` 再 up。幂等、只碰 gs_usb 接口、不发任何 CAN 帧；速率、采样点、等待时间可用 `OPEN_DOG_CAN_*` 环境变量覆盖 |
| `71-open-dog-can.rules` | udev 规则：gs_usb 适配器热插拔时自动再跑一遍 `open-dog-can-setup` |
| `d1-control.service` | 实机控制服务模板，在 `open-dog-can.service` 之后以 `live` 模式启动 `run.sh`，收到 `SIGTERM` 时触发电机失能退出，`Restart=no` |

安装 CAN 接口拉起服务（已装好并启用该服务的板子可跳过）：

```bash
sudo install -m 755 systemd/open-dog-can-setup /usr/local/bin/open-dog-can-setup
sudo install -m 644 systemd/open-dog-can.service /etc/systemd/system/open-dog-can.service
sudo install -m 644 systemd/71-open-dog-can.rules /etc/udev/rules.d/71-open-dog-can.rules
sudo udevadm control --reload-rules
sudo systemctl daemon-reload
sudo systemctl enable --now open-dog-can.service
```

安装实机开机自启服务前，先按板端路径替换 `systemd/d1-control.service` 中的 `/opt/open-dog-rl`（如以非 root 用户运行，另补 `User=`）：

```bash
sudo install -m 644 systemd/d1-control.service /etc/systemd/system/d1-control.service
sudo systemctl daemon-reload
sudo systemctl enable d1-control.service
```

## `upstream/rl_sar/`：D1 上游

| 路径 | 作用 |
|---|---|
| `policy/d1/base.yaml` | 控制周期 5 ms、每 4 周期推理、关节名与顺序、固定 Kp/Kd、力矩上限、默认站姿 |
| `policy/d1/robot_lab/config.yaml` | 策略配置：观测项与 6 帧历史（45 维 × 6）、动作缩放、策略 Kp/Kd |
| `policy/d1/robot_lab/policy_onnx.onnx` | 策略模型 |
| `src/rl_sar/fsm_robot/fsm_d1.hpp` | D1 状态机：Passive、GetUp（1 秒到预备姿态 + 2 秒到站姿）、RLLocomotion、GetDown |
| `src/rl_sar/include/command_shaping.hpp` | 速度命令整形与限幅 |
| `src/rl_sar/library/core/rl_sdk/` | 上游 RL 基类：参数读取、观测计算、状态控制器、模型加载 |
| `src/rl_sar/library/core/observation_buffer/`、`inference_runtime/`、`motion_loader/`、`vector_math/`、`logger/`、`fsm/`、`loop/` | 观测历史缓冲、ONNX 推理封装、动作加载、向量运算、日志、状态机基类、循环工具 |
| `src/rl_sar/library/thirdparty/joystick/` | 手柄输入库 |
| `src/rl_sar/include/rl_real_d1.hpp`、`src/rl_sar/src/rl_real_d1.cpp` | 上游原生实机入口（Jetson）。本工程不运行它，`generate.py` 从中提取推理、摇杆和命令整形代码 |
| `third_party/onnxruntime/` | ONNX Runtime 1.22.0（aarch64）压缩包，首次准备时解压 |
| `src/dmbot_serial/` | 达妙电机协议与标零工具；`generate.py` 从 `damiao.cpp` 提取 MIT 量程与位打包，上游构建依赖它 |
| `src/robot_msgs/`、`src/robot_joint_controller/` | 上游 rl_sar 的 ROS 2 依赖包 |
| `src/rl_sar_zoo/d1_description/` | D1 的 URDF、网格和仿真模型（仿真用，实机不加载） |
| `src/dm_imu/`、`src/serial/` | 上游的 IMU 驱动与串口库（本工程用 `board/protocol.hpp` 自行解码 IMU） |
| `src/rl_sar/src/rl_sim*.cpp`、`test/`、`library/thirdparty/mujoco_simulate/`、`library/thirdparty/robot_sdk/` | 仿真入口、单元测试、MuJoCo 和其它机器人 SDK，本工程不链接 |
| `CMakeLists.txt`、`package.ros2.xml` | 上游 rl_sar 包的构建文件（`fix_lcm.sh` 会改这里的 `CMakeLists.txt`） |
| `VERSION`、`LICENSE`、`CONTRIBUTORS.md`、`README*.md` | 上游版本（4.0.0）、Apache-2.0 许可证、贡献者、说明 |

## 来源

- `upstream/`：D1 上游 NavBotHub/D1_rl_sar，固定在 commit `88fcf68e1319ab6b09863e09921ead683e490ad6`，原样未改。
- `port/`：本工程自研的 S100 适配层。
- `board/protocol.hpp`：来自 open-dog-ros2 的 `open_dog_hardware` 包。
- `systemd/`：`open-dog-can.service`、`open-dog-can-setup`、`71-open-dog-can.rules` 来自 open-dog-ros2 的 `tools/systemd/`（CAN 接口拉起），原样未改；`d1-control.service` 为本仓库补充的自启服务模板。

## 许可证

上游为 Apache-2.0（`upstream/rl_sar/LICENSE`），请保留许可证和版权头；`board/` 所在包声明 BSD-3-Clause；`systemd/` 三个文件在 open-dog-ros2 里没有版权/许可证头，该工程的许可证见其根目录的 `OCS2-LICENSE.txt`、`QUADRUPED-CONTROL-LICENSE.txt`、`LEGGED-CONTROL-LICENSE.txt`；`port/` 待定。
