# humanoid_common — 人形机器人通用控制层

## 项目简介

人形机器人通用控制层，提供 driver、control、hmi 三个基础进程和可选的大脑进程。

- `robot_base` — 统一数据结构与 YAML 配置解析
- `behavior_manager` — FSM 行为管理（POWER_OFF / DAMP / HOME / ZERO / RL / SAFETY）
- `transport` — 跨进程通信（UDP / SHM / DDS 可切换）
- [`perception`](src/perception/README.md) — 按机器人状态时间订阅深度图与地形高度图
- `operator_service` — 终端、App、网页和手柄的操作请求、控制权与结果确认
- [`brain_service`](#大脑进程vla_runtime) — 大脑会话、与控制进程的通信，VLA 算法和 [PICO 全身遥操](#pico-全身遥操pico_runtime)接入

所有机型（如灵龙、G1、天工）共用本模块的二进制，机型差异由各机型仓库的 `config/<robot>.yaml` 描述。

## 功能特性

支持：

- FSM 完整控制流程（POWER_OFF / DAMP / HOME / ZERO / RL / SAFETY 状态切换）
- sim2sim 模式（跳过 FSM，直接 RL 推理，用于算法验证）
- SHM / UDP / DDS 三种通信后端（同机 / 跨机均可），DDS 支持 CycloneDDS 和 Fast DDS
- `driver_runtime` 通过 YAML 选择 MuJoCo 或 `whole_body` backend
- HMI 常驻服务与独立终端客户端；实机支持网页、Android 和本机手柄接入
- 策略、动作和规划器可按运行环境（仿真 / 实机）分别启用
- 跟踪类策略（SONIC、SuperMimic）的参考动作规划器框架：机型 YAML 登记，操作端启动和停止
- 可选的大脑进程 `vla_runtime`：订阅相机流和机器人状态，运行视觉-语言-动作模型，经规划器框架驱动跟踪策略
- 可选的遥操进程 `pico_runtime`：读取 PICO 头显的全身追踪，经规划器框架让 SONIC 跟随操作者的全身动作
- 可选离线音频播报，以及运行日志和故障前后数据采集
- x86_64 与 riscv64（K3 板卡）双平台编译

不支持：

- 在线训练或策略更新

## 快速开始

### 环境准备

```bash
sudo apt install -y libeigen3-dev libyaml-cpp-dev libboost-dev nlohmann-json3-dev
```

本模块还依赖 SDK 内部组件 `model_zoo/rl`。`simulation/mujoco` 和
`control/whole_body` 分别提供可选 driver backend；至少找到其中一个时才构建
`driver_runtime`。

系统依赖见 `package.xml`。x86_64 只使用 UDP 或 SHM 时无需安装 DDS；需要 DDS 时见[编译 DDS](src/transport/README.md#编译-dds)。

cnpy、qrcodegen 和 Lucide 由 `cmake/` 自动获取固定版本，统一缓存到
`~/.cache/thirdparty/`；缓存和离线配置见 [第三方依赖](thirdparty/README.md)。

### 构建编译

**SDK 内编译（mm）**：

```bash
cd ~/spacemit_robot
source build/envsetup.sh
cd application/native/humanoid_common
mm
```

编译产物安装到 `output/staging/`：
- `lib/`：`librobot_base.so`、`libbehavior_manager.so`、`libtransport_executor.so`、`liboperator_client.so`
- `bin/`：`driver_runtime`、`control_runtime`、`hmi_runtime`、`hmi_tui`、`control_sim2sim_runtime`、`hmi_gamepad`、可选 `operator_audio`
- `include/`：`operator_client.h`、`operator_types.h` 等公共接口
- `share/humanoid_common/operator_web/`：桌面和手机网页；已构建的 Android APK 随 `mm` 安装到 `downloads/`
- benchmark：`benchmark_humanoid_policy`、`run_benchmark_humanoid_policy.sh`

单配置生成器未指定 `CMAKE_BUILD_TYPE` 时默认使用 `Release`。StateRL runtime
benchmark 会执行本包中的控制、adapter 和异步推理路径；若本包是 O0 而 RL 库
是 O3，结果不能代表部署性能。

**独立 cmake 编译**（需确保 rl 和所需 driver backend 已安装到 `output/staging/`）：

```bash
cd application/native/humanoid_common
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/spacemit_robot/output/staging
make
```

### 运行示例

启动脚本位于对应机型仓库（如 `humanoid_unitree_g1/scripts/`），编译安装后进入 PATH，以 g1 为例：

**FSM 完整仿真：**

```bash
run_driver_g1.sh    # 终端1（PC，x86_64）
run_control_g1.sh   # 终端2（K3 板卡）
hmi_runtime /absolute/path/g1.yaml --sim # 终端3，操作服务
hmi_tui --connection FILE          # 可选终端客户端，FILE 使用服务启动时显示的路径
```

**sim2sim（2 个终端）：**

```bash
run_driver_g1.sh    # 终端1（PC）
run_sim2sim_g1.sh   # 终端2（K3 板卡）
```

### StateRL 异步运行时 benchmark

`run_benchmark_humanoid_policy.sh` 使用机型 YAML 中真实的模型、参考动作、
`policy_adapter`、custom/external/feedback I/O，并直接运行生产
`FSM + StateRL + ThreadLoop`：

```text
控制周期写入传感器快照并 notify
  → 推理线程唤醒
  → PrepareInputs → AssembleObs → Infer → OnAction
  → 写入 action cache
  → 后续控制周期 MapActionToTargetPos 并应用新动作
```

benchmark 直接调用 `StateRL::Run()` 和 `StateRL::InferStep()`，线程、传感器快照、
动作缓存和关节目标映射与实际运行相同。传感器状态由工具生成，因此结果不包含
transport、CAN/关节总线或执行器闭环。

它按 `behavior_manager.control_dt` 驱动控制周期，并按 YAML `rl_policy.rl_dt`
触发推理，只测周期负载，不测吞吐量。推理过载时与实际运行一致，只取最新的
传感器快照，并报告 release 合并、未应用动作、旧动作复用周期和最大 release lag。

```bash
cd ~/spacemit_robot/output/staging/bin
./run_benchmark_humanoid_policy.sh g1 sonic \
  --provider cpu --threads 2 --affinity 0,1 \
  --ort-spinning off \
  --hz 50 --rounds 1000 \
  --csv /tmp/g1_sonic_state_rl.csv
```

默认按 YAML 的参考动作播放规则运行。短动作做长尾采样时可加
`--reference-loop`，它只在 benchmark 内存配置中启用循环，不修改 YAML；输出和
CSV 会明确记录该覆盖。加 `--restart-smoke` 会在测量结束后复用同一个 StateRL
对象完成一次退出、重入和两帧新动作校验，用于检查线程、动作缓存及模型状态残留。

主要指标包括控制周期误差、RL release 间隔抖动、推理线程唤醒时间、推理 service
time、release-to-publish、publish-to-apply、action age、动作更新间隔、deadline
miss、coalesced release 和未应用动作。`action age` 从 StateRL 接收传感器快照的
release 时刻开始，到控制线程第一次使用对应动作结束，不包含传感器进入
transport 前和关节命令离开 transport 后的时间。

`--ort-spinning on|off` 显式控制 ONNX Runtime intra-op worker 的 busy-spin，默认
`on`。设为 `off` 可以减少空转占用的 CPU，但可能增加线程唤醒延迟；
它不控制 SpaceMIT EP 内部线程。stdout 与 CSV 会记录实际值。

### CI 测试

模块自带 `test.yaml`（CI 用例清单）+ `tests/`，经 SDK 根目录的 `robot-test` 运行：

```bash
scripts/test/robot-test list application/native/humanoid_common
scripts/test/robot-test run  application/native/humanoid_common --scope pr
```

PR 档含 `humanoid-common-functional`（前三个公共模块跑通离线流程，driver_runtime
验证后端解析、能力检测和 factory 分派）与
`humanoid-common-error-path`（坏/缺配置快速失败），均不依赖硬件。

## 详细使用

### 三进程架构

终端、Android App 和网页是外部客户端，不占用内部 HMI 写端；它们统一调用
`hmi_runtime` 提供的操作服务。核心进程为 driver、control 和 hmi 三个，sim2sim 模式为两个。
接口、控制权和扫码说明见 [操作服务](src/operator_service/README.md)。

语音等外部智能体通过 [MCP 客户端](clients/mcp/README.md) 调用同一个操作接口；
网页语音面板和 HTTPS 入口见 [Web 语音接入](clients/web/voice/README.md)。
两者属于可选客户端，不向 common 引入 ASR、TTS、LLM 或 omni_agent 构建依赖。
机型的人设、动作白名单、声卡和部署服务放在对应机型仓库。

```
 ┌───────────┐   HMI cmd    ┌───────────────┐   control cmd   ┌──────────────┐
 │  hmi      │ ───────────▶ │  control      │ ──────────────▶ │  driver      │
 │  _runtime │ ◀─────────── │  _runtime     │ ◀────────────── │  _runtime    │
 └───────────┘ ControlStatus│  (FSM + RL)   │   robot state   │  (MuJoCo /   │
                            └───────────────┘                 │ whole_body)  │
                                                              └──────────────┘
```

可选的大脑进程 `vla_runtime` 不在这条链路上：它订阅 driver 的相机流和 control 侧规划器
发布的机器人状态，把模型输出的动作段发回规划器，见[大脑进程](#大脑进程vla_runtime)。
`pico_runtime` 以同样的方式接入，输入是头显的全身追踪，见[PICO 全身遥操](#pico-全身遥操pico_runtime)。

### Driver backend

机型 YAML 通过以下字段选择 driver：

```yaml
driver:
  backend: mujoco       # 或 whole_body
```

同一份机型 YAML 可用 `driver_runtime <config.yaml> --backend mujoco` 显式切换仿真，
或用 `--backend whole_body` 选择实机。覆盖只影响该进程，既不重写 YAML，
也不覆盖策略、FSM 或硬件安全配置；日志记录实际选择的后端。
重复、缺值或未知参数在设备初始化前拒绝。

在 x86_64 PC 上运行 MuJoCo 时，若机型配置通过 `robot_base.threads.driver_main`
的 `cpu_id` 或单元素 `cpu_affinity` 绑定单核，驱动会沿用进程启动时允许的 CPU 范围，
让物理线程和窗口渲染线程可以分核运行。显式指定的多核列表仍生效。
需要限制 PC 仿真用核时，可通过 `taskset` 启动默认配置。K3 和 `whole_body` 后端
仍使用机型配置的绑核策略。

whole_body 设备初始化失败（`WHOLE_BODY_ERR_DEVICE`）、尚未进入命令循环时，driver 返回退出码 `75`
（启动设备暂不可用）。机型启动器可在有限时间内重建本次启动的进程来重试初始化。
机型启用 whole_body 的 `communication_tolerance_s` 后，窗口内的收发迟滞返回
`WHOLE_BODY_RETRY`：driver 保持正常循环、不锁存故障、不要求 POWER_OFF，不进入
100 ms 退避。反馈等待时发布保留原时间戳的最后有效状态，whole_body 保持上一组
电机目标；恢复后继续接受最新命令。control 的状态推进超时仍独立生效，需与机型
容错窗口对齐。
超出窗口或硬件错误会锁存故障、保持失能，driver/control/HMI 不因电机事务超时而退出。
失能发送仍失败时每 100 ms 重试；发送恢复后按正常周期读取新反馈。等待期间继续
上报故障、消费并丢弃旧运动命令，不把缓存状态标为新反馈。通信恢复后只接受
POWER_OFF，随后由 control 的人工故障确认流程解除锁存，不自动回到 RL。
无效配置、状态发布失败等不可恢复错误仍退出；机型服务可重启进程，但必须重新
进入 POWER_OFF，不恢复旧控制权或运动指令。
control 确认设备时间连续推进后，记录一次 `driver state stream ready`。
启动器可通过 `HUMANOID_STARTUP_READY_FD` 传入继承的可写管道描述符（≥3）；
control 就绪时向该非阻塞管道写入一次 `ready\n` 并关闭描述符。
该通知不受日志等级、控制台开关或文件缓冲影响。
HMI 的 `online=1` 仅表示 HMI 与 control 连通，不能作为硬件就绪的依据。
后台日志线程逐条刷新控制台事件，确保输出重定向到文件时，就绪消息也立即可见；
刷新仍在后台执行，不把终端阻塞带回控制线程。

省略 `driver.backend` 时默认选择 `mujoco`。`driver_runtime` 只负责 transport、信号和
backend 生命周期；MuJoCo 与整机硬件细节分别封装在私有 adapter 中，不进入 common
公共 API。选择了当前构建未包含的 backend 时，进程会在启动阶段明确失败。
构建 MuJoCo 后端前，先更新并编译 `components/simulation/mujoco`，再编译本包。
即使机型未配置灵巧手，驱动也需要支持附属执行器和工具换装的 `mujoco_sim` 头文件和库。

`RobotData` 在原位置/速度基础上携带关节力矩、温度、错误码和 IMU 加速度；
`ControlCmd` 携带执行器模式及位置、速度、力矩、KP/KD 命令。力矩向量为空时
按全零处理。SHM/UDP/DDS 使用同一版二进制协议，协议版本不匹配会拒绝数据包，
不会静默按旧布局解析。

身体 `num_dof` 个关节之外的关节（灵巧手、夹爪等）称为附属关节，在机型 YAML 的
`robot_base.auxiliary_joints` 中按名字声明，最多 32 个。`RobotData.aux_joint_pos /
aux_joint_vel` 回传它们的位置和速度，`ControlCmd.aux_target_pos` 下发目标位置，
顺序都与声明一致。未声明时这几个向量为空，状态包和控制包里的附属关节数为 0。
MuJoCo 按 `names` 查找附属执行器。支持动态换装的场景在收到整组目标后装上工具，
收到空目标后待接触解除再卸下。工具未装上时没有附属关节反馈。固定模型收到空目标时保留已有目标，
模型中完全没有附属执行器时忽略这些目标。`whole_body` 后端不支持附属关节。
RL 状态下的目标来自策略适配器：规划器发布的隐变量段带附属关节目标时，跟踪策略按行
取出并下发，规划器停止后附属关节回到 `default_pos`；其余状态不下发附属关节目标。

场景可以在自己的 XML 里声明一个按关节开度判定的任务，MuJoCo 后端在仿真过程中
观察它并记录结果，不参与控制：

```xml
<custom>
  <text name="scene_task" data="open the fridge door in front of you"/>  <!-- 任务描述 -->
  <text name="scene_task_joint" data="fridge_door_joint"/>               <!-- 被观察的关节 -->
  <text name="scene_task_condition" data="at_least"/>     <!-- at_least（默认）或 at_most -->
  <numeric name="scene_task_success" data="0 1.5708 0.5 1"/>
</custom>
```

`scene_task_success` 的四个数依次是关节完全关闭和完全打开时的位置、判定用的开度
和需要保持的时间 (s)。开度为 `(关节位置 − 关闭位置) / (打开位置 − 关闭位置)`，
限制在 0 到 1 之间；`at_least` 表示开度不低于判定值，`at_most` 表示不高于判定值，
条件连续保持到规定时间即判定完成，之后不再撤销，仿真重置后重新开始判定。启动时
`events.log` 记录一行任务说明，完成时再记录一行；`sim_scene_task.csv` 每 0.1 s 仿真
时间记录一行关节位置、开度、已保持的时间和是否完成。场景没有声明任务时不产生
这些记录；声明不完整或关节不存在时记录一条错误并停止观察。在仿真窗口里切换场景后按
新场景的声明重新判定。与仿真相机流一样只在 x86_64 的 MuJoCo 后端提供。

每个 backend 在 `RobotData.environment` 中上报所处的运行环境：MuJoCo 为仿真，
`whole_body` 为实机。control 把它随 `ControlStatus` 回传给操作服务，并据此执行
策略、动作和规划器的 `enabled_in` 限制，见
[运行环境与可用策略](#运行环境与可用策略)。

driver 通过 `TransportBaseV2` 在机器人状态旁路发送硬件或仿真 backend 故障。control 会锁存
driver、传输、安全监控和策略故障，阻止重新上电并通过 v2 状态旁路回传给 HMI；故障
条件消失后，仍需先回到 `POWER_OFF`，再在 HMI 按 `x` 确认。活动故障不能确认，同一
故障再次发生时会生成新的故障事件并重新进入 SAFETY。
电机、IMU、whole_body 或 transport 反馈失效时 SAFETY 立即保持失能，不使用冻结状态
继续渐退；只有反馈仍有效的策略故障和姿态/角速度超限才执行配置的受控卸力。
control 启动时先确认 driver 状态的设备时间在允许的包间隔内递增；在此之前保持
POWER_OFF，不转发 HMI 上电命令，也不启动运行期 `driver_state_timeout_s` 看门狗。
从首个无故障状态包起，确认过程最多等待 `behavior_manager.safety.driver_startup_timeout_s`
（默认 1.5 s，且不小于运行期阈值）；永久停流或时间戳冻结会报超时并保留锁存。
启动中的真实 driver 故障仍会传到 HMI；状态流就绪后按运行期阈值保护。

### 实时线程配置

实时循环复用关节、观测、动作与驱动状态缓冲，控制线程以 try-lock 交接推理数据，
不会等待被抢占的推理线程释放锁；等待期间仍执行动作有效期检查。
线程可配置 `lock_memory: true`，启动时预触页并锁定已用内存，需服务设置
`LimitMEMLOCK=infinity`。该选项默认关闭。

### Runtime 日志

三个进程都可以把运行日志写入磁盘，在机型 YAML 中按需启用：

```yaml
logging:
  level: debug
  directory: "../../../../log/humanoid"  # 相对当前机型 YAML
  console:
    enabled: true
  file:
    enabled: true
    max_size_mb: 32
    max_files: 3
  queue_capacity: 8192
  artifacts:
    - "config/hardware.yaml"
    - "policy/policy.onnx"
  telemetry:
    enabled: true
    rate_hz: 20
    control_rate_hz: 50
    hardware_rate_hz: 100
    timing_window_s: 5
  driver_monitor:
    enabled: true
    rate_hz: 2
```

未配置时不写磁盘。启用后，每个 runtime 建立独立 session 目录：
`events.log` 记录生命周期、FSM、策略和错误；`driver_timing.csv` 和
`control_timing.csv` 记录周期、迟到和跳周期统计；`driver_motor.csv`、
`driver_joint.csv`、`driver_imu.csv`、`driver_coupling.csv` 分别记录物理电机命令与
反馈、统一关节反馈、IMU 接收质量和耦合机构数值状态；`control_trace.csv` 和
`control_joint.csv` 记录控制状态及最终关节目标/反馈。driver 的状态带附属关节时，
`control_aux_joint.csv` 另记录每个附属关节的位置、速度和目标位置；命令不带附属关节
目标的帧目标列为空。`control_rate_hz` 和
`hardware_rate_hz` 可分别提高控制与实机硬件诊断采样率，未配置时继承 `rate_hz`。
driver/control 的固定屏显示只在交互终端启用，由后台最新快照线程刷新；重定向到
文件时不写入周期性 ANSI 屏幕内容。`runtime_logging::Log` 的控制台输出和落盘
都经有界后台队列，慢终端或文件写入不在调用线程执行；队列满时丢弃日志并记录数量。
结构化故障仍经 transport 传递，不依赖日志是否写出。

日志、资产校验、最新快照以及异步策略准备线程使用普通调度，并恢复进程启动时的
CPU 集合，不继承 control/driver 的实时优先级或单核绑定。`ThreadLoop::Apply()`
实际设置 `other`，并报告 requested/actual 调度、优先级和 CPU 集合；设置失败仍会
输出错误及实际状态。机型的 FIFO/绑核参数保存在机型 YAML，不在 common 硬编码。
初始模型、通信和辅助线程先在普通调度下初始化，完成后才对 control 主循环应用
实时调度，避免模型工作线程继承同一单核 FIFO 后被初始化线程的忙等待饿死。

whole_body 硬件后端的 CSV 格式化和终端显示也在后台执行；控制线程只复制一份
固定大小的诊断快照，保留采集时刻的 `wall_time_s`。快照队列只保留最新一份，
不能锁定时直接丢弃，绝不排队等待打印。`driver_timing.csv` 的
`telemetry_dropped` / `telemetry_failed` 记录累计快照丢弃数及后台异常状态，
与日志落盘队列的丢弃统计分开。退出时回收后台线程。
`driver_bus.csv` 按 `hardware_rate_hz` 每条总线一行，记录累计收发字节、有效帧、
CRC/解码/重同步错误、未知 ID、读写/poll 错误及超时；同时保留最近失败事务的
耗时、截止时间超出量、接收/发送情况、缺失反馈 ID 位图和 errno。控制线程仅在
采样时复制计数，CSV 格式化和落盘在后台线程完成。这些计数只用于诊断，不参与控制决策。
`read_mean_ms/read_max_ms` 是外设读取加关节映射耗时，
`work_mean_ms/work_max_ms` 是循环主体耗时（不含主动休眠），用于定位周期超期。

`metadata.json` 记录启动配置、common 构建版本和工作区状态。配置中的
`logging.artifacts` 以及运行期加载的硬件配置、仿真模型、策略模型和参考动作会登记到
`artifacts.csv`；文件大小和 SHA256 由日志线程异步计算。CSV 写入前会检查表头、列数
和同一流的表头一致性，格式错误只写入 `events.log`，不会污染数据文件。资产哈希使用
独立后台队列，不会阻塞控制循环或 CSV 落盘线程。

启用 telemetry 后，`policy_enabled: true` 可独立开启策略诊断；未填写时只在
`level: debug` 下开启。StateRL 按每次实际推理采样
`control_policy_<策略名>.csv`。每行包含组装观测、ONNX 原始 action、策略执行器完成
裁剪/平滑后的 action，以及 policy adapter 处理后最终用于关节映射的 action；同时记录
推理发布时序和动作被控制线程采用后的最终关节目标。采样不受 `telemetry.rate_hz`
降采样；下面的黑匣子配置决定全量样本留在内存还是持续写盘。

每次推理在 `result` 列标记为 `published` 或 `inference_timeout`。超时动作不会发布，
也不会产生对应的 apply 行；该行的 `action_published_time_s`、
`finish_to_publish_ms`、`release_to_publish_ms` 为 `nan`。统计已发布动作时应筛选
`result=published`。

CSV 还记录 `release_to_finish_ms`、`inference_deadline_ms`、传感器快照
`snapshot_ms`、参考输入准备 `prepare_inputs_ms`、观测组装 `assemble_obs_ms`、
执行器调用 `policy_infer_ms`、后处理 `postprocess_ms`，以及交互动作和请求状态。
阶段耗时按经过时间统计，包含线程等待；`policy_infer_ms` 包含 PolicyExecutor 的
输入输出处理，并非纯 ONNX Run。`inference_thread_cpu_ms` 仅统计推理线程自身的
CPU 时间，不包含 ONNX/EP 工作线程。超时原因也会写入 `events.log`，不依赖
debug 或 telemetry 开关。

可选的长时间运行配置（未启用时连续写入 CSV）：

```yaml
logging:
  level: info
  queue_capacity: 8192
  queue_memory_mb: 16
  storage: {max_total_mb: 4096, min_free_mb: 5120}
  blackbox:
    enabled: true
    pre_trigger_s: 30
    post_trigger_s: 10
    cooldown_s: 60
    max_memory_mb: 64
  telemetry:
    enabled: true
    policy_enabled: true
    idle_rate_hz: 1
    continuous_rate_hz: 2
    control_rate_hz: 50
    hardware_rate_hz: 100
```

- 正常期间按 `continuous_rate_hz` 写概览，各流的完整采样保留在后台内存环中。
  POWER_OFF 的 control、实机 driver 诊断采样降到 `idle_rate_hz`，不改变控制周期、
  电机总线频率或 IMU 读取。故障片段采集期间即使掉电，也按正常诊断频率采集。
- 错误事件及 whole_body 的通信重试触发前后片段，三个进程通过同一 boot ID、
  单调时钟和 incident ID 关联。`incident_*/trigger.json` 记录实际保留时长，
  `.complete` 表示片段关闭。连续故障合并，冷却时间内不重复生成海量片段。
  冷却只约束警告级触发：ERROR 级事件（如故障锁存）在冷却期内仍会新建片段，
  录制中再出现 ERROR 则把结束时间顺延一个 `post_trigger_s`（单个片段最长 120 秒），
  顺延记录在 `incident_*/extensions.jsonl`，`trigger.json` 的 `fatal` 标明由 ERROR 触发。
  多进程共享同一片段标识；任一进程出现 ERROR 时同步更新故障原因和录制起点，
  各进程从该故障时刻计算完整的后续录制窗口。
  这是进程内存缓存；突然掉电/进程崩溃之前未触发落盘的高频数据不会自动恢复。
- control 和 StateRL 的大行 CSV 使用预分配快照队列，生产者只复制固定容量数据、
  `try_lock` 失败即丢弃日志，不等待后台。策略快照上限 8192 维观测/128 维动作；
  超出只禁用该策略 trace 并告警，不影响推理。control 关节快照上限 128 轴。
  `logger_health.json` 每 5 秒更新队列/格式化丢弃数、I/O 错误、存储抑制数和内存环用量；
  driver 诊断快照的丢弃数在 `driver_timing.csv`。
- 队列同时限制条数与估算字节数；每进程缓存最多 `max_memory_mb` 的记录载荷，
  先达到时间或内存上限就淘汰最旧记录。因此高维模型可能不足完整 30 秒，实际时长
  以 trigger 元数据为准；容量不是整个进程的 RSS 上限。
- 总量按同一日志根目录和 `robot_base.name` 汇总。优先删除带本机型元数据、
  未持有 `.active.lock` 的旧 session，以及本进程已关闭的旧片段；不删除活跃
  session、不跟随符号链接。后台按秒/每 MiB 检查并预留余量，不是文件系统硬配额。
  活跃文件自身轮转；额度或剩余空间不足时停止大流写入，小事件使用有限保留余量。
  满盘、目录不可写、格式化异常只降级日志，不触发 FSM 故障或改变电机命令。
  文件打开/写入失败会在后台限速重试，空间恢复后可续写，不要求重启控制程序。
- 启动器可调用 `humanoid_logs.py prepare/sink`，为控制台输出设置轮转和写盘失败处理。
  `prepare` 无法创建磁盘日志时回退到 `/dev/shm/humanoid-logs-<uid>`
  （128 MiB 配额、16 MiB 空间余量，重启即丢失）；`sink` 持续排空输入，写盘失败时丢弃输出。
  此功能需要启动器调用，单独配置 logging YAML 不会启用。

故障黑匣子在触发后立即 fsync 前段数据，录制中每秒落盘一次；结束时所有文件和目录
同步成功才写入 `.complete`，其中 `durable=1` 表示已完成落盘。掉电前尚未结束的
片段没有完成标记，但已经同步的前段数据仍可读取。
`control_inference_progress_<policy>.csv` 单独记录唤醒、观测、模型、发布与应用阶段，
附线程 CPU 时间、缺页和主动/被动切换计数，未返回的推理也能留下开始记录。
实时线程只采集数值并尝试写预分配队列；格式化、文件写入和 fsync 全在后台。
普通快照竞争或队列满时丢弃并统计；故障事件另有 8 个预分配备用槽保存触发原因，
备用槽也满时仍保留黑匣子触发请求，不用磁盘写入反压控制循环。

主动保存接下来 20 秒高频数据、或者导出日志压缩包：

```bash
humanoid_logs.py capture --config robot.yaml --seconds 20 --reason manual-check
humanoid_logs.py export --config robot.yaml --output output/robot-diagnostics.tar.gz
```

手动片段仍遵循冷却/合并规则，最大后段 120 秒；命令仅请求日志、不发送运动命令。
导出使用 gzip，包含事件、CSV、版本/模型哈希和文件 SHA256 清单；不拷贝模型，
不读取设备、不打包 FIFO/符号链接、不强制停止服务。默认最大原始数据 4096 MiB，
优先取最近文件，未纳入的文件列在 `manifest.json.omitted`。输出须在日志目录外。
使用 RAM 回退目录时，给工具同样设置 `HUMANOID_LOG_DIRECTORY`。

### 执行器模式

`ControlMode` 和 `ActuationMode` 是两个正交的语义层：

- `ControlMode` 表示 `POWER_OFF/DAMP/HOME/ZERO/RL/SAFETY` 行为与安全状态。
- `ActuationMode` 表示整条命令中哪些字段是执行器的主目标。

| `ActuationMode` | 命令语义 |
| --- | --- |
| `HYBRID` | 阻抗控制：`kp * (target_pos - q) + kd * (target_vel - dq) + target_torque`，其中 `target_torque` 是前馈项 |
| `POSITION` | 位置闭环，`target_pos` 为主目标 |
| `VELOCITY` | 速度闭环，`target_vel` 为主目标 |
| `TORQUE` | 力矩控制，`target_torque` 是直接目标力矩 |

FSM 和内置 RL 策略均输出 `HYBRID`，前馈力矩默认为零。whole_body backend 将该模式
映射到 motor 组件；MuJoCo backend 只接受 `HYBRID/POSITION`，不支持非零前馈力矩，
传入时会报错。

### PD 增益数据流

kp/kd 在不同阶段由不同来源提供，配置上分散在两个 yaml 节点：

- **MuJoCo 启动期**：MuJoCo backend 读取 `robot_base.kp/kd/default_joint_pos`，作为仿真的初始 PD 增益与默认站立姿态。
- **HOME 阶段**：从当前实机关节位置先平滑建立增益，再恢复到 `robot_base.default_joint_pos`；可用 `behavior_manager.home` 配置时长和 kp/kd。
- **RL 控制期**：进入 RL 状态后，control 端每帧通过 `ControlCmd.kp/kd` 下发 `rl_policy.onnx_infer.policies.<name>.kp/kd`，driver backend 转发给执行组件。
- **ZERO/DAMP 阶段**：ZERO 优先用当前策略的可选 `zero_target_pos`，未配置时用 `rl_default_pos`；满足 `behavior_manager.zero` 的关节收敛条件后才允许进入 RL。DAMP 使用 `behavior_manager.damp_kd`。

HOME → ZERO 的位置插值从 HOME 最后一帧目标开始，保留受载状态下的位置误差，
不将目标重置成实际反馈角度。没有有效的已使能目标时，才从关节反馈开始插值。

### 策略切换结果

运行中切换由策略的 `switch_group` 显式启用：同组策略可在 RL 中请求切换。
控制器先将速度降至零，等待当前 adapter 返回站立且无动作占用，再接入后台
准备好的新策略；模型加载、旧推理线程回收不在控制循环中执行。
未填写分组的策略只能在 POWER_OFF/DAMP 选择。`display_name` 用于 Web/TUI
显示，不改变内部策略键名；可选范围仍由 `policy_names` 限定。

HMI 的策略列表来自 YAML，不表示对应的模型和参考动作文件已经存在。
在 POWER_OFF / DAMP 选择策略时，`Command.policy_request_sequence` 标识一次请求；
Control 通过 `ControlStatus.policy_switch` 返回原请求序号、策略名及
`PREPARING / READY / FAILED / REJECTED`。序号为零表示调用方不跟踪请求结果。
HMI 只接受匹配当前请求的结果，同名策略重试使用新序号。

加载失败保留原策略，立即显示错误并解除 HMI 的等待，不锁存为整机故障。
尚未完成加载时，HOME 仍由 behavior_manager 的准备就绪条件保护。
`f` 掉电请求不受策略等待阻挡；它清除 HMI 待确认请求，但不阻塞等待后台加载线程退出。
前置策略已准备时可以返回 READY，此时实际运行策略名仍由 `active_policy` 表示，
不把“已选择目标动作”混同于“目标动作已开始”。

固定布局协议版本为 v10，`Command / ControlStatus` 的 C++ 布局包含策略切换状态、
运行环境以及规划器的请求和状态，`RobotData / ControlCmd` 的布局包含附属关节、外部关节接管和执行端任务。启动方式使用命令 6（悬挂）、7（坐姿），命令 8 单独请求返座。
状态包的准备标志字节低三位依次表示 ZERO 就绪、坐姿流程、当前坐姿操作就绪。
坐姿启动时，`seat_ready` 在掉电阶段表示可进入阻尼，在阻尼阶段表示可坐姿复位，坐稳后表示可起身。ZERO 或 RL 中该标志表示可请求返座。
坐姿上电、复位、起身使用控制器发布的状态包序号区分新请求与迟到的重发。HMI 心跳复用请求序号，取消后发送带序号的松键通知。操作服务重启后沿用控制端序号。设备反馈未更新或有未处理的故障时，不报告坐姿就绪。
driver、control、HMI 和其他使用这些结构的程序须用同一版本编译，升级后一起重启。

### 运行环境与可用策略

策略、动作和规划器可用 `enabled_in` 声明可用的运行环境，取值为 `sim`、`real` 的列表；
省略表示两种环境都可用。

```yaml
rl_policy:
  onnx_infer:
    policies:
      dance_mode:
        enabled_in: [sim]          # 只在仿真后端可选

motion_actions:                    # 策略的动作目录
  actions:
    high_kick:
      enabled_in: [sim]            # 目录中的单个动作

motion_planners:
  text_to_motion:
    enabled_in: [sim]              # 规划器
```

- 环境由 driver 后端上报，不由启动参数或 HMI 指定；control 收到首个状态包之前环境
  未知，此时只放行未加限制的条目。
- control 拒绝选择当前环境未启用的策略；已选中的策略未启用时拒绝从 ZERO 进入 RL，
  并在 `events.log` 记录 `RL entry blocked`。未启用的动作和规划器请求被拒绝并返回原因。
- 操作服务按回传的环境过滤目录，终端、网页和 MCP 不列出未启用的条目，手柄等客户端
  对未启用条目的请求返回 `unavailable`；环境变化时目录版本号更新，客户端重新读取。
- 经 `return_policy`、`prerequisite` 或 `policy_actions` 自动到达的策略，其 `enabled_in`
  须覆盖来源策略或动作的环境，否则配置加载失败。

### 参考动作规划器

跟踪类策略（SONIC、SuperMimic）可以由规划器提供参考动作：实时规划器把遥控速度指令
转换成参考（模型推理，或在已登记的参考动作之间做决策），离线规划器按任务描述生成
一段动作。规划器类型在 common 中注册，机型 YAML 在 `motion_planners` 下登记并由
跟踪策略的 `policy_adapter.planners` 引用；进入 RL 后由操作端选择启动，停止后回到
待命参考，不切换策略、不重置观测历史。

```yaml
motion_planners:
  sonic_planner:
    display_name: SONIC 规划行走
    type: sonic_planner
    category: realtime
    command:
      limits: {min_vx: -0.3, max_vx: 0.8, max_vy: 0.5, max_wz: 0.8}
    model_path: policy/sonic/planner/planner.onnx

rl_policy:
  onnx_infer:
    policies:
      sonic:
        policy_adapter:
          type: sonic
          catalog: sonic_actions
          planners: [sonic_planner]
```

规划器的一次发布可以是显式轨迹、动作目录里的动作名，或直接给跟踪策略解码器的
隐变量段（可带同步的附属关节目标）。

规划器加载、预热和离线生成期间机器人保持待命，操作端显示阶段和进度；运行期间显示
规划耗时和频率，速度指令的范围和档位取该规划器的 `command` 配置。规划器失败时参考
回到待命并显示原因，RL 继续运行。规划器占用参考期间不能播放目录动作，目录动作播放
期间不能启动规划器。

类别、登记字段、运行阶段、新增规划器类型和让新的跟踪策略接入规划器的方法见
[`src/behavior_manager/motion_planner/README.md`](src/behavior_manager/motion_planner/README.md)。

### 大脑进程（vla_runtime）

[`runtime/brain`](src/runtime/brain/brain_runtime.cpp) 负责进程启动和退出。
[`brain_service`](src/brain_service) 管理会话，按名称选择算法。`vla/` 实现视觉语言动作推理，
`link/` 与控制进程的 [`brain` 规划器](src/behavior_manager/motion_planner/brain_planner.cpp)
交换机器人状态和运动参考。规划器将参考交给当前跟踪策略。

下列扩展入口相互独立，新增实现随对应的 CMake 目标一起编译。推理线程只调用已绑定的回调。

| 要更换的部分 | 扩展入口 | 约定 |
| --- | --- | --- |
| 大脑算法 | [Source](src/brain_service/source.h) 和 `RegisterSource` | 工厂读取算法自己的配置，`Predict` 读取当前指令的状态历史，返回观测时刻与参考。无结果时返回 `nullopt` |
| 参考格式 | [Register<T>](src/behavior_manager/motion_planner/reference/reference.h) | 两端链接同一类型定义，提供版本标识、校验、时效和编解码。改用新的 VLA 输出格式时通过 `RegisterOutput` 登记字段映射 |
| 跟踪策略 | [RegisterAdapter](src/behavior_manager/policy_adapter/policy_adapter.h) 和 [Bind<T>](src/behavior_manager/motion_planner/planner_binding.h) | 只需注册工厂，专有配置回调可选。构造 `PlannerBinding` 前绑定支持的参考类型 |
| 传输方式 | [RegisterTransport](src/brain_service/link/channel.h) | 提供单向发布和订阅的构造函数，双方的 `transport` 默认为 `zmq` |

[Session](src/brain_service/session.cpp) 负责状态历史、指令切换、请求间隔和结果发布。
只使用本体状态的算法可设置 `HUMANOID_ENABLE_BRAIN=ON`、`HUMANOID_ENABLE_PERCEPTION=OFF`。
将算法注册源文件与 `brain_main` 目标链接即可复用同一入口。只链接一个算法时可以省略
`brain_runtime.source`。线程配置取 `robot_base.threads.<算法名>_main`。
[VLA 实现](src/brain_service/vla/vla_bridge.cpp) 另需感知模块，自行处理相机配对、模型、回放参数和配对日志。

[独立扩展示例](example/runtime/test_reference_extension.cpp) 只读关节状态，通过测试专用的
`test/target/v1` 传一个标量。跟踪器在 `PrepareInputs()` 推进规划器，通过 `OnAction()` 输出结果。
测试覆盖参考不兼容、持续目标、限时目标、换指令、超时和退出。参考含义不同时仍需转换或适配跟踪器。

共用机型 YAML 时，可用 `brain_runtime.planner` 指向 `motion_planners` 下的条目。
`SessionConfig::FromYaml` 检查两端的参考类型和传输方式。分开配置时可省略此项。
运行中，规划器随状态发出参考类型和跟踪器在 `Bind<T>` 中声明的参数。
大脑在首次推理前核对类型和双方都声明的参数，冲突时通过原动作通道返回原因。
没有声明的参数在使用参考时校验。两端地址错误或网络不通时按超时处理。

以下是随 SDK 提供的 VLA 配置。`latent/v1` 使用 `action_chunk` 消息头和二进制布局，
其他参考格式在消息头中写入 `reference_type` 和独立的 `metadata`，由注册的编解码器处理负载。

```text
driver_runtime ── 相机流 ──────────────────────────────┐
     │  ▲                                              ▼
 机器人状态  控制指令（含附属关节目标）              vla_runtime
     ▼  │                                           │  ▲
control_runtime ─ StateRL ─ 跟踪策略 ◄─ 隐变量段 ─ brain 规划器
                                         动作段 ◄───┘  └──► 机器人状态、任务指令
```

三条数据流都是单向的发布/订阅通道，消息为 JSON 头加二进制负载，任何一端可以单独重启：

| 数据流 | 发布端 | 内容 | 格式 |
| --- | --- | --- | --- |
| 相机流 | driver 的 MuJoCo 后端（`simulation.mujoco.cameras`） | RGB 帧和采集时刻 | `src/perception/rgb/camera_stream.h` |
| 机器人状态 | `brain` 规划器，运行期间每个 RL 步一条 | 关节、附属关节、基座姿态、状态时间、任务指令、是否在等待动作段 | `src/brain_service/link/brain_link.h` |
| 动作段 | `vla_runtime` | 隐变量和附属关节目标各若干行、观测采集时刻、推理耗时 | `src/brain_service/link/brain_link.h` |

相机帧和机器人状态带同一个时钟域的时间（仿真为仿真时间）。`vla_runtime` 取最新一帧，
在收到的状态里找时间最近的一条配对，相差超过 `pair_tolerance` 的帧不用；动作段的第 0 行
对应这一帧的采集时刻。同一时刻只有一次推理，上一次结束后隔 `request_gap` 再开始下一次。
规划器未运行、等待指令、正在交还参考，或超过 `state_timeout` 没有新状态时不推理。
切换会话或指令时清空配对缓存，丢弃早于这条指令首个状态的图像。迟到的旧动作段由规划器丢弃。

```yaml
brain_runtime:
  source: vla
  planner: vla            # 对应 motion_planners.vla，可选
vla_runtime:
  reference_type: latent/v1
  camera:
    endpoint: "tcp://127.0.0.1:5580"       # 相机流地址（连接）
    model_input: ego_view                  # 该相机在模型输入里的名字
  state_endpoint: "tcp://127.0.0.1:5581"   # 规划器发布机器人状态的地址（连接）
  action_endpoint: "tcp://*:5582"          # 动作段发布地址（绑定）
  request_gap: 0.2        # 上一次推理结束到下一次开始的间隔 (s)，默认 0.2
  pair_tolerance: 0.05    # 相机帧与配对状态的最大时间差 (s)，默认 0.05
  state_timeout: 1.0      # 多久没有新状态就停止推理 (s)，默认 1.0
  model:                  # 交给 VLA 推理库的参数；相对路径按 robot_base.robot_dir 解析
    backend: gr00t_n17
    assets: policy/gr00t_n17/model.gguf
    auxiliary: policy/gr00t_n17/mmproj.gguf
  state:                  # 模型的各组状态输入取自机器人状态的哪一部分
    - {name: left_arm, source: joint_pos, indices: [15, 16, 17, 18, 19, 20, 21]}
    - {name: left_hand, source: aux_joint_pos, indices: [0, 1, 2, 3, 4, 5, 6]}
    - {name: projected_gravity, source: projected_gravity}
  action:
    fps: 50               # 动作段的行频 (Hz)，默认 50
    latent: {field: motion_token, space: sonic_v1_1, dim: 64}   # dim 可选，声明后校验模型每行宽度
    auxiliary:            # 可选：输出字段的各通道对应哪些附属关节，须把全部附属关节各覆盖一次
      - {field: left_hand_joints, joints: [0, 1, 2, 3, 4, 5, 6]}
      - {field: right_hand_joints, joints: [7, 8, 9, 10, 11, 12, 13]}
```

`state` 的 `source` 取 `joint_pos`（身体关节位置，`indices` 为 `RobotData::joint_pos` 的
序号）、`aux_joint_pos`（附属关节位置，序号同 `robot_base.auxiliary_joints.names`）或
`projected_gravity`（基座坐标系下的重力方向，3 维）。模型的分组名、输出字段名和关节
对应关系都在机型 YAML 里，common 不含任何机型或模型的常数。

control 侧在 `motion_planners` 登记一个 `brain` 规划器，两端配置相同的 `reference_type`。将规划器名写入跟踪策略的
`policy_adapter.planners`；跟踪策略须声明相同的隐变量空间（SONIC 为 `encoder.latent_space`）。
开启 `command.instruction_mode` 后，网页提供独立的移动操作入口。空参数进入待命或停止当前指令，
非空参数只接受预设键。退出规划器或释放控制权后交还参考。
仿真可通过[操作服务](src/operator_service/README.md)接入板端按住说话，网页将转写结果与预设显示名和
`aliases` 整句匹配，复用按钮的预设键。语音组件无需链接到运控进程。
字段和收段规则见
[`motion_planner/README.md`](src/behavior_manager/motion_planner/README.md#大脑规划器-brain)。

```bash
vla_runtime <config.yaml>                                    # 加载模型推理
vla_runtime <config.yaml> --replay chunks.npz --replay-latency 400   # 回放记录的动作段
```

- 在 K3 上先按 `components/model_zoo/vla/README.md` 准备配套的 MTMD 依赖，在该目录
  `mm` 后再编译本包。`model.assets` 和 `model.auxiliary` 分别指向同一模型包的两个
  GGUF 文件。启动时检查两个路径，模型内容和配对由推理库校验。x86_64 或未链接推理库时使用回放。
- 需要提前初始化推理内核时，可在 `vla_runtime.model` 下配置
  `warmup: {width: 320, height: 240, instruction: "stand still"}`，尺寸与模型的相机输入一致。
  发布通道建立前会用全黑 RGB 帧、直立基座和全零关节做一次推理，校验输出后丢弃。
  预热失败会终止启动。没有该配置或指定 `--replay` 时跳过预热。
- `--replay` 不加载模型：按顺序发布 NPZ 文件里的动作段，每个数组是一个输出字段，形状
  `[段数, 步数, 通道数]`、float32；`--replay-latency` 给出每段的耗时 (ms)。用完后进程退出。
  用于在没有推理硬件的机器上走通 相机流 → 配对 → 动作段 → 规划器 → 跟踪策略。
- `vla_runtime` 与三个核心进程只通过上述地址连接，可以运行在另一台机器上；跨机时把
  三个地址改成对端的 IP。主线程的调度和绑核取 `robot_base.threads.vla_main`（可选）。
- 每发布一段在 `vla_chunks.csv` 记录帧时间、配对的状态时间、推理耗时和步数；推理失败
  记录警告并等待 `request_gap` 后继续。

### PICO 全身遥操（pico_runtime）

`pico_runtime` 是[大脑进程](#大脑进程vla_runtime)的另一个算法，源码在
[`brain_service/pico`](src/brain_service/pico)。它把 PICO 头显的全身追踪整理成
[人体姿态窗口](src/behavior_manager/motion_planner/README.md#人体姿态窗口) `smpl_window/v1`，
经 `brain` 规划器交给 SONIC 编码器的 SMPL 分支，机器人跟随操作者的全身动作，不需要先重定向。
构建由 `HUMANOID_ENABLE_BRAIN` 控制，不依赖感知模块。

```text
PICO 头显 ─┬─ TCP 63901（--listen）─────────────────┐
           └─ XRoboToolkit 服务 ─ 厂商 SDK（默认）─┴──► pico_runtime
                                                                  │  ▲
                                                     人体姿态窗口 │  │ 机器人状态
                                                                  ▼  │
driver_runtime ◄──► control_runtime ─ StateRL ─ SONIC ◄──── brain 规划器
```

| 环节 | 处理 |
| --- | --- |
| 接收 | 头部、两个手柄和 24 个身体关节都在追踪中的帧才使用，其余的帧丢弃并在日志中说明原因 |
| 滤波和对时 | 关节朝向和盆骨位置做一欧元滤波；头显时钟换算到本机时钟，去掉网络到达的抖动 |
| 骨架 | 用关节朝向和 SMPL 静止骨架重建关节位置，与操作者的身高和肢长无关 |
| 标定 | 操作者站直半秒后开始跟踪，以当时的朝向为正前方，对应机器人当时的朝向。重新启动规划器、头显重连或明确报告追踪丢失后重新标定。重复的设备上线通知不影响标定 |
| 取窗口 | 每收到一条机器人状态取一个窗口，最新一帧滞后 20 ms |
| 中断 | 头显报告追踪丢失、应用不在前台或断开时立即停止发布；没有收到新数据或姿态不再变化时，100 ms 后停止。规划器随后按 `hold_timeout` 退出 |
| 步幅 | 可选。后退和侧移时按 `stride_gain` 放大脚步，站立和前进不受影响 |
| 停止 | 操作者同时按下两个手柄的 A、B、X、Y 时结束本轮遥操，机器人回到 SONIC 的待命站立 |

```yaml
brain_runtime:
  source: pico
  planner: pico_teleop    # 对应 motion_planners.pico_teleop，可选
pico_runtime:
  reference_type: smpl_window/v1
  state_endpoint: "tcp://127.0.0.1:5585"   # 规划器发布机器人状态的地址（连接）
  action_endpoint: "tcp://*:5586"          # 窗口发布地址（绑定）
  request_gap: 0          # 两次发布的最短间隔 (s)，默认 0，即每条机器人状态一个窗口
  state_timeout: 1.0      # 多久没有新状态就停止发布 (s)，默认 1.0
  stride_gain:            # 步幅的额外比例，0 到 1，默认 0
    back: 0.3             # 后退时的前后方向
    side: 0.5             # 侧移时的左右方向
  # sdk_library: /path/to/libPXREARobotSDK.so   # 厂商 SDK，默认在系统库路径和 XRoboToolkit 的安装目录中查找
  # device: "..."         # 头显序列号，连接多台时必填
```

control 侧在 `motion_planners` 登记一个 `reference_type` 为 `smpl_window/v1` 的 `brain` 规划器，
并写入 SONIC 策略的 `policy_adapter.planners`：

```yaml
motion_planners:
  pico_teleop:
    display_name: PICO 全身遥操
    type: brain
    reference_type: smpl_window/v1
    category: realtime
    instruction: follow                       # 必填：从操作端启动时不带指令。pico_runtime 不使用内容
    state_endpoint: "tcp://*:5585"            # 与 pico_runtime 的同名地址对应，这里绑定
    action_endpoint: "tcp://127.0.0.1:5586"   # 这里连接；pico_runtime 在另一台机器上时改成它的 IP
    first_chunk_timeout: 30                   # 留给操作员站好的时间 (s)
    hold_timeout: 0.1                         # 窗口中断多久后退出 (s)
```

要让操作员从交互动作列表启动它，再在该策略的动作目录中
加一个[由规划器执行的动作](src/behavior_manager/motion_planner/README.md#由规划器执行的动作)。

```bash
pico_runtime <config.yaml>                                   # 连接厂商服务
pico_runtime <config.yaml> --listen LOCAL_IP --peer PICO_IP  # 直接接收一台头显
pico_runtime <config.yaml> --trace session.jsonl             # 同时录制收到的帧和发布的窗口
pico_runtime <config.yaml> --replay session.jsonl            # 不连头显，回放录制
```

- `--listen` 指定运行此进程的 PC 或 K3 的本机 IPv4。没有头显连接时，每 5 秒向 UDP 29888 通告一次这个地址，
  头显应用会弹窗列出，点选后连接。没有弹窗时，在应用的 Network 栏点 `Enter` 手动填写。
  直连接收端随 `pico_bridge` 编入 `pico_runtime`，无需额外动态库、Qt 或 gRPC。
  使用 TCP 63901，不接受通配地址。请先关闭占用该端口的厂商服务。用于实机时务必加 `--peer`。
- `--peer` 可限制直连来源 IPv4，建议填写头显地址，此时也只向它通告。省略则向本机所在子网广播，允许任意来源连接。
  IP 和序列号仅作筛选，协议没有认证或加密，只在可信网络使用。
  直连一次只允许一台头显，断开后可重连。不能与 `--replay`、`--sdk` 或 YAML 的 `sdk_library` 同用。
- `--sdk` 和 `--device` 覆盖 YAML 中的 SDK 路径和设备序列号。`--device` 也适用于直连。
- 厂商的 PXREA SDK 在运行时加载，编译和回放都不需要它。SDK 随 XRoboToolkit 安装，
  受厂商条款约束，本仓库不分发。服务同一时间只接受一个订阅程序。
- 四个键按一下即生效，松开后不会自动恢复，重新启动规划器才继续跟踪。启动时四个键仍按着，本轮会立即结束。
  手柄失去追踪时四键仍然有效。按键随追踪数据传来，头显断线或应用不在前台时传不到，规划器按 `hold_timeout` 退出。
  它只结束遥操，不是急停。录制不含按键，回放时不会触发。
- 头显应用上报手柄的 `isTracked` 和 `trackingState` 时，任一手柄丢失追踪就停止发布。已发布的几版应用不上报
  这两个字段，此时手柄数据照常接受，但看不出手柄是否丢失。手柄位姿只用于录制，不参与机器人动作。
- `--replay` 只用于仿真，机器人状态不是仿真时钟就不发布。
- `--replay` 按原来的节奏播放。只有规划器运行时才录制，间隔 200 ms 以上的帧属于两次运行。规划器每次启动
  只播放其中一次，中途停止后再启动会重播这一次，播完最后一次后进程退出。
- `--trace` 不覆盖已有文件。队列写满时丢弃并计数，最后一行 `trace_summary` 给出写入和丢弃的数量。

### 策略链调度（prerequisite chain）

某些 RL 策略需要先经过另一策略热身才能稳定运行（典型：`dance` / `kungfu` 必须先用 LocoMode `stand` 站稳并预热 LSTM，否则从 PD 锁位的 ZERO 直接切动态动作会摔）。在 yaml 中给目标策略加可选 `prerequisite` 子节点即可：

```yaml
rl_policy:
  onnx_infer:
    policies:
      stand:  { ... }                          # 前置策略，正常配置
      dance:
        ...                                    # 已有字段保留
        prerequisite:
          policy: stand                        # 前置策略名
          duration: 2.0                        # 前置运行时长（秒）
```

调度流程：HMI 选择 `dance` → behavior_manager 命中 map → 内部先把 active 切到 `stand`，进 RL 跑满 2s 后自动切到 `dance`（StateRL 会重新 OnEnter 重置 LSTM）。HMI 单次确认，用户无感。详见 [`src/behavior_manager/README.md`](src/behavior_manager/README.md)。

### 策略协议适配

对于“选择模式后待命、按动作键才执行”的入口，使用
[`policy_actions` 动作目录](src/behavior_manager/README.md#模式内动作目录)，不要使用自动执行的前置链。
目录可调度不同模型，待命模型、动作名称和子策略均由机型 YAML 配置；
动作结束仍保留所选模式，返回该模式的待命模型。

需要外置参考动作或特殊模型输入的策略，在机型 YAML 的策略段配置
`policy_adapter`。它是 `behavior_manager` 的内部子模块，分工如下：

1. `model_zoo/rl` 负责推理后端、通用模型 I/O、feedback tensor 和观测项组装。
2. [`policy_adapter`](src/behavior_manager/policy_adapter/) 负责参考动作读取、时间轴、朝向对齐，以及 ProtoMotions / SONIC / SuperMimic 的输入协议。
3. 应用层机型仓库只提供模型、参考动作和 YAML 参数，不放 tracker C++ 代码。

`stance_motion` 适配器支持同一个 RL 行为内部按命令选择预加载的站立/运动模型。
两模型共用观测历史和上一动作，切换不退出 RL。
模型路径、输入端口、历史帧数、命令逐帧增减量、站立和前向档位阈值、转向比例及
6D 姿态参考系由机型 YAML 指定。协议的观测为角速度、6D 姿态、绝对关节角、
关节速度、上一帧缩放动作；模型须共享 I/O、动作尺度、PD 与关节顺序。
`StateRL` 通过 `SelectExecutor` 选择同一次推理的执行器，默认实现始终返回原执行器；
adapter 自有执行器参与退出时的取消。当前使用的模型记录在推理 CSV 的 `model_variant`。

`history_actor` adapter 提供本体观测历史和八维 gait 命令，关节映射、缩放、
步频和站立相位条件由机型配置。

其 `command_type: latent` 分支支持共享解码器、动作目录和 CSV 时间裁切。
`reference_file` 是待命参考，动作的 `start_time`/`end_time` 按 `rl_dt` 取帧，
结束时间不含；播放结束或取消后回待命，动作占用结束才允许切模式。
带根部姿态的参考通过 IMU 构造旋转误差，`mask_root_position` 可按模型要求
屏蔽平移误差；这些输入约定由 YAML 指定。模型和参考数据在后台准备时加载，
不会在控制循环或动作按钮处理时读取文件。

`entry_target_transition_duration` 启用时，StateRL 保存进入时的关节目标作为固定
插值起点，按推理帧推进到当前策略目标。
最终目标仍执行策略限位，未配置此项的策略保持直接输出。

机器人自由度取自策略 `rl_default_pos`，模型关节顺序取自
`action_joint_index`，自定义观测维度取自 `custom_array_dims`；这些机型和
模型参数均由应用层 YAML 传入，不在 common 中固定。

```yaml
policy_adapter:
  type: mjlab                 # mjlab / protomotions / sonic
  reference_file: policy/example/motion.npz
  motion_fps: 50
  playback_speed: 1.0
  loop: false
  loop_pause: 0.0
  start_mode: auto           # auto / manual；manual 在 RL 中按 G 后开始
  anchor_body_index: 0
  anchor_waist_joint_indices: []
  anchor_yaw_align: true
  # 可选：与 MJLab 的 reference + residual action 定义保持一致。
  reference_action:
    joint_indices: [0, 1]  # 示例；按应用层的机器人关节顺序配置
    residual_scale: 0.0
    residual_clip: 1.0
```

各类 adapter 的参考输入和未来窗口参数分别为：

- MJLab：`reference_file` 指向单个 NPZ；
- ProtoMotions：`reference_file` 指向单个预处理 CSV，使用
  `future_steps`；
- SONIC：单动作配置用 `reference_file`；多动作配置用 `catalog`，目录中的
  每个 `file` 都指向包含 `joint_pos.csv`、`joint_vel.csv` 和
  `body_quat.csv` 的参考动作目录。两种配置均使用 `future_frames` 和
  `future_step`。
- SuperMimic：`reference_file` 指向 NPZ，支持 `motion_fps`、`playback_speed`、
  `loop`、`loop_pause` 和 `start_mode`；不配置参考文件时，使用
  `rl_default_pos` 与必填的 `reference_height` 生成静止直立目标。
  多动作配置用 `catalog`，目录格式与 SONIC 相同，每个 `file` 指向一个 NPZ。

- BFM-Zero 的 `catalog` 提供待命目标和目录动作。`default_action` 可独立于菜单 `action_names`。单帧目标默认保持，设置正数 `hold_duration_s` 后按秒计时并报告进度。多帧片段逐帧播放。到时、播完或取消均回到待命目标。配置 `planners` 和 `encoder` 后，后台线程将实时规划器的全身轨迹转换为行为向量。模型输入的排列、历史和维度由机型 YAML 的观测段定义。

SuperMimic 单模型使用 `obs_hist` 和 `goal` 两个输入。观测为十帧 term-major 历史：
关节角减默认值、关节速度、机体角速度、机体重力、上一帧原始 action；首次观测填满历史。
`goal` 按时间拼接当前及后九个目标，相邻目标间隔 20 ms。每个目标依次包含
关节角减默认值、关节速度、参考机体重力、机体系角速度、航向系线速度和根部高度。
观测通过自定义项 `supermimic_obs` 输入，目标绑定到 external 输入 `supermimic_goal`；
模型输出为 `actions`。关节数为 N 时，两个输入维度分别为 `10*(3*N+6)` 和 `10*(2*N+10)`。
模型关节顺序须与机器人一致，策略周期为 0.02 s、`infer_decimation: 1`，
不额外裁剪或缩放观测，也不平滑模型 action。

双模型时，`policy_adapter.encoder.model_path` 指定 encoder（`goal → z`，
`latent_dim` 默认 32），策略的 `model_path` 指定 decoder。decoder 的 `obs_hist` 不变，
另一个输入 `z` 绑定到 external 键 `supermimic_latent`。固定站姿只编码一次。

参考 NPZ 使用 C-order float32 数组：`joint_pos`、`joint_vel` 为 `[T,N]`，
`body_pos_w`、`body_lin_vel_w`、`body_ang_vel_w` 为 `[T,B,3]`，
`body_quat_w` 为 `[T,B,4]`，四元数顺序为 wxyz、表示机体到世界的旋转。
`anchor_body_index` 指定参考根部，`motion_fps` 指定文件帧率。参考姿态采用四元数插值，
播放速度同时作用于时间轴和速度目标；未来窗口超过动作末尾时重复末帧，不跨循环取帧。
手动开始前保持首帧，播放结束或循环暂停时保持末帧，这些保持阶段的速度目标为零。
运行中请求切换策略时，复用参考动作完成当前周期再交接的规则。

```yaml
policy_adapter:
  type: supermimic
  reference_file: policy/example/motion.npz
  anchor_body_index: 0
  motion_fps: 50
  playback_speed: 1.0
  loop: false
  start_mode: manual
```

模型、关节参数、参考文件及其首帧对应的 `zero_target_pos` 均由机型仓库配置。

配置 `catalog` 后，同一策略实例负责待命和全部动作：进入 RL 后跟踪 `default_action`
的首帧，动作请求只替换参考，观测历史和上一帧 action 保持不变。开始动作、取消动作和
运行中切换策略时，参考按 `transition_duration` 做余弦过渡。取消播放中的动作时，原参考继续推进并
逐渐减权，关节速度包含原参考速度和过渡曲线导数；动作可用 `cancel_transition_duration` 单独覆盖返回时长。
非循环动作播完后保持末帧并报告 FINISHED；取消或切换策略时回到 `default_action`。
目录模式由交互请求开始动作，不使用 `start_mode: manual`。播放目标取未来第 1–10 拍，待命目标保持静态。

```yaml
supermimic_actions:
  default_action: standby
  transition_duration: 1.0
  action_names: [standby, gesture_a]
  actions:
    standby: {file: policy/example/standby.npz, display_name: "待命"}
    gesture_a: {file: policy/example/gesture_a.npz, display_name: "动作 A"}

rl_policy:
  onnx_infer:
    policies:
      supermimic_mode:
        policy_adapter:
          type: supermimic
          catalog: supermimic_actions
          anchor_body_index: 0
```

需要不同模型或增益的动作，用 `policy_actions` 选择各自的策略配置。

SONIC 多动作模式复用 HMI 的交互动作页，但与 `joint_trajectory` 的局部关节
接管不同：切换动作只更新策略的 `reference_obs`，ONNX 输出仍控制全部策略关节。
进入 RL 后先保持 `default_action` 的首帧，选择动作时按
`transition_duration` 平滑切换参考序列。

下例中 `sonic_actions` 位于 YAML 根节点，`policy_adapter` 位于对应策略节点：

```yaml
sonic_actions:
  action_names: [gesture_a, gesture_b]
  default_action: gesture_a
  transition_duration: 1.0
  actions:
    gesture_a: {file: policy/sonic/references/gesture_a, display_name: "动作 A"}
    gesture_b: {file: policy/sonic/references/gesture_b, display_name: "动作 B"}

rl_policy:
  onnx_infer:
    policies:
      sonic:
        policy_adapter:
          type: sonic
          catalog: sonic_actions
          future_frames: 10
          future_step: 5
```

动作也可以不给 `file`，改用 `planner: <规划器名>` 交给规划器执行，规则见
[由规划器执行的动作](src/behavior_manager/motion_planner/README.md#由规划器执行的动作)。

策略若配置
`zero_target_pos`，ZERO 阶段先过渡到参考动作起始姿态。非循环动作播放完成后
保持末帧，状态切换仍由 HMI/control 负责。

MJLab 策略可配置 `start_mode: manual`。进入 RL 后策略继续按实时状态推理，但参考
输入保持第 0 帧且参考速度为零；HMI 按 `G` 后开始时间轴。没有反应时可再次按 `G`。

MJLab 的 `reference_action` 未配置时保持标准策略行为。配置后，仅列出的机器人
关节使用 `参考关节角 + residual_scale * clip(原始模型 action)`；其余关节仍按
通用 `rl_default_pos + action_scale * action` 映射。关节列表属于应用层机型参数，
common 不固定自由度或手臂索引。

`joint_trajectory` adapter 用于在 RL 保持运行时临时接管 YAML 声明的关节。
未接管的关节仍采用当前策略输出；接管后的最终 action 通过自定义观测项回写给
下一帧策略，避免策略历史与实际执行命令不一致。动作目录和关节范围均由机型配置：

```yaml
policy_adapter:
  type: joint_trajectory
  catalog: interaction_actions
  applied_action_term: applied_action

custom_array_dims:
  applied_action: 28
observation:
  segment_0_terms: [ang_vel, projected_gravity, command, dof_pos,
                    dof_vel, applied_action]

interaction_actions:
  action_names: [wave]
  blend_in_duration: 0.25
  blend_out_duration: 0.25
  actions:
    wave:
      display_name: "挥手"
      file: policy/stand/interactions/wave.npz
      joint_indices: [14, 15]
```

轨迹 NPZ 的 `joint_pos` 为 float32/float64 `[T,K]`，列顺序与对应动作的
`joint_indices` 一致；`display_name` 仅用于 HMI 展示，控制协议继续使用稳定的
动作 key。HMI 仅在当前 RL 策略注册了动作目录时显示 `A/C`：
按 `A` 打开动作页后可连续选择动作，执行进度和完成状态在页内持续显示，按
`C` 平滑取消。MJLab 手动参考策略则只显示 `G` 启动提示。

`stance_motion` 可组合相同的局部轨迹播放器，保留双模型站走切换：

```yaml
policy_adapter:
  type: stance_motion
  # 此处省略 motion_model_path、观测、命令缓变等字段。
  joint_trajectory:
    catalog: interaction_actions
```

该组合仅在零速度请求、已选中 stance 时接受动作。动作及收回期间固定使用
stance；动作中按住的速度不会在结束后自动生效，须先松开归零再给新指令。
双模型共享历史保存轨迹覆盖前的网络输出乘 `action_scale`，不把手势目标写回
模型的上一动作；轨迹播放器独立保存合成目标，用于接管/收回的连续过渡。
不额外注入 `applied_action` 观测项。

`stance_motion.interaction_observation` 可显式声明 `joint_indices`、
`neutral_positions` 和 `release_frames`：接管权重大于零时以固定关节角替代该组
q 观测和模型自身目标，dq 仍实测；权重归零立即恢复真实 q 观测，第
`release_frames` 帧恢复模型目标。模型动作历史始终在任何目标覆盖之前保存。
配置缺省时不做此覆盖，参考姿态由 YAML 提供。

轨迹目录或 `joint_trajectory` 内可选 `measured_entry_max_velocity`（rad/s），
大于零时从实测关节角进入首帧，时长为最大角差/速度，入场即采用完整轨迹增益；
默认 0 表示从策略目标开始混合。`linear_blend: true` 使用线性进入/收回，
默认 false 使用 smoothstep。二者可独立配置。

目录或每个动作可选配置 `kp`、`kd`，长度与动作的 `joint_indices` 一致。
默认增益和关节目标一起平滑接管/收回，并作为同一帧缓存传给 control；未接管关节
保持策略增益。取消进入过渡中的动作从当时已应用的目标和增益权重收回。
`hold_last_frame: true` 时，可用动作的 `max_hold_duration` 设置末帧保持秒数，
超时自动收回；默认 0 表示一直保持，直到人工取消。退出 RL 清除动作状态。
TUI、Web、Android 共用此目录，不需要为机型编写新界面。

### ControlMode 数据流（control → driver）

`ControlCmd.mode` 是 control 端发给 driver 的通用控制语义字段（`enum class ControlMode { POWER_OFF, DAMP, ZERO, RL, SAFETY, HOME }`），driver 据此自主决定后端行为：

- **三进程 FSM 模式**：`control_runtime` 把 `bm.CurrentState()` 透传到 `ctrl.mode`
- **sim2sim 模式**：`control_sim2sim_runtime` 始终发 `ControlMode::RL`
- 常规 MuJoCo 启动在进入 `RL` 时取消悬挂，进入 `POWER_OFF` 或 `DAMP` 时启用悬挂。
- MuJoCo 可配置 `simulation.mujoco.visual_grasp.enabled: true` 启用双臂抓放任务。进入 RL 后由操作端
  选择动作触发，driver 先等双臂从站立摆动中静止下来，
  再用头部相机找到红、蓝两个方块，左右臂依次抓取并放入各自一侧的托盘（红块对应绿色标记，蓝块对应青色标记），放完后双臂收回，
  头部和双臂平滑交还给策略。触发、取消和适用策略的配置见 `src/behavior_manager/README.md` 的“由 driver 执行的动作”。
  任务期间头部和双臂由 driver 控制，腿部仍由策略控制，`RobotData.external_joint_mask` 会标出被接管的关节。
  开始交还时先清除标记，让策略回到自己的参考，目标再平滑过渡到策略的目标。
  - 编译需要 `-DHUMANOID_ENABLE_VISUAL_GRASP=ON`（默认 OFF，仅 x86）、OMPL 和 ProxSuite。
    ProxSuite 不在默认路径时，用 `-DGRASP_PROXSUITE_INCLUDE_DIR=<include 目录>` 指定。
  - `camera` 指定 `simulation.mujoco.cameras` 中的相机流名，缺省为 `ego_view`，该项须设 `depth: true`。
    同一路彩色图照常发布，`vla_runtime` 等进程可以同时订阅。
  - 场景需要头部相机、`sort_*` 物体与托盘、`left_grasp_tcp` / `right_grasp_tcp` 和夹爪指垫，
    名称或上半身执行器的顺序不符时启动报错。
    任务只能使用启动时的场景，同时配置 `simulation.mujoco.scene_files` 会启动报错。
    可用的场景和配置见 `humanoid_linglong` 的 `config/linglong_mujoco_picker.yaml`。
  - `action` 指定响应的动作名，缺省为 `pick_place`，须与 `behavior_manager.driver_tasks` 中登记的名称一致。
  - `arm_kp`、`arm_kd` 是任务期间单臂 7 个关节的增益，左右臂相同。接管后逐渐切换，交还时随目标一起回到策略的增益。
    缺省为空，沿用策略的增益。
  - 其他参数及缺省值见 `src/runtime/driver/grasp/grasp_policy.h` 的 `Config`，YAML 使用同名字段。
  - 过程写入 `visual_grasp` 和 `head_rgbd` 遥测。手臂伸出前或收回后失败，头部和双臂直接交还给策略。
    手臂伸出后失败，双臂保持最后的目标和夹持，操作端取消后，手中没有物体才收回双臂。
  - 相机是无噪声的仿真 RGB-D，夹爪是平行夹爪代理模型，结果不能代表真机。
- 坐姿仿真（`start_seated`）关闭悬挂。场景应提供名为 `startup_support` 的初始躯干约束，模拟操作员扶稳上身。首次坐姿复位 4 秒后或提前退出复位时释放。只有重置场景才重新启用。
- **whole_body driver**：转换为整机控制模式，并由组件本地安全门控与 watchdog 约束

设计原则：跨层接口字段必须用通用语义，禁止携带某一具体后端（mujoco 悬挂等）的私有概念。

### 操作服务与客户端

`hmi_runtime` 提供统一操作服务，终端、网页、Android 和手柄通过客户端接口访问。
所有操作指令均需先取得控制权，包括掉电和阻尼。策略、动作列表、按键绑定和遥控速度范围由 YAML 配置。

- [操作服务](src/operator_service/README.md)：连接与配对、控制权、Web/App 遥控、离线音频、协议。
- [本机手柄](clients/gamepad/README.md)：设备布局、点按/长按、摇杆和震动配置。
- [Android](clients/android/README.md) 介绍 APK 构建、热点连接、扫码配对和交互动作预览。

`operator_audio` 为可选独立进程，播放 `audio_prompts` 配置的离线文件；
音频解码和播放不在 driver/control 的实时线程执行。

### hmi_tui 键盘操作

hmi_tui 是彩色全屏终端界面，经客户端接口连接 hmi_runtime。
界面上的 FSM、当前策略、实际采用速度和 RL 频率均由 control 端回传。主界面用左右键切换相邻 FSM，
策略和速度分别使用独立子页面。

| 按键 | 动作 |
| --- | --- |
| `L/U` | 申请/释放控制权 |
| `←/→` | 按真实 FSM 后退/前进；RL 按左键直接退到 DAMP |
| `f` / `o` | 请求 POWER_OFF（完全失力）/ DAMP（阻尼） |
| `p` | 打开策略选择页；`↑/↓` 或 `j/k` 移动，Enter 确认，Esc 返回 |
| `v` / `Enter` | 真实状态为 RL 且心跳正常时进入速度控制页 |
| `w/s` | 速度页按当前档位前进/后退 |
| `a/d` | 速度页按当前档位左移/右移 |
| `q/e` | 速度页按当前档位左转/右转 |
| `b` | 速度页切换快慢档 |
| `空格` | 速度清零 |
| `Esc` / `v` | 退出速度页并清零 |
| `A` / `G` / `C` | 主页面进入动作列表 / 开始手动参考动作 / 平滑取消动作；规划器准备或运行时 `C` 改为停止规划器并回到待命，失败后清除失败状态 |
| `N` | 当前策略登记了规划器时打开规划器列表；`↑/↓` 或 `j/k` 移动，Enter 启动，Esc 返回 |
| `X` | 确认已经恢复的锁存故障 |
| `Ctrl+C` | 退出客户端并释放控制权，不自动掉电 |

也可以按 `o/h/z/r` 直接请求对应状态，是否允许由 control 端 FSM 判断。HMI 以配置频率发送
心跳；退出速度页、释放控制权或客户端失联将目标归零，由操作服务减速；离开 RL 和故障立即清零。
终端没有松键事件，方向键按下后保持该方向，须按空格停止。档位和斜坡由 `operator_service.teleop` 配置；速度范围在每个策略的
`command.limits.{min_vx,max_vx,min_vy,max_vy,min_wz,max_wz}` 中声明；未配置
`min_*` 时默认为对应的 `-max_*`。未声明范围的策略不接受速度命令。

### 通信配置

通过 YAML 中 `transport.type` 字段选择后端：

- `"shm"`：共享内存，同机高性能，默认值
- `"udp"`：跨机通信或同机隔离进程，需填写 `driver_ip` / `control_ip` /
  `hmi_ip`，状态回传使用独立 `status_port`
- `"dds"`：CycloneDDS 或 Fast DDS，同机或跨机通信，由 `transport.dds.implementation` 选择

详见 [`src/transport/README.md`](src/transport/README.md)。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| cmake 报 `rl not found` | 先编译安装 `components/model_zoo/rl`，确认 `--prefix` 路径一致 |
| `driver_runtime` 未生成 | 先编译安装 `components/simulation/mujoco` 或 `components/control/whole_body` |
| 编译 `mujoco_backend.cpp` 时找不到 `AuxiliaryActuators` 或 `ObserveFrame::visual_model` | 将 `components/simulation/mujoco` 更新到最新主线，重新编译安装后再构建本包。若仍报错，检查 `CMakeCache.txt` 中的 `MUJOCO_SIM_INCLUDE_DIR` 和 `MUJOCO_SIM_LIB` 是否指向同一套新安装的头文件和库。 |
| YAML 选择的 backend unavailable | 编译对应组件后重新编译 `humanoid_common` |
| control_runtime 启动后无数据 | 检查 YAML 中 `transport.type` 及 IP 配置，确认 driver/control 两端可互相 ping 通 |

## 版本与发布

| 版本 | 说明 |
| --- | --- |
| 0.1.0 | 初始版本，支持 FSM 完整流程与 sim2sim，SHM/UDP 双后端 |

## 贡献方式

贡献者与维护者名单见：`CONTRIBUTORS.md`

## License

本仓库源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
