# behavior_manager — FSM 行为管理

有限状态机（FSM）的人形机器人行为控制模块。支持 POWER_OFF、DAMP、HOME、ZERO、RL、SAFETY 和可选的 TRAJECTORY 状态，由 YAML 配置驱动，与机器人型号解耦。StateRL 在独立线程执行 ONNX 推理；固定底座轨迹控制不运行推理。

## 接口说明

### 枚举与数据结构

#### `StateName` — 状态枚举

| 状态 | 说明 |
|------|------|
| `POWER_OFF` | 完全失力（关节零力矩）|
| `DAMP` | 阻尼保持（kp=0, kd=配置值）|
| `HOME` | 平滑恢复 `robot_base.default_joint_pos` |
| `ZERO` | 平滑到当前控制方式的准备姿态 |
| `RL` | RL 控制（异步 ONNX 推理）|
| `TRAJECTORY` | 固定底座关节轨迹播放 |
| `SAFETY` | 安全保护（传感器、策略、传输或执行故障触发）|

#### 可选的坐姿启动

浮动基座 RL 机型可通过 `behavior_manager.seat.profile`（相对 robot_dir）和显式 `enabled_in` 配置备用 HOME/ZERO。启动时加载并校验轨迹、关节映射和限位。实机在 POWER_OFF 选择启动方式，控制器交换未运行的状态对象。仿真由本地启动器重载初始场景。两者使用相同的姿态和控制逻辑。

- 坐姿配置中的左右髋、膝必须对应四个不同的关节。`hold` 和 `sit` 末帧的两侧髋角须小于 −0.8 rad、膝角须大于 1 rad。`rise` 末帧的两侧髋角、膝角绝对值须分别小于 0.8 rad、1 rad。目标不符合要求时加载失败。
- 坐姿配置可用 `damp_max_rear_pitch`（正值，最大 1.0 rad）单独指定从 POWER_OFF 进入 DAMP 手动调整时的后倾保护。此时上电前及调整中都检查阻尼保护范围，横滚和前倾仍用常规限值。未配置时上电前还要求满足标准坐姿倾角。超限时保持掉电，调整后重新点击。从其他已上电状态切入阻尼时使用常规保护。
- DAMP 请求坐姿复位时，检查屈腿、静止、IMU 和常规运控就绪。初始横滚、俯仰绝对值须小于 `recovery_tilt_limits`（默认 [0.35, 0.65] rad）。每侧髋角的后倾补偿取实际后倾量与 `recovery_hip_margin` 的较小值（默认 0，最大 0.2 rad）。HOME 从实测位置平滑复位，达到标准坐姿并稳定 0.3 秒后才可起身。上述初始条件只用于复位，起身、返座和轨迹校验使用标准坐姿条件。
- 上电前检查机型关节数、反馈有效性、阻尼姿态和故障。坐姿就绪要求设备时间戳在 `behavior_manager.safety.driver_state_timeout_s` 内有进展，重复同一帧不会刷新时效。
- 控制器拒绝坐姿上电、复位、起身请求后，须先收到在线 HMI 的零键，再重新请求。其他非零键、仅更新传感器、HMI 超时清零都不能解除阻塞。带序号的请求只处理一次，松键后迟到的旧包也会被忽略。直接调用 SDK 且序号为零时须按顺序传入按键及松键，不能识别乱序的旧包。`rl_entry_duration` 只覆盖本次起身后的入场过渡。
- 松键通知同时结束该编号及更早的请求，即使旧请求首次到达时已经晚于取消通知。控制循环在合并同批输入前调用 `ObserveSeatRelease`。序号按 32 位回绕比较，重复或更旧的通知不推进记录。
- ZERO 站稳可直接请求坐下。RL 下需常规运控空闲、速度指令回零、关节和 IMU 稳定 0.4 秒。实机启用后也可从悬挂启动的 RL 请求返座。点「坐回凳子」表示操作员确认座位。网页通过 `state` 下发 `{"state":"HOME","sit_down":true}`，普通 HOME 快捷键无法触发下坐。控制器不读取世界坐标，姿态稳定不等于凳面承重。掉电或阻尼可中断动作。
- 悬挂启动后从 RL 返座，坐稳前若切到阻尼、掉电或保护状态，会恢复悬挂流程。完成坐姿保持后保留坐姿流程，允许再次起身。手动选择的坐姿启动不受这个回退规则影响。
- `seated_startup` 表示当前使用坐姿流程。`seat_ready` 分别表示 POWER_OFF 可上阻尼、DAMP 可复位、HOME 可起身、ZERO 或 RL 可返座。HOME 的 `interaction.progress` 到达 1 只表示坐姿已稳定，起身还要等待常规运控就绪。

#### `robot_base::RobotData` — 传感器输入

| 成员 | 类型 | 说明 |
|------|------|------|
| `rpy` | `array<double, 3>` | IMU 欧拉角 (rad) |
| `gyro` | `array<double, 3>` | 角速度 (rad/s) |
| `joint_pos` | `vector<double>` | 关节位置 (rad) |
| `joint_vel` | `vector<double>` | 关节速度 (rad/s) |
| `time` | `double` | 时间戳 (s) |

#### `robot_base::Command` — 行为控制命令

| 成员 | 类型 | 说明 |
|------|------|------|
| `vx`, `vy`, `wz` | `float` | 速度指令（前进、横向、旋转）(m/s, rad/s) |
| `key` | `int` | 状态切换指令 |
| `switch_policy` | `string` | 策略切换请求（RL 状态），空字符串表示无切换 |

#### `ControlOutput` — 控制输出

| 成员 | 类型 | 说明 |
|------|------|------|
| `actuation_mode` | `robot_base::ActuationMode` | 执行器命令语义，FSM 默认使用 `HYBRID` |
| `target_pos` | `vector<double>` | 目标关节位置 (rad) |
| `target_vel` | `vector<double>` | 目标关节速度 (rad/s) |
| `target_torque` | `vector<double>` | `HYBRID` 下为前馈力矩，`TORQUE` 下为直接目标力矩 (Nm) |
| `kp`, `kd` | `vector<double>` | PD 参数（每帧由当前 RL 策略提供）|
| `enable` | `bool` | 使能标志 |

### `BehaviorManagerClass` — 行为管理器

| 方法 | 说明 |
|------|------|
| `BehaviorManagerClass(config_path)` | 构造，加载 YAML 配置 |
| `Init()` | 初始化（加载配置、注册状态、初始化 FSM）|
| `Step(control_dt, rl_dt)` | 执行一步控制 |
| `SetSensorData(data)` | 设置传感器数据 |
| `SetSensorFault(fault)` | 设置与当前传感器帧关联的 driver/backend 故障 |
| `SetCommand(cmd)` | 设置命令（状态切换、速度指令、策略切换）|
| `AcknowledgeFault(sequence)` | 在 POWER_OFF 下确认对应序列的已恢复锁存故障 |
| `GetOutput()` | 获取控制输出 |
| `CurrentState()` | 获取当前状态 |
| `IsZeroReady()` | 查询 ZERO 是否完成、是否可进入 RL |
| `CurrentPolicyName()` | 获取当前 RL 策略名 |
| `GetRlFreq()` | 获取 RL 推理频率（Hz）|
| `CurrentFault()` | 获取当前活动或锁存故障 |

**状态切换指令 (`Command.key`)：**

| key | 转移状态 | 说明 |
|-----|---------|------|
| `1` | POWER_OFF/HOME/ZERO/RL → DAMP | 进入/退回阻尼 |
| `4` | DAMP → HOME | 恢复机型默认姿态 |
| `2` | HOME → ZERO | 切到策略准备姿态（需 HOME 完成） |
| `3` | ZERO → RL | 进入 RL（需 ZERO 到位）|
| `-1` | 任意 → POWER_OFF | 完全失力（ESC）|

## 依赖

- `robot_base`：共享数据结构（同仓库内）
- `rl`：ONNX 推理（来自 `components/model_zoo/rl`，从 `output/staging` 查找）
- 系统库：libyaml-cpp、libeigen3

## 快速开始

### 编译

```bash
source ~/spacemit_robot/build/envsetup.sh
cd application/native/humanoid_common
mm
```

### 运行测试

`test_policy_adapter` 的内置 ONNX 测试模型显式使用 CPU，以便在未开放 K3 AI 核的环境中验证适配逻辑。传入 `YAML ROBOT_DIR POLICY_NAME` 时，额外加载的策略仍按 YAML 的推理配置运行。

```bash
cd ~/spacemit_robot
./output/staging/bin/test_behavior application/native/humanoid_unitree_g1/config/g1.yaml
./output/staging/bin/test_behavior application/native/humanoid_linglong/config/linglong.yaml
```

### 使用示例

参考 [`../../example/behavior_manager/test_behavior.cpp`](../../example/behavior_manager/test_behavior.cpp) 了解完整的接口使用方法（演示状态切换、数据设置、输出获取）。

## 说明

### YAML 配置

模块读取 YAML 的 `behavior_manager` 和 `rl_policy` 节点。参考
[`example/behavior_manager/config_example.yaml`](../../example/behavior_manager/config_example.yaml)
了解配置结构和参数含义。

**关键参数：**
- `rl_policy.onnx_infer.policies.<name>.kp/kd`：各策略的 PD 增益
- `rl_policy.onnx_infer.policies.<name>.entry_target_transition_duration`（可选）：进入 RL 后的目标位置过渡时间，默认 `0`
- `rl_policy.onnx_infer.policies.<name>.enabled_in`（可选）：该策略可用的运行环境，取值 `sim`、`real` 的列表，省略表示两者都可用。driver 后端在状态中上报所处环境（MuJoCo 为 `sim`，整机硬件为 `real`）；当前环境未启用的策略不能被选择，已选中时拒绝进入 RL。动作目录的 `actions.<动作>.enabled_in` 以同样方式限制单个动作，`motion_planners.<name>.enabled_in` 限制规划器。经 `return_policy`、`prerequisite` 或 `policy_actions` 自动到达的策略，其 `enabled_in` 须覆盖来源策略或动作的环境，否则配置加载失败。
- `rl_policy.onnx_infer.policies.<name>.switch_group`（可选）：允许 RL 内交接的兼容组；来源与目标须属于同一非空组
- `rl_policy.onnx_infer.policies.<name>.policy_switch.transition_duration`（可选）：RL 内交接时，目标位置与 KP/KD 同步过渡的时长，默认 `0`；不改变普通 ZERO→RL 的配置
- `rl_policy.onnx_infer.policies.<name>.return_policy`（可选）：有限动作完成后的返回策略，须在同一兼容组中；省略时保持当前策略
- `behavior_manager.policy_switch.timeout_s`（可选）：后台准备与交接等待上限，默认 30 秒；超时取消本次请求，当前策略继续运行
- `rl_policy.onnx_infer.policies.<name>.target_position_lower / target_position_upper`（可选）：按机器人关节顺序给出目标位置上下限（rad），须同时配置且长度与 `rl_default_pos` 一致；同时省略时禁用
- `rl_policy.onnx_infer.policies.<name>.target_limit_margin`（可选）：目标位置限位的内缩余量（rad），默认 `0`；`[lower + margin, upper - margin]` 必须为有效区间
  超出范围的目标会被截到边界后继续下发，不触发故障。每个被截幅的动作计入 `clamped_actions`；最多每秒一条报告，给出超出最多的关节、原目标、边界和超出量，写入 `control_target_clamp.csv`，同时尽力写一条 `RL target clamped` 警告到 `events.log`（由后台线程格式化，不阻塞控制循环）；开启策略追踪时 `control_policy_apply_<策略>.csv` 末尾追加 `clamped_joints`、`clamp_joint_index`、`clamp_max_excess`、`clamped_actions` 四列
- `rl_policy.onnx_infer.policies.<name>.prerequisite.policy / .duration`（可选）：进入目标策略前运行的策略及持续时间
- `rl_policy.onnx_infer.policies.<name>.policy_adapter`（可选）：参考动作、特殊模型输入或 RL 内关节轨迹接管；支持 `mjlab`、`protomotions`、`sonic`、`supermimic`、`joint_trajectory`
- `rl_policy.onnx_infer.policies.<name>.policy_adapter.start_mode`（MJLab / SuperMimic 参考播放可选）：`auto`（默认）或 `manual`；手动模式进入 RL 后保持参考首帧，按 `G` 开始
- `rl_policy.onnx_infer.policies.<name>.policy_adapter.reference_action`（MJLab 可选）：指定采用参考动作与残差合成的关节
- `rl_policy.onnx_infer.policies.<name>.policy_adapter.catalog`（SONIC / SuperMimic 可选）：为同一全身策略注册多个参考动作；选择动作只切换参考输入，保留模型实例、观测历史和上一帧 action。默认动作作为待命参考。
- SuperMimic 动作目录的 `actions.<动作>.cancel_transition_duration` 可单独设置取消及模式交接时返回待命的时长；省略时使用目录的 `transition_duration`，不改变该动作的入场时长。播放中的取消保留原参考的推进，逐渐减小其权重并回到待命，关节速度包含原参考速度与过渡曲线导数。播放参考时，目标窗口从下一拍开始取未来 10 拍；静态待命不推进参考。
- `rl_policy.onnx_infer.policies.<name>.policy_adapter.encoder`（SONIC 可选）：配置独立 encoder 的 `model_path`、`runtime`、`latent_dim` 和 `observation_term`。每拍先编码参考，再将 latent 写入 decoder 的同名自定义观测项；decoder 的第一段放当前 latent，第二段放本体历史，不将 latent 混入历史。encoder 的接口为 `obs_dict` → `encoded_tokens`，decoder 仍由普通 `PolicyExecutor` 执行。未配置 encoder 时，`model_path` 须是 encoder 与 decoder 合并的单个模型。
- `policy_adapter.encoder.layout`（SONIC 可选）：encoder 输入的排布，对应上游发布的两种 encoder。`release`（默认）依次为模式、多帧关节位置和速度、根部高度（置零）、当前帧朝向（置零）、多帧朝向，朝向相对机身；`v1_1` 不含根部高度，多帧朝向在前、当前帧朝向取其第 0 帧，朝向相对机器人航向。两种排布的其余字段置零，`release` 的输入维度比 `v1_1` 多 `future_frames + 1`。
- `policy_adapter.encoder.latent_space`（SONIC 可选）：隐变量空间的标识。配置后该策略接受规划器发布的隐变量段，且只接受 `space` 相同的发布；未配置时拒绝。跟随隐变量段期间不运行 encoder，见 [`motion_planner/README.md`](motion_planner/README.md#隐变量段)。
- `policy_adapter.applied_reference`（SONIC 可选，仅仿真后端）：执行端接管上肢时，把 `allowed_joints` 中被接管关节的参考换成实际下发的目标，参考速度取零，接管和交还各用 0.25 s 过渡。`enabled` 默认 `false`，`allowed_joints` 只接受头部和双臂关节，`action_joint_index` 须包含全部关节。`action_scale` 为 0 的关节在观测中按默认位置、零速度给出，历史动作须改用观测项 `applied_action`，其中这些关节为 0。策略的动作不变。
- `behavior_manager.driver_tasks`（可选）：登记由 driver 执行的动作，见[由 driver 执行的动作](#由-driver-执行的动作)。
- 附属关节目标：策略适配器的 `AuxiliaryTargets()` 给出目标时，`StateRL` 把它写入 `ControlOutput.aux_target_pos`，随控制指令下发；离开 RL 后该字段为空。SONIC 在仿真中准备需要附属关节的规划器时先发送默认目标，收到反馈后启动。支持换装的仿真场景在目标撤销且工具脱离接触后卸下工具。
- SONIC encoder 和 `sonic_planner` 规划器的 `runtime` 与策略执行器共用推理配置。CPU ONNX 可用 `worker_sched`、`worker_priority` 显式指定模型工作线程的调度，`affinity` 指定工作线程核心；调用线程仍由 `robot_base.threads` 配置。后台加载模型时，工作线程不会自动继承后来启动的 RL 调用线程的优先级。
- `rl_policy.onnx_infer.policies.<name>.policy_adapter.planners`（SONIC / SuperMimic / BFM-Zero 可选，需同时配置 `catalog`）：该策略可用的参考动作规划器，名字对应 YAML 根节点 `motion_planners` 下的登记。进入 RL 后由操作端启动、停止；`policy_adapter.auto_planner` 可指定进入 RL 后自动启动的实时规划器。未启动规划器时策略按 `catalog` 的待命参考和目录动作运行。规划器的类别、登记字段、运行阶段和新增规划器类型的方法见 [`motion_planner/README.md`](motion_planner/README.md)。
- `motion_planners.<name>`（`type: sonic_planner`）：SONIC kinematic planner，把速度指令转换为 tracker 参考。`model_path`、`runtime`、规划周期 `replan_interval`、提前量 `lookahead` 和输出帧率 `output_fps` 均由 YAML 配置。按 `check_interval`（默认 0.1 s）检查是否需要规划，期间的指令变化合并为最新值；推理超时跳过错过的检查拍，不补跑积压请求。`lookahead` 默认 0.04 s；指令不变时，行走按 `replan_interval`（默认 1 s）重规划，跑步按 `running_replan_interval`（0.1 s），爬行按 `crawling_replan_interval`（0.2 s），静止不定时重规划。这些间隔包含推理耗时，不是单次推理耗时。`allowed_pred_num_tokens` 默认开放 9–11 个 token。新轨迹从其起点（请求时刻加 `lookahead`）和发布时刻中较晚的一个开始，与正在跟踪的参考做 8 帧过渡；剩余时长不足时延长末帧以完成过渡。已过期的结果不发布，沿用旧参考并重新规划，停止时也等待有效的停步参考完成过渡。每次规划完成在 `control_sonic_planner.csv` 记录请求/完成时间、推理耗时、迟到量、参考停滞量和实际过渡帧数，`expired=1` 表示结果已丢弃；迟到或运动参考已播完（静止规划停在末帧属正常，不计入）时，每 10 秒最多在 `events.log` 警告一次。
- `robot_base.threads.motion_planner`（可选）：规划器后台线程的 `cpu_id/cpu_affinity`、`sched`、`priority`、`lock_memory` 配置，在加载规划器前应用；CPU 推理线程池随之继承调度与核心范围，`sonic_planner` 的 `runtime.affinity` 可另把推理 worker 固定到指定 CPU。`motion_planners.<name>.thread` 可改用 `robot_base.threads` 下的其他配置名。规划模型默认在操作端首次启动规划器时于后台加载，并用站立、行走输入各预热一次，期间 tracker 保持待命参考；加载失败时规划器进入 FAILED，RL 继续运行。`preload: true` 改为在策略准备阶段加载，此时加载失败使该策略准备失败、不能切入。`events.log` 的 `SONIC planner model ready` 记录加载、预热耗时及 worker 实际落核。tracker 通过尝试加锁读取快照；锁忙时沿用上次快照并跳过状态更新，下一拍重试，不等待 planner 释放锁。planner 可配置为 `sched: idle` 等低于 tracker worker 的调度。未配置时使用普通后台调度和进程启动时的核心范围，不继承 control 的实时优先级或单核绑定。规划轨迹在锁外生成、拼接，以只读快照发布；tracker 只在快照更新时重新整理参考帧。
- `rl_policy.onnx_infer.policies.<name>.command.limits`（可选）：应用层声明该策略接受的 `min_vx/max_vx/min_vy/max_vy/min_wz/max_wz`；未配置 `min_*` 时默认为对应的 `-max_*`，整个 limits 未配置时 HMI 和 Control 均拒绝速度命令
- `behavior_manager.damp_kd`：阻尼状态 kd（≈ policy kd / 5）
- `behavior_manager.home.gain_ramp_duration / move_duration`：HOME 建立增益和移动时长，`move_duration` 默认 3 秒
- `behavior_manager.home.kp/kd`（可选）：HOME 增益；未配置时使用 `robot_base.kp/kd`
- `behavior_manager.home.target_position_lower / target_position_upper`（可选）：HOME 目标位置范围，按关节顺序、单位 rad，须成对配置。初始反馈越界时，增益渐入阶段从最近的有效目标开始，再平滑移向默认姿态；默认姿态本身越界则拒绝配置。未配置时不限制。
- `behavior_manager.zero_pos`：未配置 RL 策略时的 ZERO 目标位置；配置策略后使用 `rl_policy.onnx_infer.policies.<name>.zero_target_pos` 或 `rl_default_pos`
- `behavior_manager.zero.move_duration / kp / kd`：ZERO 移动时长和独立安全增益，`move_duration` 默认 3 秒；kp/kd 必须同时配置
- `behavior_manager.zero.position_tolerance / velocity_tolerance / settle_duration`：ZERO 到位条件，默认分别为 0.15 rad、0.10 rad/s、0.20 秒
- `behavior_manager.safety.driver_state_timeout_s`：driver 状态最大允许年龄，超时后锁存传输故障
- `behavior_manager.safety.max_roll / max_pitch / max_angular_velocity`：control 侧姿态和角速度安全门限，`0` 表示不启用对应门限
- `behavior_manager.safety.release_duration_s`：反馈仍有效时 SAFETY 逐步卸力的时长，默认 1 秒；反馈无效时立即失能
- `behavior_manager.rl_safety.first_action_timeout_s / max_action_age_s / inference_deadline_s`：RL 首帧等待、已发布 action 年龄和单次推理时限；也可在单个策略的 `runtime_safety` 下覆盖，`0` 表示不启用
- `discard_late_inference: true` 丢弃超过推理期限的输出并等待最新观测，不立即锁故障；首帧及 action 年龄仍限制恢复总时长，默认关闭。

**路径解析：** `robot_base.robot_dir` 相对于 YAML 文件；`model_path` 相对于 `robot_dir`。

### 模式内动作目录

若一个模式需要待命策略和多套独立动作模型，可在策略入口配置 `policy_actions`。
`policy_names` 只列用户可选入口，动作模型仍放在 `policies` 中，但不列为入口：

```yaml
rl_policy:
  onnx_infer:
    policy_names: [locomotion, motions]
    default_policy: locomotion
    policies:
      motions:
        display_name: 动作运控
        switch_group: full_body
        policy_actions:
          idle_policy: locomotion
          action_names: [wave, bow]
          actions:
            wave: {display_name: 挥手, policy: wave_model}
            bow: {display_name: 鞠躬, policy: bow_model}
      # locomotion、wave_model、bow_model 各自配置模型、观测、增益等。
      # 三者使用同一 switch_group，动作模型不再配置 prerequisite/return_policy。
```

选择 `motions` 后使用待命模型，只有 START 动作请求才加载对应动作策略。
完成后自动回到本模式待命；CANCEL 准备待命策略并从当前有效输出交接，
不等待长参考动作的末帧。交接使用待命策略的 `policy_switch.transition_duration`。
掉电、DAMP 或故障退出 RL 时取消动作，下次进入 RL 从待命开始，不自动续播。
模型加载失败继续当前控制，动作回报 REJECTED；同一请求序号不会重复执行。

`CurrentPolicyName()` 返回实际执行策略，`CurrentPolicySelectionName()` 返回用户选择的入口。
HMI 用入口名保持模式选择，并通过 interaction 显示动作；模型参数和推理日志对应实际执行策略。

### 由 driver 执行的动作

抓放这类动作由 driver 规划和执行，策略只负责站立。BehaviorManager 负责触发、取消和状态上报，
不依赖策略类型，没有 `policy_adapter` 的策略也能使用：

```yaml
behavior_manager:
  driver_tasks:
    action_names: [pick_place]
    actions:
      pick_place:
        display_name: 双臂抓放
        enabled_in: [sim]
        policies: [sonic]
```

- `policies` 必填，只列已经验证能在手臂被接管时站稳的策略，目前只验证过 `sonic`。操作端只在这些策略下显示该动作。动作名不能与策略自己的动作重复。
- 动作只在 RL 中启动，要求没有其他动作、策略切换或规划器在运行。请求经 `ControlCmd.task` 发给 driver，driver 用 `RobotData.task` 应答，1 秒内没有应答则拒绝。
- 运行期间速度指令清零，拒绝其他动作、策略切换、规划器启动和坐下。被 driver 接管的关节由 `external_joint_mask` 标出，开始交还时即清除，目标随后平滑过渡到策略的目标。
- 策略应当知道手臂实际在做什么。`sonic` 用 `applied_reference` 把参考换成 driver 下发的目标。其他策略只能从关节反馈看到变化。
- 取消后怎样收尾由 driver 决定，收尾期间动作仍算运行中。退出 RL 立即结束动作。结果显示 5 秒后恢复为 IDLE。

### 状态机流程

```
POWER_OFF ─key=1→ DAMP ─key=4→ HOME ─key=2(完成)→ ZERO ─key=3(完成)→ RL
    ↑                                                                  │
    └────────────────────── key=-1(ESC) ───────────────────────────────┘
                                                                       │
                              传感器/策略/传输/执行故障 ───────→ SAFETY
```

故障分为“仍在发生”的 active 状态和“等待人工确认”的 latched 状态。SAFETY 完成安全
退回后仍保留锁存，阻止再次上电；只有故障条件已经消失且 FSM 位于 `POWER_OFF` 时，
HMI 的 `x` 才能清除锁存。重复收到同一条已确认的恢复状态不会重新锁存，但该故障再次
变为 active 时会按新事件重新触发 SAFETY。

### 关键设计

- **策略准备与异步推理：** 默认策略在 BehaviorManager 初始化时创建 ONNX runtime；退出 RL 后或在 POWER_OFF/DAMP 选择策略时，后台准备全新的策略状态，准备完成前不进入 HOME。进入 RL 后只重置时序状态并启动独立推理线程，不在控制循环内加载模型
- **策略入场过渡：** 普通进入 RL 使用 `entry_target_transition_duration`，增益立即生效；RL 内交接使用 `policy_switch.transition_duration`，位置及增益同步过渡。推理和历史状态正常更新，不暂停动作时间；定时动作应按模型要求选择过渡时长
- **目标位置限位：** `StateRL` 在关节映射和入场插值后按可选的逐关节上下限裁剪最终目标，配置错误会阻止策略加载。此限位不修改模型的 `last_action` 或动作平滑历史；`clip_actions` 另用于模型输出裁剪
- **通用模型 I/O：** `PolicyExecutorConfig` 整体透传给 RL 组件；多输入输出、feedback、external 等拓扑由策略 YAML `model_io` 声明，common 无需复制底层字段
- **策略协议适配：** `policy_adapter` 是 behavior_manager 的私有子模块；机器人自由度、关节映射和自定义观测维度由机型 YAML 透传，common 不固定具体机型维度
- **仿真策略倾角：** 策略可设置 `sim_use_policy_attitude_limits: true`，在仿真 RL 控制期间将该策略的 `max_roll/max_pitch` 同时用于整机倾角检查。其他状态、实机和后端未知时仍使用整机门限；角速度和超时保护不变。
- **BFM-Zero：** 适配器按目录提供行为向量 `latent_term`，并把裁剪、缩放后的上次动作写入 `previous_action_term`。执行器按 YAML 组装当前帧与历史。交接先请求待命目标，机身倾角与角速度持续低于配置阈值方可切出。接入实时规划器时，`encoder.skeleton` 提供父节点、固定变换和关节轴，按机器人关节顺序计算参考姿态和速度。`encoder.model_path` 指向带窗口平滑的编码器，输入为 `frames` 帧拼接的 `reference`，输出 `z` 包含 `frames - window_size + 1` 组行为向量。编码在规划器后台执行，推理线程按轨迹时间取样。
  - 目录的 `action_names` 只列操作端可见的动作。`default_action` 需在 `actions` 定义，可以不在菜单中。单帧目标可设置正数 `hold_duration_s`，从请求被接受时开始计时，结束或取消时切回待命目标。未设置时保持至停止。待命和多帧片段不支持这个参数。
  - 可选的 `policy_adapter.sim_only_action_limits` 只对显式标记 `enabled_in: [sim]` 的非待命动作生效。仅在仿真中，整机和策略检查会随已应用的目标同步使用其中的 `max_roll` 和 `max_pitch`。保持动作停止后，起身期间显示 BLEND_OUT，站稳或达到 `recovery_timeout_s` 后恢复普通限制。起身时不接受新动作和规划器接管。三个参数都须是有限正数。不能同时设置 `sim_use_policy_attitude_limits: true`。
  - 可选的 `policy_adapter.velocity_smoothing_joint` 指定 `robot_base.joint_names` 中的一个关节，省略时关闭。仅在 BFM-Zero 推理副本中对该关节速度做三帧加权平均（从旧到新为 1/4、1/2、1/4），当前观测与历史使用同一个值。进入策略、设备时间回退或采样间隔超过 1.5 个推理周期时重新开始，第一帧直通，第二帧取两帧均值。驱动和规划器仍使用原始反馈。
  - 可选的 `policy_adapter.straight_tracking` 需要可靠的世界系基座平面位置和航向。`hip_pitch`、`knee`、`hip_yaw` 各填左右两个关节索引，按机器人顺序编号。纯前进时根据起步直线的横向偏差和航向误差，按两脚前后位置调整送入编码器的髋偏航角，不修改共享步态库。松杆或改向时解除。
- **交互动作接管：** `joint_trajectory` adapter 在 RL 状态内部合并选择性关节轨迹，最终 applied action 回写策略观测；不会创建与 RL 并列的 FSM 状态
- **SONIC 多动作：** 多个参考目录在进入 RL 前统一校验并加载；进入 RL 后保持默认参考首帧，HMI 选择动作时平滑切换参考输入，全身 action 始终由同一个 SONIC 模型输出
- **动态策略切换：** POWER_OFF / DAMP 允许选择策略；HOME / ZERO 锁定当前策略。RL 内同组切换时先清零速度、后台准备目标，旧策略持续控制；准备成功后由当前适配器完成退出并交接。加载失败保留旧策略，状态切换或故障取消待处理交接
- **前置策略链调度：** 目标可配置 `prerequisite: { policy, duration }`。前置策略实际生效、进入 RL 后才计时，模型加载和旧策略运行时间不计入。前置和目标须同组，不支持嵌套前置链。用户只需选择一次，HMI 在确认前持续发送带编号的请求。RL 中撤回该请求时，即使前置策略已经运行，也会立即取消后续切换，保留当前策略并解除本次切换对速度的限制。
- **安全保护：** driver 故障、状态超时、无效数据、姿态超限和 RL 推理/action 超时统一触发安全状态并跨进程锁存
- **状态回传：** `CurrentState()`、`IsZeroReady()`、当前策略和 RL 频率由 control_runtime 组装为 `ControlStatus` 发给 HMI
- **交互取消：** `history_actor` 在待命时确认取消并保持 IDLE；重复取消不重置动作退出进度，尚未执行的动作也可取消。
- **交互状态校验：** 交互元数据无效时保留同一策略最近一次有效交互信息，继续发送当前 FSM、故障和控制状态；切换策略时清除缓存。
- **参数隔离：** damp_kd ≈ policy kd / 5（不同阶段刚度需求不同）

### 机型接入动态策略

已有模型输入协议无需改写。机型保留自己的 `model_io`、观测、关节映射、增益、
`policy_adapter`，只在兼容策略上声明组名、过渡时间和可选前置/返回策略。
组名由机型定义，common 不注册固定模式数，也不识别机型或策略名称。

在各策略既有配置中增加以下字段即可；示例策略名由机型自行替换：

```yaml
stand:
  switch_group: whole_body
  policy_switch: {transition_duration: 0.5}
walk:
  switch_group: whole_body
  policy_switch: {transition_duration: 0.5}
motion:
  switch_group: whole_body
  policy_switch: {transition_duration: 0.0}
  prerequisite: {policy: stand, duration: 2.0}
  return_policy: stand
```

示例省略模型和观测字段；具体时长须匹配各策略的入场要求。

| 当前策略类型 | 收到切换请求后的交接点 |
| --- | --- |
| 普通速度策略，无适配器 | 收到零速度后的有效推理帧 |
| 内置 `ref_motion_phase` 的有限动作 | `motion_length` 结束 |
| `joint_trajectory` | 当前轨迹收回完成 |
| `mjlab` / `protomotions` 参考动作 | 待播放首帧，或当前动作末帧；循环动作等到本轮末帧 |
| 带动作目录的 `sonic` / `supermimic` / `bfm_zero` | 当前动作收回到待命参考 |
| 规划器运行中的 `sonic` / `supermimic` / `bfm_zero` | 规划器收到零速度并回到静止，参考过渡回待命 |
| `stance_motion` / `history_actor` | 退出交互、返回站立或待命分支 |

有限动作可通过 `return_policy` 自动返回另一策略；返回模型准备失败时保留当前控制，
不无限重试加载。手动启动的参考动作在尚未播放时不会触发自动返回。
需要等待较长动作结束时，同时设置 `behavior_manager.policy_switch.timeout_s` 和
`hmi.request_timeout`，后者应更长。超时会报告失败，不强制从动作中途切走。

组名只表示机型允许尝试交接，不转换不同策略的训练观测协议。对于全新输入协议，
仍需实现对应适配器；对于已有协议，不需要在 common 增加机型分支。

MJLab 参考使用世界坐标时，可设置 `policy_adapter.anchor_xy_align: true`：
每次进入策略，把参考首帧的水平位置对齐到机器人当前位置，随后保持该参考原点。
它与 `anchor_yaw_align` 分别控制平移、朝向对齐，不改变参考高度；默认关闭，
继续支持固定场地原点的任务。

## Fixed-Base Trajectory Behavior

`behavior_manager.trajectory.enabled: true` registers `TRAJECTORY` after ZERO.
It requires `robot_base.fixed_base: true` and no `rl_policy`. HOME and ZERO use
the same feedback gates and configured gains as other profiles. TRAJECTORY holds
`behavior_manager.zero_pos` until an interaction request, plays joint-space NPZ
clips, and returns to that pose on completion or cancellation. It runs on the
control loop without policy inference. The RL joint-trajectory adapter shares
the same player and retains its applied-action observation feedback.

`trajectory.catalog` selects the action catalog. Optional `catalog_file` is
relative to the runtime YAML and reuses another configuration's catalog;
source `joint_indices` are mapped through that file's `robot_base.joint_names`
to the active profile's joint names. Missing joints are errors, not skipped.
Motion files resolve against the catalog configuration's `robot_base.robot_dir`.
`trajectory.kp/kd` are optional and otherwise use the ZERO gains.

`trajectory.prepare_on_start: true` opts a fixed-base profile into one-time
POWER_OFF -> HOME -> ZERO -> TRAJECTORY preparation after feedback arrives.
It keeps the HOME timing and ZERO readiness gate, then waits without playing an
action. A fault or explicit state request cancels automatic preparation;
acknowledgement does not re-enable it. The default is false.

`trajectory.return_max_velocity` (rad/s, default 0) limits the nominal return
trajectory to the fixed ready pose. A positive value uses quintic interpolation
and extends `blend_out_duration` as needed. Cancellation retains motor enable
and gains; repeated cancellation does not restart the return. This is a target
speed limit, not a guarantee of measured motor speed or torque; hardware
protections remain active. Keep it at 0 for adapters returning to a moving RL target.

Fixed-base mode disables body-attitude safety checks, not joint or transport
faults. Configure optional sensors explicitly in the hardware backend; a
mathematical default base pose is not an IMU measurement. Operator clients use
the same interaction/cancel requests in RL and TRAJECTORY; locomotion velocity
and policy selection are unavailable in the standalone trajectory profile.

单独播放一个 InstinctMJ 动作时，在 `policy_adapter.reference_file` 中填写相对机型目录的 NPZ 路径，无需配置 `catalog`。使用规划器时仍需通过 `catalog` 提供待命参考。

同一个动作跟踪策略可以由多个菜单动作复用。此时可省略策略级路径，在 `policy_actions.actions` 中为每个动作分别填写 `policy` 和相对机型目录的 `reference_file`。动作级的 `sim_attitude_limits: [roll, pitch]`（弧度）可独立于 `reference_file` 设置。它只在仿真执行该动作时生效，返回待命后恢复原限值，实机保护保持不变。

InstinctMJ 的实时行走使用通用步态规划器。规划器输出 50 Hz 世界系骨盆轨迹和 SDK 关节序列，适配器在规划线程按 `waist_yaw_roll_pitch` 和 `waist_offset`（腰部 roll 坐标系中骨盆到躯干原点的偏移，单位米）转换为躯干轨迹，再按模型关节顺序和 `joint_signs` 映射位置和速度。每次更新沿用规划器的时间和朝向。InstinctMJ 用模型的 `rl_default_pos` 作为规划器待命姿势，避免把落地时的姿势当成站姿。未提供待命姿势的策略继续使用规划器启动时的关节状态。单次动作按起始骨盆朝向对齐，片尾预览保持末帧姿态、速度归零，动作仍按原时长结束并检查站稳状态。
