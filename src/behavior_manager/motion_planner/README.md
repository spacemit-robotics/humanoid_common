# motion_planner — 跟踪策略的参考动作规划器

跟踪类策略（SONIC、SuperMimic 等）按参考动作输出全身控制。规划器负责产生参考：
根据遥控指令实时规划，或按任务描述一次生成一段动作。本目录提供规划器接口、类型
注册表、运行宿主以及与跟踪策略的衔接。使用哪些规划器由机型 YAML 登记，进入 RL 后
由操作端启动和停止，也可配置为随策略自动启动。未启动规划器时，跟踪策略的待命参考
和目录动作与未配置规划器时相同。

实时规划器可在 `command.presets` 列出操作端可选的 `key`、`display_name` 和可选的 `heights_cm`（首项为默认高度）。网页和手柄复用同一个目录；更新运行中规划器的参数不重载模型。参数为 `key`，带高度时为 `key:厘米数`。未配置预设时沿用原有的参数接口。

## 组成

| 文件 | 内容 |
| --- | --- |
| `motion_planner.h/.cpp` | 接口 `RealtimePlanner`、`OfflinePlanner`，发布内容 `PlannerOutput`，按 `type` 注册的工厂 |
| `planner_host.h/.cpp` | `PlannerHost`：读取机型登记，在后台线程加载、启动、生成、停止规划器，上报阶段、进度和统计 |
| `planner_binding.h/.cpp` | `PlannerBinding`、`ReferenceSink`：把规划器的发布转换成跟踪策略的参考切换 |
| [`reference/`](reference/reference.h) | `PlannerOutput::reference` 的类型注册、校验、时效和编解码，包含内置的 [隐变量段](reference/latent.h) |
| `../policy_adapter/sonic_motion_planner.cpp` | 已注册的类型 `sonic_planner` |
| `brain_planner.cpp` | 已注册的类型 `brain`，把另一进程发布的运动参考交给跟踪策略 |
| `../../runtime/common/planner_catalog.h` | control 与操作服务共用的登记读取 |

```text
操作端 planner / planner_stop
  → hmi_runtime → Command.planner → control_runtime → StateRL → 跟踪策略 adapter
  → PlannerBinding → PlannerHost → 规划器
规划器发布 → PlannerBinding → ReferenceSink → 跟踪策略的参考
PlannerStatus → ControlStatus.planner → 操作服务 status.planner → 终端 / 网页 / 手柄 / 语音
```

## 规划器类别

| 类别 | `category` | 接口 | 发布内容 | 示例 |
| --- | --- | --- | --- | --- |
| 实时，模型驱动 | `realtime` | `RealtimePlanner`，`Kind::MODEL` | 显式轨迹，沿 RL 时间轴持续更新 | sonic-planner、motion-bricks |
| 实时，决策 | `realtime` | `RealtimePlanner`，`Kind::BEHAVIOR_TREE` | 跟踪策略动作目录中的动作名，也可以是轨迹 | 行为树在起步、慢走、转向、停步之间选择 |
| 实时，大脑 | `realtime` | `RealtimePlanner`，`Kind::MODEL` | 按类型登记的运动参考 | 视觉-语言-动作模型输出跟踪策略解码器的输入 |
| 离线 | `offline` | `OfflinePlanner` | 一段有限长度的轨迹或一个动作名，播放一遍 | kimodo、textop 等按任务描述生成 |

实时规划器从启动运行到停止，运行期间速度指令交给它。离线规划器每次请求生成一段
动作，播放结束后跟踪策略回到待命参考。`Kind` 只写入日志，不影响调度。

`PlannerOutput` 的三种入口互斥。`trajectory` 和 `action` 保留本地显式轨迹和目录动作，
`reference` 可携带任意已注册的实时参考。只有实时规划器可以发布 `reference`。
[隐变量段](#隐变量段) 是内置的一种格式。

`reference/` 单独编译为 `humanoid_motion_reference`。关闭 `HUMANOID_ENABLE_BRAIN` 后，
跟踪策略和本地规划器仍可使用这套参考格式。启用大脑时，[通信模块](../../brain_service/link)
链接同一个参考库，大脑进程无需链接 `behavior_manager`。

## 机型配置

规划器在 YAML 根节点 `motion_planners` 下登记，跟踪策略在 `policy_adapter.planners`
中按名字引用。同一个规划器可以被多个策略引用。

```yaml
motion_planners:
  sonic_planner:
    display_name: SONIC 规划行走
    type: sonic_planner            # 已注册的规划器类型
    category: realtime
    command:
      limits: {min_vx: -0.3, max_vx: 0.8, max_vy: 0.5, max_wz: 0.8}
    prepare_time: 20
    model_path: policy/sonic/planner/planner.onnx   # 其余字段由该类型读取

rl_policy:
  onnx_infer:
    policies:
      sonic:
        policy_adapter:
          type: sonic
          catalog: sonic_actions
          planners: [sonic_planner]
          # auto_planner: sonic_planner   # 可选：进入 RL 后自动启动
```

SONIC 的 `exposed_outputs` 可声明模型的附加输出，供诊断读取，不参与轨迹控制。

| `motion_planners.<名字>` 字段 | 默认 | 含义 |
| --- | --- | --- |
| `type` | 必填 | 规划器类型；未注册时配置加载失败，错误信息列出已注册的类型 |
| `category` | `realtime` | `realtime` 或 `offline`，须与该类型注册的类别一致 |
| `display_name` | 规划器名 | 操作端显示名 |
| `enabled_in` | 全部环境 | `[sim]`、`[real]` 或两者。当前环境未启用的规划器不出现在操作端目录，control 拒绝启动 |
| `command.limits` | 无 | 规划器运行期间速度指令的范围，格式与策略的 `command.limits` 相同；未配置时不接受速度指令 |
| `command.teleop`、`command.smoothing` | 同策略 | 规划器运行期间的遥控档位与服务端平滑，含义与策略的同名字段相同 |
| `preload` | `false` | `true` 时在策略准备阶段加载，加载失败则策略准备失败；一个策略至多一个规划器可设 |
| `keep_loaded` | `true` | 停止后保留已加载的实例，同一次 RL 内再次启动不重新加载 |
| `stop_timeout` | `10` | 停止时等待规划器回到静止的上限 (s)，超时后直接交还参考；`0` 表示一直等待 |
| `prepare_time` | `0` | 加载并完成首次启动的预计耗时 (s)，只用于估计准备进度；`0` 表示未知 |
| `thread` | `motion_planner` | `robot_base.threads` 下的线程配置名，加载规划器前应用到后台线程，规划器在加载时创建的线程继承其核心范围和调度 |

规划器名不超过 63 字节。当前 `sonic`、`supermimic` 和 `bfm_zero` 跟踪 adapter 支持
`policy_adapter.planners`，且必须配置 `catalog`；这里的限制针对负责目录动作播放的
跟踪策略，不限制规划器类型是否依赖模型。`auto_planner` 须是 `planners` 中列出的实时
规划器。旧的 `policy_adapter.planner` 写法不再支持，加载时报错并提示迁移方式。

`bfm_zero` 接受带根位姿和关节位置的实时连续轨迹。第 0 帧供速度差分，
随后至少需要 `encoder.frames` 帧，帧率与 `motion_fps` 一致。每次发布在后台
批量编码。推理线程按轨迹起点取样，连续发布直接替换，进入和退出时按
`transition_duration` 平滑过渡。具名动作仍由手动目录播放。

## 代码驱动动作选择器

Common 内置 `code_driven_action_planner` 是 `realtime` / `behavior_tree` 规划器：它按
限幅后的 `PlannerInput.command` 选择机型动作目录 ID，并通过 `PlannerOutput.action`
请求跟踪 adapter 播放。Common 不加载 CSV、不包含某机型的关节顺序或动作 ID，也不运行
ONNX；动作资源、动作目录 `catalog` 和下列 YAML 配置属于机型包。它可以与任何实现了
目录动作 `ReferenceSink` 的跟踪策略配合；当前 `sonic` 和 `supermimic` adapter 提供此能力。

```yaml
motion_planners:
  action_selector:
    type: code_driven_action_planner
    category: realtime
    command:
      limits:
        min_vx: -1
        max_vx: 1
        min_vy: -1
        max_vy: 1
        min_wz: -1
        max_wz: 1
      teleop:
        slow_limits: [1, 1, 1]
        fast_limits: [1, 1, 1]
      smoothing: false
    joystick_threshold: 0.5
    action_period_s: 1.5
    max_pending_actions: 32
    initial_mode: walk
    mode_ids: [walk]
    modes:
      walk:
        neutral: stand_finite
        forward: walk_forward
        backward: walk_backward
        left: walk_left
        right: walk_right
        turn_left: ""       # 空字符串表示当前机型未提供该动作
        turn_right: ""
    once_actions: [dance_full]

operator_service:
  teleop:
    deadzone: 0

rl_policy:
  onnx_infer:
    policies:
      sonic:
        policy_adapter:
          catalog: sonic_actions
          planners: [action_selector]
```

`command.limits` 必须对三个轴显式给出 `[-1, 1]`，slow/fast `teleop` 倍率必须是
`[1, 1, 1]`，并关闭平滑和 operator deadzone；这是为了让选择阈值对应原始归一化输入，
不能把此专用输入配置套用到模型速度规划器。`mode_ids`、`initial_mode` 和每个模式的
`neutral`、六个方向字段均必填；方向值可为空以禁用该方向，但 neutral 必须是 catalog
中的有限动作。所有非空方向映射和 `once_actions` 也必须指向 catalog 中的有限（非循环）
动作；规划器依赖播放反馈的 `finished` 推进 FIFO，不会主动打断循环动作。`once_actions`
是可通过参数请求的单次动作白名单。可选参数为：

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `joystick_threshold` | `0.5` | 主轴幅值严格大于该阈值才计时 |
| `action_period_s` | `1.5` | 同一方向持续每满该周期入队一个完整动作 |
| `max_pending_actions` | `32` | 待播 FIFO 容量，范围 `[1, 4096]`；满时静默拒绝新请求（丢弃新项、保留已排队项），不提供操作者可见的溢出告警 |

参数 `mode:<id>`、`mode:next`、`mode:previous` 切换后续动作套；`action:<id>` 请求白名单
中的一次性动作，`action:<id>#<数字>` 可区分相同文本的重复请求。Common 只保留最新参数
值，不是可靠的事件队列；快速连续请求仍可能被覆盖。原生规划器 STOP 仍按有限队列收尾，
不提供立即清队列或紧急制动保证。游戏手柄协议未扩展为传递这些参数。

配置 `gait_library` 时，`code_driven_action_planner` 使用连续步态分支。宿主把类型登记为 `BEHAVIOR_TREE`，这里的条件分支直接用 C++ 实现。配置 `mode_ids` 的具名动作选择器有独立的执行路径。

连续步态优先使用启动时的正值骨盆高度。驱动不提供基座位置时，须在同一节点配置正值 `stand_height`（米），取待命参考的骨盆离地高度。缺少有效高度时规划器拒绝启动，避免起停时在零高度和动作库高度之间插值，产生错误的垂直速度。

```mermaid
flowchart TD
    A[摇杆三轴速度与停止请求] --> B{是否要停}
    B -->|是| C[当前周期内选两踝最接近等高的时刻，再收步回站姿]
    B -->|否| D{主要推动一个轴}
    D -->|是| E[按方向与速度选周期，档位边界有回差]
    D -->|否| F[在动作库匹配速度方向、姿态和关节速度]
    E --> G{当前步态仍匹配}
    F --> G
    G -->|是| H[按已经走到的相位续播]
    G -->|否| I[对齐新片段，关节从旧位置与速度过渡]
    H --> J[发布世界坐标参考]
    I --> J
    C --> J
    J --> K[SONIC 或 SuperMimic 跟踪]
```

宿主在策略每个推理步调用规划器。连续步态分支在运动时约每 100 ms 发布未来 60 个 50 Hz 采样点，首末点相隔 1.18 s。关节过渡只在更换参考时计时，常规关节 0.24 s、配置的手臂关节 0.78 s。松杆经过遥控端减速，周期动作继续寻找接下来 0.28 s 内两脚最接近等高的参考帧，腿和根速度用 0.48 s 收住。这里使用的是参考动作的落脚时机；当前规划器没有实际触地检测、失步补步或跌倒恢复分支。模型跟踪与整机故障状态分别由策略和宿主处理。

普通动作 NPZ 每项为至少 60 帧的 50 Hz 动作，二维 C 连续 float32 数组，列依次为机身坐标的前进、侧移、转向速度，世界根位置 xyz、根四元数 wxyz 和 SDK 顺序的关节角。可选的 `cycle_library` 对每帧追加左右踝的高度差绝对值（米），每项保存完整周期及后续 60 帧，跨周期延续根位置和航向。`arm_joints` 使用机型的 SDK 关节索引。

## 大脑规划器 brain

`brain` 是实时规划器。它向大脑进程发布机器人状态和任务指令，接收运动参考。
两个方向各用一条发布/订阅通道，对端未启动或中途重启时规划器不阻塞。
构建由 `HUMANOID_ENABLE_BRAIN` 控制，默认沿用 `HUMANOID_ENABLE_PERCEPTION` 的开关值。
旧机型的 `latent_stream` 仍可用，未指定 `reference_type` 时沿用 `latent/v1`。

跟踪器注册时默认支持规划器。无需私有配置的实现只需提供工厂，禁用规划器可将
`AdapterType::supports_planners` 设为 `false`。构造 `PlannerBinding` 时会核对跟踪器绑定的参考类型。
`Bind<T>(回调, 参数表)` 可声明该类型的约束，例如 SONIC 的隐变量空间、维度和附属关节数。
参数名和字符串值由对应参考格式约定，规划器负责转发。

大脑在待命时也核对类型和双方声明的参数。发现冲突时返回带会话和指令序号的拒绝原因。
规划器将本轮的拒绝原因写入 `PlannerStatus.detail`，进入 `FAILED` 并交还参考。
旧指令的拒绝消息、过期的动作段和无法解码的包会被丢弃。
`max_latency` 和类型声明的 `max_age` 共同限制首次接收的时延，取更小值。
`duration` 是从观测时刻起算的有效时长。持续目标的时长为正无穷，不触发末段超时，
直到被替换、撤回或显式停止。需要持续刷新才能安全执行的参考应设有限时长。

```yaml
motion_planners:
  vla:
    display_name: 视觉语言动作模型
    type: brain
    reference_type: latent/v1
    category: realtime
    state_endpoint: "tcp://*:5581"            # 发布机器人状态和任务指令（绑定）
    action_endpoint: "tcp://127.0.0.1:5582"   # 接收动作段（连接对端）
    max_latency: 1.0           # 动作段到达时距离观测采集的上限 (s)，默认 1.0
    first_chunk_timeout: 10    # 发出指令后等待第一段的上限 (s)，默认 10
    hold_timeout: 0.5          # 最后一段播完后保持末行的上限 (s)，默认 0.5
    command:
      instruction_mode: true   # 可选，默认关闭。空参数等待指令，支持运行中换指令
      presets:                 # 指令模式至少提供一项，group 为可选的网页分组
        - {key: open_door, group: 房门, display_name: 开门, instruction: "open the door in front of you"}
    # instruction: "..."       # 可选：没有预设且启动请求不带参数时使用的任务指令
```

- 指令模式使用现有操作端的 `planner` 请求。`argument` 为空时进入或返回等待指令状态，
  此时规划器处于 `RUNNING`，本体保持待命，`plan_count` 为零，首段计时尚未开始。
  非空参数必须是当前规划器的预设 `key`，由 control 发送相应的 `instruction`。未知键在操作端拒绝。
  参数改变时撤回旧参考，按新指令重新计时和统计，丢弃前一条指令的动作段。操作端用
  `planner.preset_argument` 和 `planner.plan_count` 区分待命、等待首段和执行中。
  `planner_stop` 或失去控制权结束该模式。未配置 `command.limits` 时不接受速度指令。
- 关闭指令模式时，配置了预设的规划器只接受预设键，空参数使用第一项。未配置预设时
  使用原始文本，空参数使用配置的 `instruction`。
- 若规划器依赖附属执行器，在规划器顶层设置 `requires_auxiliary: true`。仿真启动规划器时先发送默认目标，
  最多等待 2 秒仿真控制时间以获取附属关节反馈，超时则取消启动。实机缺少附属关节时直接拒绝启动。
  运行时待命也保持默认目标，退出并完成回位后撤销目标。
- 状态发布：运行期间每个推理步发布一条机器人状态，时间取 `RobotData::time`，时钟域按
  运行环境为 `sim` 或 `robot`。每次启动是一轮新的会话；规划器停止或正在交还参考时
  状态里标明不再等待动作段，对端据此停止推理。
- 收段：动作段的第 0 行对应观测采集时刻。规划器把它换算到 RL 时间轴
  （`start_time_s = 观测时刻 + 当前 RL 时间 − 当前状态时间`），跟踪策略据此跳过推理期间
  已过期的行。以下动作段被丢弃：不属于本轮会话或当前指令的；时钟域不同的；观测时刻
  不晚于已采用的一段的；到达时距观测超过 `max_latency` 或已超出自身行数的。
- 失败：发出指令后 `first_chunk_timeout` 内没有收到可用的动作段，或最后一段限时参考结束后超过
  `hold_timeout` 没有新的一段，规划器进入 `FAILED`，参考回到待命。
- 停止：不等待对端，立即交还参考。
- 统计：`plan_count` 为已采用的动作段数，`last_plan_ms` 为对端上报的推理耗时。每采用一段
  在 `control_brain.csv` 记录观测时刻、到达时的延迟、推理耗时和行数。

收发在规划器自己的工作线程进行，线程配置取 `motion_planners.<名字>.thread`。

## 运行过程

| 阶段 | 含义 |
| --- | --- |
| `IDLE` | 未加载规划器 |
| `LOADING` / `WARMING` | 正在加载 / 模型已加载、正在预热或首次启动；跟踪策略保持待命参考 |
| `GENERATING` | 离线规划器正在生成；跟踪策略保持待命参考 |
| `RUNNING` | 跟踪策略正在跟随规划器的发布 |
| `STOPPING` | 正在回到静止并交还参考，或正在卸载 |
| `READY` | 已加载、未运行，再次启动不需要加载 |
| `FAILED` | 上一次启动、规划或生成失败，原因在 `detail` |

- 启停请求只在 RL 状态、当前策略列出了规划器时处理，其余情况由 control 拒绝并给出原因。
- 启动被拒绝的情形：规划器未被当前策略列出，当前环境未启用，另一个规划器正在占用
  参考，跟踪策略正在执行目录动作或准备切换策略。对正在运行的实时规划器再次发送启动
  请求只更新其 `argument`。
- 加载、预热和生成在宿主的后台线程执行，推理线程不等待。
- 规划器占用参考期间（准备、运行、交还）不接受目录动作请求；目录动作播放期间不接受
  规划器启动请求。
- 停止实时规划器时，宿主持续提交零速度指令，直到规划器的 `Idle()` 返回 true，再过渡
  回待命参考；超过 `stop_timeout` 时直接过渡并记录警告。准备阶段的停止直接取消。
- RL 内切换策略前先请求规划器交还参考，回到待命后再交接。
- 离开 RL 时规划器被卸载，下次进入 RL 后重新加载；`preload: true` 的规划器随下一次
  策略准备加载。
- 加载、启动、规划或生成抛出异常，发布内容不合法（关节数、帧数、非有限值、零四元数，
  隐变量段的维度、行数与数组长度不一致），或跟踪策略无法采用发布内容时，规划器进入
  `FAILED`，参考回到待命，原因写入状态的 `detail` 和 `events.log`。不产生故障，RL 继续
  运行。停止请求清除 `FAILED`。

状态中的数值：

- `progress`：`LOADING` / `WARMING` 时按 `prepare_time` 估计，同一进程内完成过一次加载后
  改用实测耗时，估计值上限 0.95；没有估计依据时为 0，界面显示不定进度。`GENERATING`
  时取离线规划器通过 `report_progress` 上报的值。`RUNNING` 时为目录动作或有限轨迹的
  播放进度，跟随连续轨迹时为 0。
- `plan_count`、`last_plan_ms`：实时规划器 `Stats()` 给出的规划次数和最近一次耗时。
- `plan_rate_hz`：按 2 s 窗口统计的规划频率。
- `reference_remaining_s`：当前轨迹或限时参考相对 RL 时间的余量。持续目标显示 0。

## 新增规划器类型

1. 在 humanoid_common 新增源文件，实现 `RealtimePlanner` 或 `OfflinePlanner`，并在文件
   作用域定义一个 `PlannerTypeRegistration`。把源文件加入 `CMakeLists.txt` 中
   `behavior_manager` 的源文件列表；该库为动态库，加载时完成注册。
2. 在机型 YAML 的 `motion_planners` 登记，并写入跟踪策略的 `policy_adapter.planners`。
3. 操作服务、终端、网页和手柄从 YAML 读取目录，不需要修改。

工厂收到的 `PlannerContext` 包含规划器名、YAML 路径、配置节点 `config_base`、机型资源
目录、机器人关节数和跟踪策略的参考帧率；类型自有的参数从 `config_base` 下读取。

```cpp
// 决策类实时规划器：按速度指令在跟踪策略动作目录的 walk、stop 两个动作之间选择。
class GaitSelector final : public motion_planner::RealtimePlanner {
public:
    explicit GaitSelector(const motion_planner::PlannerContext &) {}

    void Start(const robot_base::RobotData &, double) override {
        current_.clear();
        output_.reset();
        settled_ = true;
    }

    void Update(const motion_planner::PlannerInput &input) override {
        const bool moving = input.command.vx != 0.0F || input.command.wz != 0.0F;
        const bool finished = input.playback.active && input.playback.finished;
        if (moving && (current_ != "walk" || finished)) {
            Select("walk");  // 播完后指令仍在，再播一遍
        } else if (!moving && current_ == "walk") {
            Select("stop");
        }
        // 停步动作播完后才允许交还待命参考。
        settled_ = !moving && current_ != "walk" && (current_.empty() || finished);
    }

    std::shared_ptr<const motion_planner::PlannerOutput> Output() override { return output_; }
    bool Idle() const override { return settled_; }

private:
    void Select(const std::string &action) {
        current_ = action;
        auto output = std::make_shared<motion_planner::PlannerOutput>();
        output->action = action;
        output_ = std::move(output);
    }

    std::string current_;
    std::shared_ptr<const motion_planner::PlannerOutput> output_;
    bool settled_ = true;
};

const motion_planner::PlannerTypeRegistration kGaitSelector("gait_selector", {
    motion_planner::Category::REALTIME,
    motion_planner::Kind::BEHAVIOR_TREE,
    [](const motion_planner::PlannerContext &context) -> std::unique_ptr<motion_planner::Planner> {
        return std::make_unique<GaitSelector>(context);
    },
});
```

接口约定：

- 工厂、`Start`、`Stop`、`Generate` 在宿主的后台线程调用，可以阻塞。
- `Update`、`Output`、`Idle`、`Stats` 在跟踪策略的推理线程每步调用，不得阻塞。模型推理
  等耗时计算放在规划器自己的工作线程，推理线程只交换最新指令和已完成的结果。决策
  逻辑的单步计算在微秒级时可以直接写在 `Update` 中。
- `Output()` 在内容不变时返回同一个对象。每个新对象是一次新的指令：给出动作名时，
  跟踪策略从该动作的首帧起播，重复选择同一个动作也会重新起播。
- 轨迹的关节顺序与 `RobotData::joint_pos` 相同，每帧关节数为 `context.num_dof`，至少两帧。
  实时规划器的 `start_time_s` 是第 0 帧对应的 RL 时间，与 `Start`、`Update` 收到的
  `time_s` 同一时间轴；跟踪策略按该时间轴取帧，超出末帧后保持末帧。
- `frame: WORLD` 的根位姿与 `RobotData::base_pos / base_quat` 同一坐标系；`LOCAL` 的轨迹
  自带坐标系，起播时由跟踪策略把首帧朝向对齐到机器人。
- 动作名取自跟踪策略的动作目录，过渡时长和插值由跟踪策略按目录配置执行。目录中
  没有该动作时规划器进入 `FAILED`。需要自行拼接动作片段的规划器发布轨迹。
- 隐变量段的 `space` 是隐变量空间的标识，`dim` 是每行的维度，`start_time_s` 是第 0 行
  对应的 RL 时间，行间隔 `1 / fps`，超出末行后保持末行。带附属关节目标时 `aux_dim`
  等于机型声明的附属关节数，`aux_target_pos` 与隐变量逐行对应、顺序同
  `robot_base.auxiliary_joints.names`。
- `PlannerInput::playback` 给出跟踪策略对最近一次发布的播放进度和是否播完，决策类
  规划器据此衔接下一个动作。`PlannerInput::command` 已按该规划器的 `command.limits` 限幅。
- 离线规划器的 `Generate` 收到 `argument`（操作端随启动请求传入的文本，最长 255
  字节）和当时的机器人状态，返回的轨迹末帧姿态应接近待命姿态。生成期间检查
  `cancelled`，置位后尽快返回；有进度信息时调用 `report_progress`。访问云端生成服务的
  规划器在 `Generate` 内完成请求和结果转换。

`sonic_motion_planner.cpp` 是模型驱动实时规划器的实现示例。
[`example/behavior_manager/fake_planners.h`](../../../example/behavior_manager/fake_planners.h)
包含各类规划器的最小实现。

## 隐变量段

隐变量段让规划器直接驱动跟踪策略的动作解码器，适用于上层模型的输出就是解码器输入的
情形。跟踪策略和规划器通过 `space` 确认两端使用同一个隐变量空间：同一跟踪模型不同
版本的隐变量互不通用，标识不同的发布被拒绝。

| 环节 | 行为 |
| --- | --- |
| 校验 | `space` 非空、`dim > 0`、数组长度为整行、数值有限；带附属关节目标时行数与隐变量一致。不限制幅值 |
| 接管 | 跟踪策略采用后立即生效，不做过渡：隐变量没有可插值的运动学参考 |
| 取行 | 每个推理步取 `floor((t - start_time_s) × fps)` 行，早于第 0 行取第 0 行，超出末行保持末行 |
| 更新 | 同一规划器的后续发布原位替换上一段，新段的 `start_time_s` 决定从哪一行接续 |
| 交还 | 停止、失败或切换策略时，以机器人的实测姿态为起点按目录的 `transition_duration` 过渡回待命参考；附属关节在同一时长内回到默认位置 |

规划器的输出滞后于它使用的观测时，`start_time_s` 取观测对应的 RL 时间，跟踪策略据此
跳过已经过期的行。隐变量来自另一进程的规划器在自己的工作线程收发数据，`Update` /
`Output` 只交换最新状态和已转换好的发布。

## 跟踪策略接入规划器

跟踪策略的 adapter 实现 `ReferenceSink` 的四个操作，并持有一个 `PlannerBinding`：

| `ReferenceSink` | 跟踪策略的处理 |
| --- | --- |
| `FollowAction(action, t)` | 从当前参考过渡到目录动作并从首帧起播；目录中没有时返回原因 |
| `FollowTrajectory(trajectory, install, finite, replace, t)` | `replace` 为 true 时原位替换上一段连续轨迹；否则从当前参考过渡到该轨迹。`finite` 为 true 时从首帧播放一遍，否则按 `start_time_s` 的时间轴取帧 |
| `Bind<T>(handler)` | 构造时绑定。收到参考后调用 `handler(value, start_time_s, replace, t)`，返回空串表示已采用。连续同类型的替换将 `replace` 置为 true |
| `FollowStandby(t)` | 从当前参考过渡回待命参考 |
| `Playback(t)` | 目录动作或有限轨迹的播放进度和是否播完 |

`FollowAction` / `FollowTrajectory` / `Bind<T>` 绑定的回调 返回非空字符串表示无法采用这次发布，
此时须保持原有参考不变。`Bind<T>` 绑定的回调 收到的对象只在调用期间有效，复制在推理线程
进行，缓冲区须预先分配。整段轨迹在宿主后台校验；需要转换帧格式的策略配置 `prepare_trajectory`，返回一个只交换缓冲区的 `install` 操作。跟踪线程在保留过渡起点后调用它，旧缓冲区由后台回收。

adapter 中的调用点：

- 构造：`LoadHostConfig()` 返回的配置非空时创建 `PlannerBinding`。
- `HandlePlannerRequest()`：`SetRequest()`；`PlannerStatus()`：返回 `Status()`。
- 每个推理步在组装参考输入之前调用 `Step()`，传入限幅后的速度指令、RL 时间，以及
  跟踪策略是否正在执行目录动作或准备切换策略。
- `Engaged()` 为 true 时拒绝目录动作请求，`ReadyForPolicySwitch()` 返回 false；
  `PreparePolicySwitch()` 调用 `RequestRelease()`。
- 进入 RL 调用 `Reset()`，推理线程停止后调用 `Suspend()`。

SONIC 与 SuperMimic adapter 均按此方式接入。SuperMimic 的目标输入只使用与航向无关的
量，根部速度由轨迹的根位姿差分得到。

SONIC adapter 在配置了独立 encoder 且声明 `encoder.latent_space` 时接受隐变量段，单段
最多 1024 行。跟随期间它跳过 encoder 推理，把当前行写入 decoder 的隐变量观测项；
带附属关节目标时按 `robot_base.auxiliary_joints` 的上下限截幅后经
`PolicyAdapter::AuxiliaryTargets()` 交给 `StateRL` 下发。SuperMimic adapter 目前不接受
隐变量段。

## 测试

```bash
ctest -R 'motion_planner|policy_adapter|supermimic|policy_switch' --output-on-failure
```

- `test_motion_planner`：类型注册、发布校验、宿主状态机、准备进度，以及
  `PlannerBinding` 与 `ReferenceSink` 的约定，含隐变量段的接管、替换和拒绝。
- `test_policy_adapter`、`test_supermimic`：SONIC、SuperMimic adapter 跟随三类规划器；
  SONIC 另覆盖隐变量段的取行、附属关节目标和交还，以及 `v1_1` 的 encoder 输入排布。
- `test_policy_switch`：未配置规划器的策略对启停请求的处理。
- `test_reference_extension` 覆盖独立参考类型和跟踪器注册，验证目标替换、超时与退出。
- `test_brain_planner`（`ctest -R latent_stream`）用旧版配置验证 `brain` 规划器对脚本化对端的
  状态发布、收段规则、换指令、超时和重启。
