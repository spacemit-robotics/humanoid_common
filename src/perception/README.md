# 感知输入

每路感知数据独占一个 ZMQ 端点，帧携带采集时间、时钟域、序号和会话标识。各类策略输入共用订阅、超时检查和历史缓存，按机器人状态时间取当前帧或多帧历史，不取未来帧。网页预览走独立端点。

- `rgb/`：相机原始 RGB8，每像素按 R、G、B 排列，第一行是图像顶行。推理端创建并保留 `CameraInput` 订阅对象，每次调用 `Read(frame, timeout_ms)` 读取最新未读帧，再按 `frame.clock` 和 `frame.time` 配对状态；已有订阅器也可直接调用 `DecodeCameraFrame`。这个原始图像接口不转换像素，适用于 VLA。
- MuJoCo 在 `simulation.mujoco.cameras` 列表中配置彩色相机，每项指定 `name`（流名）、`camera`（场景相机）、`endpoint`，可选 `width`、`height`、`fps`、`geom_groups`（可见的 geom 分组，默认用 MuJoCo 的设置）和 `shadows`（渲染阴影，默认 `true`）。没有订阅者时不渲染，渲染用的模型副本在状态流开始前备好；实机发布端可用 `EncodeCameraFrame` 发送同格式数据。设置 `depth: true` 后，driver 进程内的任务（如抓放）可用 `Latest` 取同一次渲染的彩色图、深度图、内参和相机位姿，此时没有订阅者也渲染，对外仍只发布彩色图。深度是无噪声的光轴距离，相机须用 `fovy` 定义。

- `depth/`：单位米的光轴深度。相机分辨率、坐标系、视场、安装位姿和线上 profile 标识由机型 YAML 的数据源配置指定。仿真发布端和策略接收端校验同一份标定。
- MuJoCo 用 `simulation.mujoco.depth_stream` 指定主深度源，用 `additional_depth_streams` 逐项指定其他深度源的 `stream`。附加流使用各自的 `sim_endpoint`。流名不可重复，各路深度与预览的发布端点须互不相同。
- `height_map/`：在指定坐标系中，行沿 +X、列沿 +Y，值是 +Z 高度（米），未知格为 NaN。发送端和接收端需约定网格大小、分辨率和原点。

在机型 YAML 中为数据源设置 `type`、`endpoint`、`clock` 和 `timeout_s`。在策略的 `perception_input` 下用 `stream` 引用该数据源，`term` 指定 RL 观测名。同一种传感器的不同策略可以选不同的处理参数：

| 数据源 `type` | 模型收到的数据 |
| --- | --- |
| `depth` | 以米为单位的深度，可在策略下配置 `depth.steps`，按列出的顺序处理 |
| `height_map` | 按行排列的网格高度（米）；数据源定义 `frame_id/rows/cols/resolution_m/origin_x_m/origin_y_m`。含未知格的帧默认拒收；模型有约定时可用 `height_map.unknown_fill_m` 指定填充值 |
| `body_linear_velocity` | `frame_id` 原点的三维线速度，以该坐标系的 XYZ 轴表达，单位 m/s |
| `rgb` | 数据源指定 `name/width/height`。默认按像素排列 R、G、B，数值为 0–255；模型需要时用 `rgb.layout: chw` 改为按通道排列，用 `rgb.scale` 逐值缩放 |

需要第二路观测时，用 `perception_input.additional_streams: {观测名: 数据源}` 绑定独立端点。各路按同一机器人时间取帧，任一路超时都参与策略的断流保护。
MuJoCo 用 `simulation.mujoco.height_maps` 和 `body_velocities` 列出仿真数据源。每路用 `sim_body` 选刚体原点，或用 `sim_site` 选模型上的测量点。高程相对该点计算，网格只随航向旋转；只采样静态可碰撞地形，不包含机器人。

切换场景时，后台加载线程提前复制静态地形。新场景通过兼容性检查后，物理线程交换地形副本，高程和速度从新会话开始发布，避免将上一场景的落脚框画到新网格上。

深度处理支持以下步骤；直接使用原始深度时配置 `steps: []`。

| 步骤 | 参数 |
| --- | --- |
| `crop` | `[x, y, 宽, 高]`，单位像素 |
| `resize` | `[宽, 高]`，按像素中心做双线性插值 |
| `inpaint` | `[无效深度阈值, 修补半径]`，阈值单位米，半径单位像素 |
| `blur` | `[奇数核大小, sigma]`，高斯平滑 |
| `normalize` | `[最大深度, 无效值替代深度]`，单位米，截到范围后归一化至 0–1 |

各类输入都用 `perception_input.frames` 和 `spacing_s` 指定帧数和采样间隔，默认取一帧。订阅线程完成解码和预处理。未配置 `encoder` 时，观测直接使用处理后的图像；配置时，通过同一 RL 执行器接口运行指定编码器，使用其输出。观测项的顺序、历史长度、模型输入名称仍由策略的 `observation`、`custom_array_dims`、`model_io` 指定。`history_init: repeat_first` 用首个实测状态填满历史，默认沿用执行器自身的初始化方式。

需要跟踪参考动作时可同时配置 `policy_adapter`，由它提供参考数据，感知输入只填自己负责的观测项。两者必须使用这条策略声明的主执行器。可选状态项为 `link_angular_velocity`、`link_gravity`（经 `imu_chain` 变换）、`mapped_joint_position`、`mapped_joint_velocity`（模型顺序和符号）及 `applied_action`。传感器断流后的运控切换由策略的 `input_recovery` 决定。

在 MuJoCo 窗口显示两步落脚采样框时，网格配置 `sim_regions_endpoint`，策略的 `perception_input.sim_region_output` 指向模型导出的两个区域边界。每个框按推理所用的那一帧地形绘制，不参与控制。
