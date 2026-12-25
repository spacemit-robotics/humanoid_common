# transport — 统一传输模块

跨进程通信接口，负责机器人状态、控制命令、HMI 命令及 Control 状态回传。
完全由 YAML 配置驱动，通过 `transport.type` 在 UDP、SHM 和 DDS 之间切换。

## 接口说明

### 枚举

#### `Role` — 传输角色

| 角色 | 发送 | 接收 |
|------|------|------|
| `DRIVER` | 状态（RobotData） | 控制命令（ControlCmd） |
| `CONTROL` | 控制命令（ControlCmd）+ 运行状态（ControlStatus） | 状态（RobotData）+ 命令（Command） |
| `HMI` | 命令（Command） | 运行状态（ControlStatus） |

### `TransportBase` — 传输接口

| 方法 | 说明 |
|------|------|
| `Create(yaml_path)` | 工厂函数，根据 YAML `transport.type` 创建实例 |
| `Init(yaml_path, role)` | 初始化，指定角色，返回是否成功 |
| `SendState(state)` | 发送机器人状态（DRIVER 使用）|
| `RecvState(state)` | 接收机器人状态（CONTROL 使用）|
| `SendControl(cmd)` | 发送控制命令（CONTROL 使用）|
| `RecvControl(cmd)` | 接收控制命令（DRIVER 使用）|
| `SendCommand(cmd)` | 发送行为命令（HMI 使用）|
| `RecvCommand(cmd)` | 接收行为命令（CONTROL 使用）|
| `SendStatus(status)` | 回传真实 FSM、策略、速度和 RL 频率（CONTROL 使用）|
| `RecvStatus(status)` | 接收 Control 运行状态（HMI 使用）|

HMI v8 命令包的序号字段由互斥操作复用。指定 `switch_policy` 时传递策略请求序号。未指定策略时，按键 1、4、2 对应的坐姿请求传递 `seat_request_sequence`，摇杆回中确认传递 `motion_rearm_sequence`。

坐姿请求采用控制状态包头的 32 位非零序号，重发保持序号不变。带序号的松键通知在传输层使用保留值 9，解码为零键及已结束的请求序号。它不对应新的运动指令。传输包大小不变，使用 C++ `Command` 和 `ControlStatus` 的程序需一起重新编译。

## 依赖

- `robot_base`：RobotData、ControlCmd、Command 数据结构
- 系统库：librt（SHM 需要）
- CycloneDDS、Fast DDS 预编译库（DDS 需要，见[编译 DDS](#编译-dds)）

## 快速开始

### 编译

```bash
source ~/spacemit_robot/build/envsetup.sh
cd application/native/humanoid_common
mm
```

### 编译 DDS

K3 默认编译两种 DDS 实现；PC 默认只编译已安装的实现。PC 不装 DDS 也能使用 UDP 和 SHM。

| 架构 | 来源 | 系统包 |
|------|------|------|
| riscv64 | 构建时从 archive.spacemit.com 下载 CycloneDDS 0.10.5 和 Fast DDS 3.4.2，运行库装入 `lib/humanoid_dds/` | Fast DDS 需要 `libtinyxml2-11` |
| x86_64 | ROS 2 软件包 | `ros-humble-cyclonedds`、`ros-humble-fastrtps` |

x86_64 使用表中的 DDS 包时需要配置 ROS 2 Humble 的 apt 源，编译和运行时不用 `source` ROS 2 环境。
DDS 库装在其他位置时，用 `-DCMAKE_PREFIX_PATH=<目录>` 指定。

没有 DDS 库的平台可以用 `-DHUMANOID_ENABLE_CYCLONEDDS=OFF`、`-DHUMANOID_ENABLE_FASTDDS=OFF` 关闭。

### 运行测试

```bash
cd ~/spacemit_robot
./output/staging/bin/test_transport_executor application/native/humanoid_unitree_g1/config/g1.yaml
```

`ctest -R dds_transport` 测试两种实现各自收发、互通和进程重启。

### 使用示例

参考 [`../../example/transport_executor/test_transport_executor.cpp`](../../example/transport_executor/test_transport_executor.cpp) 了解完整的三角色收发演示。

## 说明

### YAML 配置

参考 [`../../example/transport_executor/config_example.yaml`](../../example/transport_executor/config_example.yaml) 了解完整配置。

```yaml
transport:
  type: udp   # 或 shm、dds

  udp:
    driver_ip: 127.0.0.1
    control_ip: 127.0.0.1
    hmi_ip: 127.0.0.1
    state_port: 8800
    control_port: 8801
    hmi_port: 8802
    status_port: 8803
    feedback_port: 8804  # 可选，未配置或为 0 时禁用 UDP 反馈

  shm:
    prefix: "robot1"
    capacity: 4
    slot_size: 4096

  dds:
    implementation: cyclonedds  # 或 fastdds
    prefix: "robot1"
    domain_id: 42
    interface: 127.0.0.1
    peers: []
```

切换传输方式只需修改 `type` 字段，应用代码无需任何改动。
状态包和控制包为固定布局，分别是 3206 和 2839 字节，其中附属关节各占 32 个槽位；
SHM 的 `slot_size` 须不小于最大的包，UDP 在 1500 字节 MTU 下由 IP 层分片传输。
UDP 发送仿真状态包时，若暂时无法写入，最多等待 2 ms 并重试一次，系统调用被中断时直接重试一次。
重试失败仍向驱动报错。实机状态包、控制指令和其他通道保持单次非阻塞发送。
SHM 的控制通道为 `state`、`control`、`hmi`、`status`。
关节和 IMU 反馈从 driver 发往 HMI，SHM 通道名为 `/hmrs_<prefix>_feedback`。
使用 UDP 时，在两端配置 `transport.udp.feedback_port`，driver 向
`hmi_ip:feedback_port` 发布反馈。该端口须与其他 UDP 通道的端口不同。
反馈包在关节数组前增加了 4 字节 `sim_goals`，第 N−1 位表示当前仿真场景的第 N 个目标已达到，实机为零。
v9 同时更新了状态包、控制包和反馈包。升级时须一起重新编译并重启 driver、control 和 HMI，
跨机运行时也须保证两端使用相同的协议版本。

### DDS 配置

| 字段 | 默认值 | 说明 |
|------|------|------|
| `implementation` | 优先 `cyclonedds`，只编译 Fast DDS 时为 `fastdds` | 可显式选择已编译的实现 |
| `prefix` | `robot_base.name` | 话题名前缀，只能包含字母、数字和下划线；同一 domain 内的同型号机器人需分别指定不同前缀 |
| `domain_id` | `42` | DDS domain（0–232），通信各端必须一致 |
| `interface` | `127.0.0.1` | 本机网卡的 IPv4 地址。默认只在本机通信，跨机器时填局域网地址 |
| `peers` | `[]` | 其他机器的 IPv4 地址。网络支持组播时留空，自动发现 |

话题名为 `hmrs_<prefix>_<通道>`，通道有 `state`、`control`、`hmi`、`status` 和 `feedback`。
数据包与 UDP、SHM 相同，放在类型 `humanoid_transport::Packet` 的字节序列中。
所有话题使用 BEST_EFFORT、VOLATILE、KEEP_LAST 1：接收端只取最新一包，重启的进程不会收到旧命令。
同一话题可以有多个订阅者，互不影响。组播只用于发现，数据按单播发送。
同一台机器在一个 domain 内最多运行 10 个使用本模块的进程。

DDS 由后台线程收包。这些线程默认使用普通调度和进程启动时的 CPU 集合，CPU 占满时接收会延迟。
实机上在 `robot_base.threads` 中增加 `transport_dds`，为它指定 CPU 和调度策略：

```yaml
robot_base:
  threads:
    transport_dds:
      cpu_affinity: [2, 3]
      sched: other
      priority: 0
```

### 传输方式对比

| 特性 | UDP | SHM | DDS |
|------|-----|-----|-----|
| 延迟 | ~50-100 μs | ~1-5 μs | ~80-100 μs |
| 适用频率 | 50-500 Hz | 1000Hz+ | 50-1000 Hz |
| 适用场景 | 跨机器通信 | 单机多进程 | 单机或跨机器，自动发现、多个订阅者 |

K3 本机 500 Hz 单程延迟的中位数 / p99（接收端每 50 μs 轮询一次，空闲系统，30 s 无丢包）：
SHM 28 / 59 μs，UDP 54 / 79 μs，CycloneDDS 80 / 111 μs，Fast DDS 101 / 133 μs。

### 架构

```
src/transport/
├── transport_executor/    # 对外唯一接口模块（libtransport_executor.so）
├── udp/                   # UDP 底层实现（编译进 so，不对外暴露）
├── shm/                   # SHM 底层实现（编译进 so，不对外暴露）
└── dds/                   # DDS 底层实现：CycloneDDS 和 Fast DDS（编译进 libtransport_dds.so，不对外暴露）
```

数据包的编解码集中在 `transport_executor/transport_packet_impl.cpp`，三种实现共用。
`udp` 和 `shm` 的源码直接编译进 `libtransport_executor.so`，不生成独立 `.so`，不对外暴露头文件。
`dds` 编译成 `libtransport_dds.so`，`transport.type` 为 `dds` 时才加载，使用 SHM、UDP 的进程不加载 DDS 库。
