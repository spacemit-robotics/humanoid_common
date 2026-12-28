# 操作服务

`hmi_runtime` 常驻运行，负责外部操作者接入。它调用 `operator_service`，再把经过
身份验证和控制权检查的请求交给内部 transport。状态机、策略推理和最终安全判断仍由
`control_runtime` 负责；driver 与 sim2sim 不依赖本模块。

```text
终端 / 本机手柄 / Android App / 浏览器
            ↓ WebSocket JSON v1
       hmi_runtime
            ↓ operator_service
       内部 SHM / UDP / DDS
            ↓
       control_runtime
            ↓
       driver_runtime
```

## 目录与接口

- `include/operator_client.h`：C++ 客户端接口，安装为 `liboperator_client.so`。
- `include/operator_types.h`：机型无关的请求结果、状态、策略和动作类型。
- `src/operator_service/service/`：控制权、超时、确认逻辑和 HTTP/WebSocket 服务。
- `src/operator_service/protocol/`：内部 JSON 编解码；不暴露 robot_base 类型。
- `clients/terminal/`：独立终端程序 `hmi_tui`，四页 ANSI 界面在 `terminal_ui.cpp` 中。
- `clients/web/`：服务端提供的静态网页，包含手机布局和扫码配对。
- `clients/gamepad/`：evdev 输入、可配置按键和摇杆、可选震动。
- `clients/android/` 负责 Android 热点连接和扫码配对，动作预览与遥控均使用网页操作台。

Android App 内嵌同一套网页，也通过 WebSocket 调用操作服务。
浏览器/Android 不直接读写 SHM，C++ 客户端也不链接 transport、RL 或电机库。

机型可用 `operator_service.camera_preview: {policy: ..., port: ...}` 指定单策略预览和本地 WebRTC 网关；多策略使用 `camera_preview.sources`，各项以 `policy` 注册。服务按已接管的策略选择网关路径 `preview_<policy>`。
仿真源可再指定 `planner`，只在该策略下的指定规划器处于 `RUNNING` 时使用 `preview_<policy>_<planner>`，退出时关闭。
HMI 将有权限的网页会话的 SDP 协商请求转给回环地址上对应视频流的 WHEP 接口，不转发视频数据。
实机和仿真使用同一页面；切离该策略、故障、会话断开或退出管理时关闭对应视频会话。
观看无需接管控制权。

## 启动与配对

```bash
hmi_runtime /absolute/path/robot.yaml --sim
hmi_tui --connection "$HOME/.local/state/humanoid-operator/robot/connection.json"
```

仿真与实机使用同一套 TUI、网页、App 和手柄入口，默认监听回环地址。
手机连接仿真时同样需要显式配置 `--listen` 和可达的 `--public-url`；
`--sim`、`--real` 不改变客户端能力，driver 后端仍由启动方式选择。

`--terminal-only` 或 `operator_service.terminal_only: true` 可让实机仅使用本机客户端，
绑定回环地址且不提供网页和二维码，不影响 driver 后端。

服务输出本地 connection 文件路径。该文件和实例锁位于当前用户专属目录，目录
`0700`、凭据文件 `0600`。默认使用 `$HOME/.local/state/humanoid-operator/<robot>/`，
支持 `XDG_STATE_HOME`；不依赖登录终端的 `XDG_RUNTIME_DIR`。客户端与服务应使用同一
普通用户，不必为了接入 HMI 提权。connection 文件退出后移除，实机认证凭据与二维码保留。

实机默认只监听 `127.0.0.1`。手机接入时，显式开放机器人内网并配置固定入口：

```bash
# ROBOT_LAN_IP 换成机器人在局域网中的地址
hmi_runtime /absolute/path/robot.yaml --real --listen 0.0.0.0 --public-url http://ROBOT_LAN_IP:8765
hmi_runtime /absolute/path/robot.yaml --real --export-pairing --public-url http://ROBOT_LAN_IP:8765
```

手机先连接机器人 Wi-Fi，再扫描 `access.svg` 配对，不需要手填凭据。
固定二维码包含地址和访问凭据，可打印供受信任操作者使用，不依赖
终端显示。网页右上角也可查看、下载二维码。地址和凭据不变时重启无需重印。
`public_url` 应使用固定 IP 或可解析的固定主机名；写入 YAML 后，无界面自启动执行
同一条 `hmi_runtime robot.yaml` 即可。

凭据首次随机生成，私有保存为 `credential`，跨重启保留。未配置管理员密码时，二维码等同
操作钥匙，不应公开发布；扫描后仍须显式申请控制权，扫码本身不触发上电。浏览器只在当前标签页的 sessionStorage
保留连接凭据，自动移除地址栏中的凭据，不写 localStorage。本机自动连接接口和
`/pairing.svg` 只允许回环地址、正确 Host 和同源请求。普通局域网仍需已有配对凭据。

实机网页可从同一服务下载 `/downloads/SpacemiT-Operator.apk`，支持 GET/HEAD，文件位于
`operator_web/downloads/`。这是不含凭据的安装包，不要求操作权限；下载不授予控制权。
APK 缺失时返回 404，网页隐藏下载按钮；`terminal-only` 不提供下载入口。
Android 客户端（0.2.3 及以上）在连接前读取网页头部的 `spacemit-operator-apk` 版本信息，提示更新。
发布时同时更新安装包和版本文件，见 [App 更新](../../clients/android/README.md#app-更新)。
更新检查不使用配对凭据，不申请控制权。

YAML `operator_service.voice_chat_port` 大于 0 时，扫码首页默认语音，底部保留管理员入口。
手机浏览器只在 HTTPS 页面里允许录音，所以语音由机器人上的语音服务提供：它给本控制台套一层 HTTPS
（除 `/voice/` 外的请求原样转发到本服务，含 WebSocket），并提供语音面板 `/voice/panel.js`。网页在 HTTPS
下加载面板；HTTP 入口提供语音链接，经该端口跳到 HTTPS 版（令牌在 `#` 片段里，不发给服务器），
不用重新配对。语音动作由语音服务自己申请控制权；状态里的控制者 `voice#<会话号>` 显示为「语音」。
动作尚未收回时管理员页面不允许退出管理；取消并收回后再退出。App 保留管理员控制，语音使用浏览器扫码。
HTTP/WS 没有链路加密，只用于受信任局域网，不要暴露到公网。网页按钮显示的是
control 实际回报的状态，不把“已受理”当作“已完成”。

### 专用热点直连

默认关闭。仅在实机的专用、受密码保护的 Wi-Fi 热点上启用。
启用后能接入该热点的设备均可发起普通操作会话。未配置管理员密码时，
这些设备也可申请控制权。不要在办公网、共享网络或普通 Wi-Fi 客户端连接上启用。

机型可在 `operator_service.hotspot_profile_name` 填写专用 AP 的 NetworkManager
连接名（`connection.id`，可能与手机看到的 SSID 不同）。用 `nmcli -f NAME,UUID,DEVICE connection show`
核对名称是否唯一。HMI 仅在 `--real` 网络模式启动时按名称查找一次，要求连接类型为
Wi-Fi、模式为 AP、密钥管理为 `wpa-psk` 或 `sae`。查询不读取密码。缺少 `nmcli` 或
`timeout`、查询失败、重名或配置不符时仍可扫码。更改热点配置后需重启 HMI 重新识别。
配置 `operator_service.hotspot_profile_uuid` 后，HMI 只使用该 UUID，不再按名称查找，请自行核对。
重建热点配置会改变 UUID，需要同步更新该项。要改用名称查找，请删除该项并重启 HMI。

将 `operator_service.public_url` 配置为该热点实际的 HTTP IPv4 网关地址及服务端口，
例如 `http://GATEWAY_IP:8766`（将 `GATEWAY_IP` 替换为实际地址），并确保服务监听该地址。
指定热点名称不会修改监听地址或创建热点。

[Android 客户端](../../clients/android/README.md) 只探测 Wi-Fi 网关。
`GET /api/v1/hotspot` 只返回应用标识和协议版本。服务在探测和 WebSocket 握手时
分别检查本地地址、Host、对端同网段、无线网卡的 ARP 邻居和 NetworkManager 活动配置。
握手还要求匹配 Origin。检查通过的会话才可在 hello 使用 `hotspot` 选择直连。
这类会话不能通过 `pairing` 获取长期二维码，仍执行管理员权限和控制权租约检查。
缺少网卡信息或配置不匹配时使用常规扫码配对。`terminal-only` 不提供热点入口。

### 管理员权限

配置 `operator_service.admin_password_hash` 可限制公开扫码凭据只能查看状态、访问语音，
管理员登录后才能申请控制权或发送命令。格式为 `pbkdf2-sha256:100000:<32位盐hex>:<64位摘要hex>`；
使用随机盐生成，不能填写明文密码。密码验证在后台执行，每 30 秒最多尝试 5 次。
手机浏览器使用语音 HTTPS 入口输入密码；App 也可扫描 HTTPS 二维码，HTTP 入口仅可用于受信任内网。
服务另存私有的 `credential.control`；本机 `connection.json.token` 供 TUI/MCP 使用，
`public_token` 供语音网页和二维码使用。公开二维码不变，私有控制令牌不得进入网页或二维码。
管理员授权只在当前连接有效，断线后重新登录；登录不自动获取控制权。

## 操作与安全边界

- 登录可查看状态，只有一个客户端能持有控制权；接管是显式操作，不抢占其他操作者。
- 网页控制权栏显示已确认的持有者，如“手柄已接管控制权”；横屏移动页也显示，
  释放后恢复“无人持有”，状态过期显示“等待状态确认”。
- 默认控制权有效期 1000 ms，客户端存活期间续租。速度另有有效期，默认 300 ms。
- 只有当前持有者能切换状态（包括 POWER_OFF、DAMP）、选择策略、遥控、操作动作与规划器或确认故障。
- 松手或速度指令过期时，服务端将目标速度归零并按配置减速。释放控制权、断连或租约过期还会取消待处理请求和交互动作，不自动掉电。
- POWER_OFF/DAMP、离开 RL、控制反馈过期或故障会立即清零速度。control 的故障保护独立于客户端控制权。
- 选择坐姿启动后，POWER_OFF 的 `seat_ready` 表示姿态允许进入阻尼。未就绪时网页保持阻尼按钮禁用，控制服务拒绝该上电请求。坐姿上电、复位、起身请求等待确认期间若条件失效，控制服务会取消请求。调整后需重新点击。上电后仍可优先请求阻尼或掉电。
- 坐姿上电、复位或起身时，服务沿用允许本次操作的控制状态包序号。操作服务重启或换机后仍由控制端提供序号。心跳重发保持原编号，操作结束后在空闲心跳中通知控制器忽略已结束的请求。网页和其他操作端无需自行生成序号。
- HOME/ZERO/RL 不跳过前置状态，进入 RL 前 ZERO 必须已到位。
- 策略在 POWER_OFF/DAMP 可选；RL 中仅允许切换到同一非空 `switch_group` 的策略。
  control 等待零速度、动作结束和新策略准备完成后执行切换。策略与动作列表及速度范围均读取 YAML。
- 策略、动作和规划器的目录按 control 回传的运行环境（仿真 / 实机）过滤，当前环境未启用的
  条目不列出，对应请求返回 `unavailable`；环境变化后目录版本更新，客户端重新读取。
- 当前策略登记了规划器时，控制客户端可在 RL 中启动和停止规划器。规划器占用参考期间
  （加载、预热、生成、运行、停止）动作请求返回 `not_ready`，动作播放期间规划器启动请求
  返回 `not_ready`。实时规划器运行时速度范围、档位和平滑取该规划器的配置。释放控制权或
  断连时速度归零，实时规划器继续运行并保持站立；离线规划器正在生成或播放的动作被停止。
- 请求超时只说明未获确认，不自动重试；操作者应查看真实状态。重新连接不恢复旧命令。
- 返座请求等待进入 HOME 的时间上限为 `min(hmi.request_timeout, 2 × hmi.status_timeout)`，覆盖一帧在途状态和下一帧确认。等待期间若返座条件失效或收到非零速度输入，服务停止重发。已进入 HOME 后，请按实际姿态和进度判断是否坐稳，摇杆无法中断已经开始的返座动作。
- HMI 心跳与客户端控制权分开，HMI 进程存活不能替客户端续租。

Web/WebView 的连接恢复与运动输入分开：速度回执延迟或缺失不暂停输入、不关闭连接，
请求记录到期后丢弃；服务明确拒绝时仍清除被拒绝的输入。短暂网页刷新停顿和窗口
尺寸变化保留当前按键。连续 1 秒没有状态时暂停输入，保留页面和配对；
状态连续 5 秒不更新才替换连接。
建立连接超时或连接关闭后按 0.5、1、2、4、5 秒间隔自动重试，之后维持每 5 秒重试。
恢复连接只重新验证身份、读取状态，不自动接管或重发速度、状态切换、动作请求。
页面进入后台会撤销输入、释放控制权，回到前台恢复连接；主动点“断开”后不自动
重连，凭据失效则显示重新配对入口。正常网络恢复不要求再次扫码。

### 语音、导航和人工交接

设置 `operator_service.managed_motion: true` 后，Web 与 Android 的控制权栏会显示持有者、语音授权、收回进度及导航暂停状态。默认关闭。人工客户端通过 `acquire`、`renew` 和 `release` 操作，两个操作者之间不能强抢。

自定义路径时，配对凭据、启用的角色凭据、二维码、连接文件和连接锁文件（`.lock`）须指向不同文件，也不能用作彼此的父目录。启动时先按已有目录和文件的设备号、inode 及剩余路径检查冲突，再创建目录。路径含有 `./`、`../` 或绑定挂载时也会检查。新建的各级目录仅允许当前用户访问。服务不会修改已有目录的权限。

管理端可在 WebSocket `hello.args` 里传 `voice_monitor: true`。服务端在每次发送状态时检查管理权限和当前语音会话。只有通过检查且已订阅的连接会收到 `status.automation.voice_activity`。订阅不影响语音运动授权和控制租约。

已注册的语音连接可在 `status.args.voice_events` 附带诊断事件。每次最多 8 条，每条只含 `kind` 和 `text`。文本限制为 480 个 UTF-8 字节，类型为收音阶段 `stage`、唤醒词处理前的原文 `raw`、整句识别 `heard`、意图 `intent`、动作进度 `action` 或应答 `reply`。`clear` 清空记录。服务只在内存保留最近 30 秒的 12 条事件，按时间顺序推送，语音会话断开或超时即清空。无效事件会被忽略，不影响心跳和控制。面板信息来自语音端，实际运动状态以控制器反馈为准。

启用后，本机私有连接文件增加 `voice_token` 和 `navigation_token`。二维码和网页配对不分发这两个字段。不要把整份连接文件复制到导航板。语音程序在另一块板上时，只向它分发 `voice_token`。升级 `humanoid_common` 时须同步升级 `voice` 和 `g1_ros_cmd_vel` 客户端。语音重连后仍需人工重新授权动作。纯终端模式每次启动都生成临时凭据。

**配对模式下，服务正常退出时只删除连接文件（`connection_file`），保留主凭据和角色凭据。** 重启会复用已有凭据。恢复备份时，各启用角色的凭据内容必须互不相同。重复时服务会拒绝启动并提示需要轮换的文件后缀。

如需单独轮换，请先停止服务，核对 `operator_service.credential_file` 的实际路径，再手动删除需要轮换的那一个文件。重启服务后，先确认服务已补建缺失的凭据文件（权限 `0600`），再按下表更新客户端。表中以主凭据文件名 `credential` 为例。使用自定义路径时，将角色后缀追加到完整文件名。

| 凭据文件 | 用途 | 轮换后要做的事 |
| --- | --- | --- |
| `credential.voice` | 语音 | 只向语音客户端分发新的 `voice_token`。 |
| `credential.navigation` | 导航 | 只向导航速度桥分发新的 `navigation_token`。 |
| `credential.control` | 配置管理员密码时的本机控制 | 让 TUI/MCP 重新读取连接文件中的 `token`。管理员密码和配对二维码保持不变。 |
| `credential` | 主配对凭据 | 更换旧二维码，让使用旧凭据的客户端重新配对。未配置管理员密码时，TUI/MCP 也需重新读取 `token`。 |

- 语音连接先用 `voice_register` 传入支持的 `policies`，每秒内至少主动查询一次 `status`。可持续对话。动作授权仅在无持有者、当前 RL 策略受支持、规划器空闲且反馈已收稳时开放。执行动作时持有租约，可请求目录动作、取消动作和自行撤权，不能授权自己、发速度或切状态。
- 策略用 `voice_action_policies` 按优先顺序列举语音可切换目标，用 `voice_actions` 指定本策略可接受的语音动作键。未配置时分别拒绝切换和点播，人工菜单与取消操作不受影响。持权的语音连接仅可在站稳时请求同组且已注册的指定目标，并在同一租约内切回出发策略。仅目标和请求序号匹配的切换保留授权。加载中撤回请求会放弃迟到的切换结果。
- 目标配置了 `prerequisite` 时，控制器在 `PREPARING` 期间可以先运行指定的前置策略。服务核对目标、请求序号和实际策略后，仅向持权的语音会话返回 `status.automation.voice_prerequisite`（前置策略名）。该阶段允许续租，禁止点播。实际策略到达目标并收到对应的 `READY` 后才完成切换。
- 导航连接仅能控制速度。语音仅对话时允许导航，语音已授权时禁止导航。导航持权时拒绝语音授权。强制接管导航、持权断线或超时会暂停速度桥，人工交权后须显式恢复。先在 Nav2 取消旧目标，速度桥无权取消上游任务。
- 人工接管立即更换持有者并撤销语音授权。播放中的交互动作由控制器取消并收回，行走速度由策略或服务减到零。等待交接时允许续租、释放、阻尼和掉电，其他运动请求被拒绝且不排队。RL 中要求交互空闲、目标与指令及运控回报速度持续归零至少 200 ms，关节与 IMU 反馈有效且持续更新。导航交接允许步态在零速时原地踏步。语音授权和语音动作交接还要求每个关节的绝对速度和 IMU 角速度模长分别不超过 0.5 和 0.2 rad/s，持续至少 200 ms。授权和接管不改变底层保护参数。
- 收稳窗口要求驱动首次收到样本的时间和服务本地收到反馈的时间都覆盖至少 200 ms。只统计本次交接和最近一次恢复静止之后的新样本。任何一帧非零速度、忙碌动作或待处理的动作命令都会中断计时。重复转发不延长窗口，驱动时间回退或反馈过期后须重新计时。

启用后 `status.automation` 提供 `source`（`none/manual/voice/navigation`）、`voice`（`offline/chat/armed`）、`revision`、`returning`（交接中）、`braking`（导航减速中）、`navigation_paused`、`can_grant` 和 `can_resume`。语音用 `registered` 识别自身会话，用 `grant` 识别本次授权，零表示未授权。以下请求使用同一 WebSocket v1 协议。

| 请求 | 发起方 | 参数与效果 |
| --- | --- | --- |
| `voice_register` / `voice_disarm` | 语音 | 注册时传 `policies` 字符串数组。撤权不带参数，已持权时同时收回动作。 |
| `voice_grant` | 人工 | 授权当前语音会话，非本次语音请求的策略切换、人工持权、故障和失联会撤权。 |
| `takeover` | 人工 | 收回已授权的语音或暂停导航并接管，不抢其他人工客户端。 |
| `navigation_resume` | 人工 | 无人持权且已收稳时解除速度桥暂停，不重发旧速度。 |
| `acquire` | 语音或导航 | 申请本角色的独占控制权。 |

上述三项人工操作和自动客户端的 `acquire` 都要传入最近一次状态的 `args.revision`。持有者或授权变化后，旧请求被拒绝，禁止用新版本号自动重放。配有管理员密码时，人工操作要求管理员权限。

### Web 与 Android 遥控

默认使用方向按键，支持双指同时按住；快慢档填入速度预设，也可在输入框中调整。
桌面 W/S/A/D 控制平移，J/L 转向。双摇杆布局适合横屏：左杆平移、右杆转向，
推幅线性映射当前档位限额；两侧独立回零，不使用按键页的手填速度。

两种布局共用 50 ms 速度发送周期。计算和发送不等待速度回执；未确认请求到期丢弃，
服务拒绝时清除相关输入。发送缓冲未清空时不追加中间速度，恢复后发送最新目标，
包括松手的零目标。摇杆仅增加空间死区与范围裁剪，不额外增加时间滤波。

`operator_service.teleop` 配置档位和服务端加减速度：

```yaml
operator_service:
  teleop:
    slow_limits: [0.3, 0.15, 0.5]  # vx/vy: m/s，wz: rad/s
    fast_limits: [0.8, 0.3, 1.0]
    acceleration: [1.0, 1.0, 2.0]  # m/s²、m/s²、rad/s²
    deceleration: [2.0, 2.0, 4.0]
```

上述数值为配置示例。档位为双向幅值上限，与策略的各方向 `command.limits` 取交集。
未配置档位时使用策略最大幅值的 40%/100%；未配置加减速度时采用上例值。
零限速方向不可操作，切换策略后重新计算范围。

各策略可在 `command.teleop` 中配置 `slow_limits`、`fast_limits`，分别覆盖全局同名档位。
数值仍与该策略的 `command.limits` 取交集，网页、WebView、手柄和 TUI 共用这些配置。
两档实际范围相同时，网页隐藏快慢档按钮；机型也应省略该策略的手柄档位切换绑定。
切换策略时，网页按新策略的档位重新填写速度，不沿用上一策略的较低数值。

客户端发送方向/推幅，服务端按当前策略和档位换算目标，在自己的时钟上按斜坡加减速，反向先降到零再加速。
客户端不做时间平滑，也不等待上一条速度回执。目标速度、发给 control 的速度与 control 实际采用速度分别回报。
策略配置 `command.smoothing: false` 时直接传递目标，由策略处理缓变，配置名也可以写作 `command.client_smoothing`。
默认启用服务端平滑。目录中的 `service_smoothing` 表示此配置，`client_smoothing` 固定为 false。

当前策略登记了规划器时，网页在 RL 中显示规划器面板：选择规划器后点“启动”，离线
规划器另有一个任务描述输入框。加载、预热和生成期间显示进度条，control 没有进度估计
时显示不定进度；运行期间显示规划次数、单次耗时、每秒规划次数和参考余量。规划器
运行时方向键和摇杆的速度范围、快慢档切换为该规划器的配置，点“停止”后回到待命并恢复
策略自身的范围。规划器失败时面板显示原因，点“停止”清除。旁观者只看到状态。

切换页面、失焦、进入后台、释放控制权或故障会清除旧输入；重新连接不恢复旧动作。
桌面空格将目标速度归零，不取消动作、不释放控制权。
页面刷新异常清除输入并提示错误，但不关闭正常连接。诊断 `client_event` 记录方向按下、
页面离开、脚本异常和速度拒绝，不授予控制权或发送运动命令。

### 动作预览

网页和 [Android](../../clients/android/README.md#动作预览) 共用预览窗口。机型负责选择动作、
提供清单和视频。在机型配置中用 `operator_service.action_preview_root` 指定资源目录。
相对路径以 `robot_base.robot_dir` 为基准，支持绝对路径。未指定目录、目录配置为空或使用
`terminal-only` 模式时关闭预览，客户端不会请求清单或视频。

HMI 通过 GET/HEAD 提供以下静态资源，无需配对凭据。目录中只能放可向局域网公开的内容。

- `/action-previews/manifest.json` 对应根目录的清单。客户端接受最大 256 KiB 的 JSON，
  要求 `version` 为 1、`robot` 与当前机型一致。`actions` 对象以 `<策略名>.<动作键>` 索引，
  独立轨迹菜单直接使用动作键。只匹配当前环境的菜单，显示名称取自该菜单。
- 每条记录提供 `sha256`（64 位小写十六进制）、`bytes`（视频字节数，最小 1 字节，最大 8 MiB）
  和 `source`（`reference` 运动学、`trace` 仿真轨迹或 `simulation` 闭环仿真）。
  客户端按哈希读取 `/action-previews/clips/<sha256>.mp4`，多个动作可以复用一个文件。

在同一目录更新视频和清单后，重新连接即可读取新清单，无需重启 HMI。
缺少清单或没有匹配动作时隐藏入口，播放预览不发送动作命令。

### 终端

终端按 `L` 接管，右箭头依次前进，左箭头退回；`p` 选策略，`A` 选动作，`N` 选规划器，`G` 开始
手动参考动作，`v` 进入速度页。速度页保留 `Q/W/E`、`A/S/D` 六键，按当前档位持续移动；`B` 切换快慢档，空格将目标归零，
`U` 释放控制权，`X` 确认故障，`Ctrl+C` 退出。速度页 `Esc` 清零后返回。
终端没有松键事件，松开按键不会停，须按空格；退出速度页清除方向。终端不承担扫码入口显示。
网页动作列表旁的方块按钮与终端 `C` 都发送 `cancel`，取消当前动作并按配置收回，不掉电。
规划器准备、运行或失败时，终端 `C` 改为发送 `planner_stop`。主页面显示规划器的阶段、
准备进度、单次规划耗时和每秒规划次数；速度页的范围随运行中的规划器切换。
终端不提供离线规划器的任务描述输入。

服务在 HMI 日志会话的 `events.log` 记录接管、释放、状态/策略/动作请求及确认结果。
不记录 token、二维码内容或每次速度心跳。完整控制与硬件轨迹见 control/driver 日志。
在线状态要求 control 状态新鲜且已收到 HMI 心跳，不把单向状态接收当成完整控制链路。

### 离线音频

可选 `operator_audio` 在独立普通优先级进程观察已确认状态，播放 `audio_prompts`
配置的离线文件。支持 `state.*`、`policy.*`、`planner.*`、`action.*`、`preset.*`、`fault`、
`control.acquired/released`、`gamepad.connected/disconnected` 和服务事件；未配置的键不播。
服务事件由启动器调用 `--once`；其他事件订阅本机操作服务。

```bash
operator_audio robot.yaml --connection connection.json --dry-run
operator_audio robot.yaml --once service.ready --dry-run
```

`policy.*` 在成功进入 RL 或 RL 内完成策略切换时触发，不在发送请求时触发。
`planner.<名字>` 在该规划器进入运行、开始接管参考时触发，加载和预热期间不触发。
`audio_prompts.fault_repeat_interval_s` 设置锁存故障的重复间隔，默认 0 关闭重复；
锁存清除或状态失联时取消待播及正在播放的故障提示。

动作配乐可配置 `{file: clip.wav, music: true, max_play_seconds: 30}`；动作完成、
取消、故障、退出 RL 或状态失联时停止。`prefix: intro.wav` 表示先播前奏再播 `file`，
前奏失败或配乐被取消时不续播。机器人动作不等待音频完成。
普通提示使用短播放期限，播放子进程失败不影响控制进程。

配置 `operator_gamepad` 时，音频进程只读观察设备路径和 VID/PID，连接/挂断分别触发
手柄提示；不读取按键，不把静止输入或 HMI 重连当作设备断开，启动时未连接不播断开。

可选的 `operator_audio` 只读观察已确认的全局 `owner`：从空变为持有者产生
`control.acquired`，变为空产生 `control.released`；直接换持有者仅产生新的接管提示。
可在 `audio_prompts.clips` 绑定音频。页面连接、接管请求被拒绝、重复状态和续租
均不触发；音频观察器初次连接或重连只记录当前值，不重播旧事件。
这与 `gamepad.connected/disconnected` 的输入设备连接提示分开，不改变控制权或超时处理。

使用语音控制时，音频进程从同一帧读取 `automation.voice` 与 `automation.source`。
语音已授权或正在持权期间，由语音前端负责应答。本地播放器终止正在播放的普通提示，
丢弃队列，并持续跟踪状态，避免回切后补播接管、策略名或动作名。故障、掉电与安全
状态提示保留。人工接管时立即恢复普通提示。

## 外部协议

WebSocket 路径 `/api/v1/ws`；JSON UTF-8 文本，版本 `v: 1`。建立连接后先验证身份：

```json
{"v":1,"id":1,"op":"hello","args":{"token":"OPERATOR_CREDENTIAL","name":"app"}}
```

`id` 是当前连接内严格递增的正整数，最大为 JavaScript 安全整数；不可重放。回复沿用同一
`id`，包含 `ok/code/message/data`；每 100 ms 主动推送 `event: "status"`。

| op | args | 作用 |
| --- | --- | --- |
| acquire / renew / release | `{}` | 申请、续租、释放控制权 |
| status / catalog / pairing | `{}` | 当前状态、能力目录、固定入口二维码 |
| subscribe_robot_feedback | `{"enabled":true}` | 订阅只读关节与 IMU 反馈；false 取消订阅，不申请控制权 |
| admin_login / admin_logout | `{"password":"..."}` / `{}` | 验证管理员密码、退出管理并释放本会话控制权 |
| state | `{"state":"ZERO"}` | 请求状态切换，返回请求序号 |
| policy | `{"policy":"name"}` | 请求切换策略 |
| velocity | `{"vx":0.1,"vy":0,"wz":0,"valid_for_ms":300}` | 短期速度指令，服务按策略范围限幅 |
| teleop | `{"vx":1,"vy":0,"wz":0,"valid_for_ms":300}` | 归一化方向/推幅，范围 -1..1，由服务端换算档位和平滑 |
| preset | `{"name":"fast"}` | 持有者选择 slow/fast，成功后在状态和语音中确认 |
| interaction / cancel | `{"action":"key"}` / `{}` | 开始、取消交互动作 |
| planner / planner_stop | `{"name":"key","argument":"..."}` / `{}` | 启动、停止当前策略登记的规划器；`argument` 可省略，离线规划器用它传任务描述，最长 255 字节 |
| instruction_mic | `{"action":"start"}`、`{"action":"finish"}` 或 `{"action":"cancel"}` | 仿真指令面板按住录音、松开转写或取消。仅在持权、RL 和指令规划器运行时可用。转写返回 `data.text`，不直接下发动作 |
| reference_start | `{}` | 开始手动参考动作 |
| ack | `{}` | POWER_OFF 下确认已解除的锁存故障 |

可选的板端麦克风需要配置 `operator_service.instruction_asr_port` 和进程环境变量 `HUMANOID_ASR_TOKEN`。
HMI 只向网页公布 `catalog.instruction_asr`。每次按住时，HMI 向控制机单独建立一条短连接，发送令牌行，
收到 `ready` 后提示录音。松开时发送单字节 `E`，板端返回一行 `{"text":"..."}`。连接关闭即取消。
语音服务不持有控制权，网页将整句与预设的 `display_name`、`aliases` 进行唯一匹配，复用同一 `planner` 请求。
识别期间失权、离开仿真、切换指令或取消都会废弃结果。通道只用于可信专网或点对点 VPN。

指令模式的预设可选配 `sim_goal`（1–32），对应仿真场景 MJCF 的 `<custom>` 中名为 `sim_goal_N` 的文本。
driver 在当前场景持续检查条件。HMI 确认该预设已被 control 接受后，收到对应条件成立的新反馈时，
发送同一规划器的空指令，回到待命。已换令、失权或故障时不触发。未配置条件、无反馈或实机运行时保留手动停止。

状态包含 `online/state/zero_ready/policy/velocity/fault/owner/owns_control/interaction/request`，
以及 `environment`（`sim`、`real` 或 `unknown`）和 `planner`。
`planner` 的字段为 `name`、`phase`（`IDLE/LOADING/WARMING/READY/GENERATING/RUNNING/STOPPING/FAILED`）、
`progress`（0–1，准备进度或有限参考的播放进度，0 表示没有估计）、`plan_count`、`last_plan_ms`、
`plan_rate_hz`、`reference_remaining_s` 和 `detail`。`planner` 请求的 `completed` 表示 control
已接受启动，规划器随后经加载、预热进入 `RUNNING`，以 `planner.phase` 为准。
没有规划器在准备或运行时，`planner_stop` 直接返回成功，不向 control 发送请求。
目录中每个策略带有 `planners`（`name/display_name/category/type` 及与策略相同的速度范围字段）
和 `auto_planner`；目录的 `environment` 与状态一致。
`target_velocity` 是限幅后的目标，`command_velocity` 是服务端平滑输出，`velocity` 是 control 的实际回报。
`velocity` 操作使用 m/s、rad/s，不套用遥控档位；`teleop` 操作使用归一化输入，两者共用服务端平滑。
感知超时回退后，`motion_rearm_required` 为 true。此时非零速度请求返回 `neutral_required`，不执行或排队。
持有控制权的客户端显式发送三轴全零，再等此状态解除后才能发送新的移动指令。网页用“恢复移动”或空格确认，TUI 按空格，手柄回中。
网页状态额外包含 `admin/admin_login_pending/admin_login_error`；`admin_login` 返回 `pending` 后
通过这些字段确认验证结果。
`request.phase` 区分 `accepted/completed/rejected/expired/cancelled`。`completed` 表示
control 确认状态或接受动作请求，不代表整个动作播放结束；播放状态见 `interaction`。
`reference_start` 没有独立的开始确认，返回 `sent`。
一次只能有一个待确认的状态、策略或动作请求。持有者仍可发送速度、续租或优先请求 POWER_OFF、DAMP。

### 只读机器人反馈

导航或监视客户端认证后可订阅 `event: "robot_feedback"`，无需申请控制权。配置
`robot_base.joint_names` 时，名称和顺序须与 driver 的关节反馈一致，不可重复。
使用 UDP 时还需设置 [反馈端口](../transport/README.md)。

连接后调用一次 `client.SubscribeRobotFeedback()`，检查返回的 `ok`。首帧异步到达，
在客户端定时回调中读取快照，例如：

```cpp
std::pair<uint64_t, uint64_t> last_frame{};
auto poll_feedback = [&] {
    const auto feedback = client.LatestRobotFeedback();
    const auto frame = std::make_pair(feedback.stream_id, feedback.sequence);
    if (!feedback.available || !feedback.fresh || frame == last_frame) return;
    PublishJointState(feedback);  // 由调用方提供。
    last_frame = frame;
};
```

重连后重新订阅，并清空客户端的去重记录。JSON 事件的 `data` 字段：

| 字段 | 含义 |
| --- | --- |
| `available` / `fresh` | 是否有反馈 / 是否仍可作为当前测量使用 |
| `stream_id` / `sequence` | driver 发布会话编号 / 会话内的样本序号；用两者一起去重 |
| `joint_names` / `joint_positions` / `joint_velocities` / `joint_efforts` | 同序的关节名、位置（rad）、速度（rad/s）、力矩（N·m）；未提供力矩时为空数组 |
| `orientation` / `angular_velocity` / `acceleration` | 基座姿态四元数（wxyz）、角速度（rad/s）、加速度（m/s²）；遵循 driver 的坐标约定。缺失值为 JSON `null`，C++ 用 `has_base_imu` 和 `has_acceleration` 判断 |
| `frame_id` | `operator_service.feedback.frame_id` 所配置的基座坐标系，默认留空 |
| `source_time_s` / `received_at_unix_s` | driver 的源时间 / driver 首次收到该样本的系统时间，均以秒计。源时间可能是仿真时间或设备时间 |
| `age_ms` / `stale_after_ms` | 反馈年龄 / 过期阈值（取 `hmi.status_timeout`，换算为毫秒） |

跨机使用时须同步 driver、HMI 和客户端的系统时钟。只用 `available` 和 `fresh` 均为真的
样本更新 TF；基座世界位置和 `map/odom` 由定位模块提供。

## 部署与测试

`hmi_runtime` 只提供服务，不带终端界面。需要终端操作时另开 `hmi_tui`。
`ros2_humanoid` 的速度桥通过 `operator_client` 接入，可与终端、网页和 App 同时连接，
按控制权规则交接。自行开发的节点也应使用客户端接口，不要直接写内部 HMI 通道。

更新或重启核心服务时，先停止 driver、control、HMI 三个进程，再依次启动。不要只重启其中一个，
SHM 写端退出会删除通道，其他进程不一定能重新连上。外部网页、App 和 TUI 客户端可独立退出、重连，
无需重启核心进程。重启不改变固定二维码。

CTest 包含服务规则和 WebSocket/C++ SDK 往返测试，网络测试使用独立 UDP 的
模拟控制端，不驱动机器人。PC 完整仿真按 [测试说明](../../example/operator_service/README.md) 运行。

网页离线回归：`node example/operator_service/test_web.js`。
浏览器触屏回归使用 `node example/operator_service/test_web_browser.js`，需要 Playwright 和支持 libx264 的 FFmpeg，
只连接回环测试页面和模拟状态。`OPERATOR_BROWSER` 指定浏览器，
`OPERATOR_WEB_TEST_OUTPUT` 指定截图目录。

## 分步讲解与音频（可选）

固定底座机型可用 `operator_service.booth_profile` 指定步骤文件，路径相对机型 YAML。文件包含 title 和 steps，每步有 id、label、action、aliases 和可选的 text，action 必须是已注册的动作。

- 公开的 `catalog.booth` 只列出可用步骤和口令，讲解词留在 HMI。
- 管理员接管后，用 `interaction` 请求并携带 `booth_step` 播放某一步。控制器确认后，转播进程可通过本机回环接口领取一次讲解。
- `booth_voice_ticket` 只重新领取已完成步骤的讲解，不发送运动请求。失去控制权后凭据作废。

全身机型设置 `operator_service.full_audio: true` 后可使用 `audio_ticket`（device 或 tts）。声卡设置和云端朗读由独立的可选音频适配器执行，控制线程不访问网络或声卡。动作通过策略动作目录的 `interaction` 和 `cancel` 请求。

配置 `operator_service.pairing_profile` 可以把同机不同模式的持久凭据放在各自子目录。connection.json 仍只描述当前实例；切换模式不能继承管理员权限和控制租约。
