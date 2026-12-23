# Android 操作客户端

SpacemiT 控制台通过 WebView 加载实机 HMI 页面，与手机浏览器共用 WebSocket v1 接口、
权限检查和控制权租约。自 0.2.4 起，App 和浏览器共用机器人提供的动作预览，APK 不含视频。

移动页面默认方向按键，另提供横屏双摇杆；档位、速度范围和是否使用客户端平滑
读取策略配置。连接恢复和输入处理规则见[操作服务](../../src/operator_service/README.md)。
横竖屏切换保留连接并清除按住的输入。返回键优先关闭预览，再按可回到连接页。

## 连接机器人

1. 连接机器人 Wi-Fi 并打开 App。若机器人已启用[专用热点直连](../../src/operator_service/README.md#专用热点直连)，
   App 会查找 Wi-Fi 网关的 8766、8765 端口。找到后自动进入控制台，无需扫码。
2. 在普通局域网或旧版服务上，扫描操作二维码或粘贴完整配对链接。
   选择「仅本次」或「记住并连接」。后者仅在认证成功后保存最近一台设备。
3. 允许精确位置权限且系统能读取接入点 BSSID 时，App 会在同一接入点尝试自动连接。
   不授权也可以使用「连接上次设备」。切换 Wi-Fi 会断开原会话。更换设备或凭据失效可重新扫码。
4. 进入页面后仍须按设备要求登录管理员、申请控制权，再操作机器人。连接本身不会上电。

配对链接和接入点标识使用 Android Keystore 密钥加密后保存在应用私有目录，应用禁用备份。
「忘记设备」会清除本机保存的配对和密钥。只在受信任的网络和手机上保存二维码凭据。
切到后台会停止持续速度输入、释放控制权并断开连接。返回前台会重新验证身份，
不会恢复之前的控制权或运动命令。HTTP/WS 连接没有链路加密。

## App 更新

从 0.2.3 开始，连接机器人 Wi-Fi 并打开 App，或从后台返回时，会在进入遥控前检查
当前机器人提供的版本。没有新版或查询失败时继续连接。遥控过程中不会弹出更新提示。
连接页的「检查更新」可以重新查询。此功能不需要外网或推送账号。

1. 有新版时点「立即更新」，App 从当前设备下载。点「稍后」继续遥控，本次打开不再提醒同一版。
2. 首次使用时，Android 可能要求允许「SpacemiT 控制台」安装应用。授权后返回，按系统提示确认。
3. 覆盖安装保留配对信息。更早的 App 需先从机器人网页手动安装一次带检查功能的版本。

安装包保存在应用私有缓存，下载地址固定为当前来源的 `/downloads/SpacemiT-Operator.apk`，
不跟随重定向。网页提供的大小、SHA-256 用于发现传输或发布错误。App 另外调用 Android
核对包名、版本号和安装签名，拒绝签名不一致、相同或较低版本。后续构建须提高 `versionCode`，
保持相同包名和签名密钥。此处的 debug 包只能更新使用同一调试签名的体验包。

## 动作预览

- 连接后切换到相应运控，在「交互动作」列表中选好动作，点「预览」在绿白配色的小窗中静音循环播放。
  画面不显示播放器控件或进度条。背景压暗，支持 backdrop-filter 的客户端还会模糊背景。
  点「关闭」、窗外或返回键可回到原选择，单独点「实机播放」才会请求执行。
- 机型在[操作服务](../../src/operator_service/README.md#动作预览)中开启预览并提供清单后，按当前菜单匹配动作。缺少样片时预览按钮不可用。
  预览省略启动、阻尼和复位流程，只用于辨认动作。实机的平衡、步幅和过渡可能有差异。
- 每次连接读取机器人的清单。电机掉电时依次缓存当前动作目录中缺少的视频，点击预览也可按需读取。
  同一段视频只缓存一次。浏览器和 App 的缓存各自独立，更换访问地址后可能重新下载。
  禁用本地存储时按需播放。旧版 HMI 或未安装清单时隐藏入口，遥控仍可使用。

## 构建

需要 JDK 17 或更新版本，以及 Android SDK platform 35 / build-tools 35.0.0。
Gradle wrapper 首次运行需要下载 Gradle、Android 插件及扫码依赖。脚本默认使用
`~/Android/Sdk`，也支持已有 `ANDROID_HOME`。

```bash
cd ~/spacemit_robot/application/native/humanoid_common/clients/android
./build_apk.sh
"$HOME/Android/Sdk/platform-tools/adb" install -r app/build/outputs/apk/debug/app-debug.apk
```

APK 独立使用 Gradle 构建，不是 `mm` 的编译目标。构建后在 `humanoid_common` 下运行
`mm`，会把已有 APK 安装到 `output/staging/share/humanoid_common/operator_web/downloads/`
并命名为 `SpacemiT-Operator.apk`。同时安装 Gradle 生成的 `SpacemiT-Operator.meta`，
校验通过后把版本信息写入已安装的 `index.html`。板端不需要 Android SDK。
仅更新静态资源时，将 PC staging 的 APK 和同名 .meta 一起部署到板端网页的 `downloads/`，
在板端 SDK 根目录运行以下命令，保留板端现有网页的其他内容。

```bash
cmake -DOPERATOR_WEB_ROOT="$PWD/output/staging/share/humanoid_common/operator_web" \
  -P application/native/humanoid_common/clients/android/tools/attach_update.cmake
```

重复执行只保留一条版本信息，缺包或文件不匹配时移除更新提示。旧的手动下载入口仍可使用。
实机 HMI 在同一端口提供 `/downloads/SpacemiT-Operator.apk`，扫码网页
出现“下载 Android App”，不需要 Python 下载服务器。未部署 APK 时不显示下载按钮。

安装名称为“SpacemiT 控制台”；应用图标与连接页使用官方 SpacemiT logo，控制页沿用
同一品牌标识。来源见 [品牌资源](../web/assets/README.md)。

本工程只支持 Android；其他手机可直接扫描二维码使用浏览器。
