# Web 语音接入

`panel.js` / `panel.css` 是操作网页的语音面板，复用网页的配对状态和机器人状态。
`ptt_server.py` 提供 HTTPS、录音接口和 `ptt_chat` 子进程管理；普通 PTT 路径只依赖 Python 标准库。
它不直接写 transport，不替代 HMI 服务，也不自动改变机器人状态。

```text
手机录音 -> HTTPS /voice/api/* -> ptt_chat (omni_agent)
                                     -> ASR / LLM / TTS
                                     -> MCP -> operator_client -> HMI
手机控制 -> HTTPS / WebSocket --------> HMI
```

文件随 common 安装到 `<PREFIX>/share/humanoid_common/operator_web/voice/`。
构建 common 不需要安装语音模型、omni_agent 或音频依赖；使用语音时再单独构建 omni_agent。
人设、工具配置、动作清单、声卡、证书和开机服务由机型包管理，不写在本目录中。

## 启动

使用机型包的语音脚本最方便。通用入口示例：

```bash
python3 <PREFIX>/share/humanoid_common/operator_web/voice/ptt_server.py \
  --listen '[::]:8443' --tls-cert fullchain.pem --tls-key key.pem \
  --console 127.0.0.1:8765 --operator-connection <connection.json> \
  --redirect-listen '[::]:8442' --redirect-to https://<robot-host>:8443/ \
  --chat-log <chat.log> --actions 'wave=挥手,heart=比心' -- \
  <PREFIX>/bin/ptt_chat --mcp-config <mcp.json> <voice-engine-options>
```

手机录音需要浏览器信任的 HTTPS 证书，以及能解析到机器人地址的域名。
控制页面和 WebSocket 原样转发到 HMI。
`/api/v1/local-session`、`/pairing.svg` 仅供本机使用，代理始终拦截这两个入口。
`/voice/api/*` 校验连接文件的 `public_token`，没有该字段时使用 `token`。
管理员控制授权仍由 HMI 检查，不因使用 HTTPS 或语音而绕过。

一次只有一个客户端录音；最近 30 轮对话共享显示，录音只保留最近 20 段。
`--idle-reset` 设置空闲后清空对话的秒数。`ptt_chat` 退出后默认每 15 秒重试，
期间控制页面继续转发。语音动作由 [MCP 客户端](../../mcp/README.md) 申请、续期和释放控制权。

## 验证

```bash
python3 example/operator_service/test_voice_web.py
```

测试使用假的控制服务和语音引擎，覆盖 HTTPS/WebSocket 转发、配对隔离、录音互斥、
流式回复、子进程恢复及资源回收；不加载模型、不访问机器人。

## 讲解与节目音频

`--console-only --console 127.0.0.1:PORT` 仅转发网页和 WSS，无需 ptt_chat；不带附加选项时不录音、不出声。指定 `--pairing-digest FILE` 后，HTTPS 同源 POST 的固定扫码别名只能换取当前 HMI 的公开令牌。设备私钥、二维码和签票端点不会通过代理发布。

固定码配对按直连客户端 IP 计数：从第一次输错起 60 秒内累计 10 次失败，此后返回 HTTP 429，窗口结束后可以重新扫码。正常扫码不计数；如果多台手机共用同一个出口 IP，它们共享额度。

- `--booth-asr /path/to/asr_file_demo`：与语音引擎共用话筒占用，单次录音只做本地转写。网页按完整、不歧义的别名复用同一手动步骤入口；失权后的转写结果作废。
- `--booth-narration`：需要支持 speak 的 ptt_chat。通用 relay 从 HMI 一次性兑换已确认的配置文案，不接受浏览器传入的替代文案。
- `--forum-program FILE`：额外依赖 websocket-client、pw-play。只读观察者按当前公开请求和动作开始播放经摘要校验的音轨。网页使用动作结束和播放器正常退出两项结果决定是否继续。
- `--full-audio`：PipeWire / WirePlumber 输出设备和音量，操作前重新确认设备身份。仅 FULL 管理员可申请设备票。
- `--cloud-tts`：使用云端语音合成，单个请求最多 4000 字符。可用于全身机型的手动朗读和固定底座机型的步骤讲解，不会触发动作。凭据只从服务的环境变量读取。
