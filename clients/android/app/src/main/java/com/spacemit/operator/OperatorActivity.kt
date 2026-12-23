/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import android.Manifest
import android.app.AlertDialog
import android.content.pm.PackageManager
import android.content.res.Configuration
import android.graphics.Color
import android.os.Bundle
import android.text.InputType
import android.view.Gravity
import android.view.View
import android.view.ViewGroup.LayoutParams.MATCH_PARENT
import android.view.ViewGroup.LayoutParams.WRAP_CONTENT
import android.view.inputmethod.EditorInfo
import android.webkit.WebResourceError
import android.webkit.WebResourceRequest
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.addCallback
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.journeyapps.barcodescanner.ScanContract
import com.journeyapps.barcodescanner.ScanOptions
import java.net.URLDecoder
import kotlin.math.roundToInt

/** Native connection screen and lifecycle. All operator commands stay in the robot's web client. */
class OperatorActivity : ComponentActivity() {
    private lateinit var root: FrameLayout
    private lateinit var home: ScrollView
    private lateinit var message: TextView
    private lateinit var savedButton: Button
    private lateinit var forgetButton: Button
    private lateinit var wifi: RobotWifi
    private lateinit var store: PairingStore
    private lateinit var updates: AppUpdates
    private var lastOrigin: String? = null
    private var browser: WebView? = null
    private var saved: PairingStore.Saved? = null
    private var pending: RobotLink? = null
    private var pendingQr: ByteArray? = null
    private var foreground = false
    private var autoConnect = true
    private var generation = 0

    private val saveQr = registerForActivityResult(ActivityResultContracts.CreateDocument("image/svg+xml")) { uri ->
        val bytes = pendingQr
        pendingQr = null
        if (uri != null && bytes != null) {
            val result = runCatching { checkNotNull(contentResolver.openOutputStream(uri)).use { it.write(bytes) } }
            toast(if (result.isSuccess) "二维码已保存" else "无法保存二维码")
        }
    }
    private val scanner = registerForActivityResult(ScanContract()) {
        if (it.contents != null) accept(it.contents)
    }
    private val identifyWifi = registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
        pending?.let { connect(it, remember = true) }
        pending = null
    }

    private fun dp(value: Int) = (value * resources.displayMetrics.density).roundToInt()
    private fun toast(text: String) = Toast.makeText(this, text, Toast.LENGTH_SHORT).show()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        root = FrameLayout(this).apply { setBackgroundColor(Color.rgb(23, 25, 24)) }
        WindowCompat.setDecorFitsSystemWindows(window, false)
        ViewCompat.setOnApplyWindowInsetsListener(root) { view, insets ->
            val bars = insets.getInsets(WindowInsetsCompat.Type.systemBars() or
                WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.ime())
            view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
            insets
        }
        store = PairingStore(this)
        updates = AppUpdates(this)
        home = createHome()
        root.addView(home)
        setContentView(root)
        updateSaved()
        wifi = RobotWifi(this) {
            updates.cancel()
            lastOrigin = null
            if (browser != null) {
                offline("Wi-Fi 已切换，等待重新连接")
                autoConnect = true
            }
            discover()
        }
        wifi.start()
        onBackPressedDispatcher.addCallback(this) {
            val view = browser
            if (view == null) finish()
            else view.evaluateJavascript("window.closeActionPreview?.() === true") { closed ->
                if (closed != "true" && browser === view) {
                    autoConnect = false
                    offline("已断开连接")
                    updateSaved()
                }
            }
        }
    }

    private fun createHome(): ScrollView {
        val box = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER
            setPadding(dp(22), dp(24), dp(22), dp(24))
        }
        fun label(value: String, size: Float) = TextView(this).apply {
            gravity = Gravity.CENTER
            text = value
            textSize = size
            setTextColor(Color.rgb(215, 223, 216))
            setPadding(0, dp(7), 0, dp(9))
            box.addView(this)
        }
        fun button(value: String, primary: Boolean = false, click: () -> Unit) = Button(this).apply {
            text = value
            isAllCaps = false
            setTextColor(if (primary) Color.rgb(23, 25, 24) else Color.WHITE)
            backgroundTintList = android.content.res.ColorStateList.valueOf(
                if (primary) Color.rgb(176, 226, 55) else Color.rgb(52, 62, 56))
            setOnClickListener {
                updates.cancel()
                autoConnect = false
                generation++
                click()
            }
            box.addView(this, LinearLayout.LayoutParams(MATCH_PARENT, dp(56)))
        }
        box.addView(ImageView(this).apply {
            setImageResource(R.drawable.spacemit_logo)
            contentDescription = "SpacemiT"
        }, LinearLayout.LayoutParams(dp(188), dp(60)))
        label("机器人控制台", 23f)
        message = label("连接机器人 Wi-Fi 后自动查找", 14f)
        savedButton = button("连接上次设备", true) { saved?.link?.let { connect(it) } }
        button("扫码配对") {
            scanner.launch(ScanOptions().setDesiredBarcodeFormats(ScanOptions.QR_CODE)
                .setPrompt("扫描机器人的操作二维码").setBeepEnabled(false).setOrientationLocked(false))
        }
        button("重新查找热点") { autoConnect = true; discover() }
        button("粘贴配对链接") { pasteLink() }
        forgetButton = button("忘记设备") {
            AlertDialog.Builder(this).setTitle("忘记这台设备？")
                .setMessage("将清除此手机保存的配对信息。")
                .setPositiveButton("忘记") { _, _ ->
                    store.forget()
                    lastOrigin = null
                    updateSaved()
                    message.text = "已清除配对信息"
                }.setNegativeButton("取消", null).show()
        }
        button("检查更新 · v${updates.version}") {
            val ticket = generation
            message.text = "正在检查更新…"
            wifi.discover { direct ->
                if (ticket == generation && foreground && browser == null) {
                    val origin = direct?.origin ?: lastOrigin
                    if (origin == null) message.text = "请连接机器人热点，或先连接上次设备"
                    else updates.check(wifi.network, origin, manual = true) {
                        message.text = getString(R.string.current_version, updates.version)
                    }
                }
            }
        }
        return ScrollView(this).apply {
            isFillViewport = true
            addView(box, FrameLayout.LayoutParams(MATCH_PARENT, WRAP_CONTENT))
        }
    }

    private fun pasteLink() {
        val input = EditText(this).apply {
            hint = "粘贴完整配对链接"
            isSingleLine = true
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_PASSWORD
            imeOptions = EditorInfo.IME_FLAG_NO_PERSONALIZED_LEARNING
            isSaveEnabled = false
        }
        AlertDialog.Builder(this).setTitle("连接设备").setView(input)
            .setPositiveButton("连接") { _, _ -> accept(input.text.toString()) }
            .setNegativeButton("取消", null).show()
    }

    private fun updateSaved() {
        saved = store.load()
        savedButton.visibility = if (saved == null) View.GONE else View.VISIBLE
        forgetButton.visibility = savedButton.visibility
        savedButton.text = getString(R.string.saved_device, saved?.link?.origin?.substringAfter("://").orEmpty())
    }

    private fun accept(raw: String) {
        val link = RobotLink.parse(raw) ?: return toast("需要有效的机器人配对二维码或完整链接")
        if (link.hotspot) return connect(link)
        AlertDialog.Builder(this).setTitle("记住这台机器人？")
            .setMessage(link.origin + "\n记住后可一键连接。允许位置权限后，还可识别同一 Wi-Fi 自动重连。仅保存受信任设备。")
            .setPositiveButton("记住并连接") { _, _ ->
                if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
                    connect(link, remember = true)
                } else {
                    pending = link
                    identifyWifi.launch(arrayOf(Manifest.permission.ACCESS_COARSE_LOCATION,
                        Manifest.permission.ACCESS_FINE_LOCATION))
                }
            }.setNeutralButton("仅本次") { _, _ -> connect(link) }
            .setNegativeButton("取消", null).show()
    }

    private fun discover() {
        if (!foreground || !autoConnect || browser != null) return
        val ticket = ++generation
        if (!wifi.connected) {
            message.setText(R.string.connect_wifi)
            return
        }
        message.text = "正在查找机器人热点…"
        wifi.discover { direct ->
            if (generation != ticket || !foreground || !autoConnect || browser != null) return@discover
            val previous = saved
            when {
                direct != null -> connect(direct)
                previous != null && previous.accessPoint.isNotEmpty() &&
                    previous.accessPoint == wifi.accessPoint() -> connect(previous.link)
                else -> message.text = if (previous != null) "请确认 Wi-Fi 后连接上次设备，或重新扫码"
                    else "未发现直连服务，可扫描操作二维码配对"
            }
        }
    }

    private fun connect(link: RobotLink, remember: Boolean = false) {
        if (browser != null || isDestroyed) return
        val ticket = ++generation
        lastOrigin = link.origin
        message.text = getString(R.string.connecting, link.origin.substringAfter("://"))
        updates.check(wifi.network, link.origin) {
            if (ticket == generation && browser == null && !isFinishing) openPage(link, remember, ticket)
        }
    }

    private fun openPage(link: RobotLink, remember: Boolean, ticket: Int) {
        val accessPoint = wifi.accessPoint()
        val view = WebView(this)
        view.isSaveEnabled = false
        browser = view
        root.addView(view)
        view.settings.apply {
            javaScriptEnabled = true
            domStorageEnabled = true
            allowFileAccess = false
            allowContentAccess = false
            mixedContentMode = WebSettings.MIXED_CONTENT_NEVER_ALLOW
            mediaPlaybackRequiresUserGesture = false
            userAgentString += " SpaceMITOperatorApp"
        }
        view.setDownloadListener { url, _, _, _, _ ->
            if (url.startsWith("data:image/svg+xml;charset=utf-8,") && url.length <= 131072) {
                try {
                    pendingQr = URLDecoder.decode(url.substringAfter(','), "UTF-8").toByteArray()
                    saveQr.launch("spacemit-operator-qr.svg")
                } catch (_: IllegalArgumentException) { toast("二维码格式无效") }
            }
        }
        view.webViewClient = object : WebViewClient() {
            override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean {
                return !link.sameOrigin(request.url.toString())
            }

            override fun onReceivedError(view: WebView, request: WebResourceRequest, error: WebResourceError) {
                if (request.isForMainFrame) view.post {
                    if (browser === view) offline("无法连接设备，请检查 Wi-Fi 后重试")
                }
            }

            override fun onPageFinished(view: WebView, url: String) {
                if (view !== browser || !link.sameOrigin(url)) return
                if (remember && ticket == generation) confirmPairing(view, link, accessPoint)
            }
        }
        home.visibility = View.GONE
        fullScreen(true)
        view.loadUrl(link.url)
    }

    // The original operator page already exposes the hello result in its script context.
    // Only read a boolean; never pass a credential back over a JavaScript bridge.
    private fun confirmPairing(view: WebView, link: RobotLink, ap: String?, retries: Int = 40) {
        if (browser !== view || retries == 0 || !link.sameOrigin(view.url.orEmpty())) return
        view.evaluateJavascript("typeof authenticated !== 'undefined' && authenticated && " +
            "typeof connectionWanted !== 'undefined' && connectionWanted") { result ->
            if (browser !== view) return@evaluateJavascript
            if (result == "true") {
                runCatching { store.save(link, ap) }
                    .onFailure { toast("已连接，本机未能保存配对") }
                    .onSuccess {
                        saved = store.load()
                        toast(if (ap == null) "已保存，下次可一键连接" else "已保存，下次在此 Wi-Fi 自动连接")
                    }
            } else {
                view.postDelayed({ confirmPairing(view, link, ap, retries - 1) }, 250)
            }
        }
    }

    private fun fullScreen(enabled: Boolean) {
        val bars = WindowCompat.getInsetsController(window, root)
        bars.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        if (enabled) bars.hide(WindowInsetsCompat.Type.systemBars()) else bars.show(WindowInsetsCompat.Type.systemBars())
    }

    private fun offline(reason: String) {
        generation++
        updates.cancel()
        val view = browser
        browser = null
        view?.let {
            it.evaluateJavascript("window.operatorDisconnect?.()", null)
            root.removeView(it)
            it.destroy()
        }
        fullScreen(false)
        home.visibility = View.VISIBLE
        message.text = reason
    }

    override fun onConfigurationChanged(newConfig: Configuration) {
        super.onConfigurationChanged(newConfig)
        root.requestApplyInsets()
        // Rotation can invalidate multitouch coordinates. Drop held inputs without dropping the lease.
        browser?.evaluateJavascript("window.dispatchEvent(new Event('blur'))", null)
    }

    override fun onPause() {
        foreground = false
        generation++
        updates.cancel()
        browser?.evaluateJavascript("window.operatorDisconnect?.()", null)
        browser?.onPause()
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        foreground = true
        if (updates.resumeInstaller()) return
        browser?.let { view ->
            updates.check(wifi.network, checkNotNull(lastOrigin)) {
                if (browser === view && foreground) {
                    view.onResume()
                    view.evaluateJavascript("window.operatorReconnect?.()", null)
                }
            }
        } ?: discover()
    }

    override fun onDestroy() {
        wifi.close()
        offline("")
        super.onDestroy()
    }
}
