/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import android.app.AlertDialog
import android.content.Intent
import android.content.pm.PackageInfo
import android.content.pm.PackageManager
import android.net.Network
import android.net.Uri
import android.os.Build
import android.provider.Settings
import android.text.format.Formatter
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.core.content.FileProvider
import androidx.core.content.pm.PackageInfoCompat
import androidx.lifecycle.lifecycleScope
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import java.net.HttpURLConnection
import java.net.Proxy
import java.net.URL

class UpdateProvider : FileProvider()

/** Run while disconnected. Installation always goes through Android's confirmation UI. */
internal class AppUpdates(private val activity: ComponentActivity) {
    private val pm = activity.packageManager
    private val current = pm.getPackageInfo(activity.packageName, 0)
    val version: String = current.versionName.orEmpty()
    private var job: Job? = null
    private var dialog: AlertDialog? = null
    private var offered = 0L
    private var awaitingPermission: File? = null
    private val directory = File(activity.cacheDir, "updates")

    private fun toast(text: String) = Toast.makeText(activity, text, Toast.LENGTH_SHORT).show()

    fun cancel() {
        job?.cancel()
        job = null
        dialog?.dismiss()
        dialog = null
    }

    fun check(network: Network?, origin: String, manual: Boolean = false, proceed: () -> Unit) {
        cancel()
        if (network == null) {
            if (manual) toast("请先连接机器人 Wi-Fi")
            return proceed()
        }
        val open = { url: URL -> network.openConnection(url, Proxy.NO_PROXY) as HttpURLConnection }
        job = activity.lifecycleScope.launch {
            val result = withContext(Dispatchers.IO) { runCatching { OperatorRelease.checkPage(origin, open) } }
            val update = result.getOrNull()
            when {
                update == null -> if (manual) toast(if (result.isFailure) "无法连接更新服务" else "设备未提供版本信息")
                !update.isNewerThan(PackageInfoCompat.getLongVersionCode(current)) -> if (manual) toast("已是最新版本")
                manual || update.code != offered -> {
                    offered = update.code
                    val size = Formatter.formatShortFileSize(activity, update.size)
                    dialog = AlertDialog.Builder(activity)
                        .setTitle("发现新版本 ${update.name}")
                        .setMessage("当前版本 $version  ·  下载大小 $size\n从已连接的机器人下载，保留配对信息。")
                        .setPositiveButton("立即更新") { _, _ -> download(update, origin, open, proceed) }
                        .setNegativeButton("稍后") { _, _ -> proceed() }
                        .setOnCancelListener { proceed() }
                        .show()
                    return@launch
                }
            }
            proceed()
        }
    }

    private fun download(update: OperatorRelease, origin: String, open: (URL) -> HttpURLConnection,
                         proceed: () -> Unit) {
        val progress = AlertDialog.Builder(activity)
            .setTitle("正在下载 ${update.name}")
            .setMessage("0%")
            .setNegativeButton("取消") { d, _ -> d.cancel() }
            .setOnCancelListener { job?.cancel(); proceed() }
            .show()
        dialog = progress
        job = activity.lifecycleScope.launch {
            try {
                val apk = withContext(Dispatchers.IO) {
                    directory.mkdirs()
                    val file = File.createTempFile("operator-", ".apk", directory)
                    try {
                        var last = -1
                        update.download(origin, open, file) { percent ->
                            ensureActive()
                            if (last != percent) {
                                last = percent
                                activity.runOnUiThread {
                                    if (progress.isShowing) progress.setMessage(
                                        if (percent == 100) "正在核对安装包签名…" else "$percent%")
                                }
                            }
                        }
                        verify(file, update)
                        ensureActive()
                        val verified = File(directory, "operator.apk")
                        check(file.renameTo(verified))
                        verified
                    } finally {
                        file.delete()
                    }
                }
                progress.dismiss()
                if (!install(apk)) proceed()
            } catch (cancelled: CancellationException) {
                throw cancelled
            } catch (_: Exception) {
                ensureActive()
                progress.dismiss()
                offered = 0
                toast("下载或校验失败，未安装更新。请检查 Wi-Fi 和安装包签名")
                proceed()
            }
        }
    }

    // The page and its hash are served over local HTTP. The trust anchor is the installed app.
    @Suppress("DEPRECATION")
    private fun verify(file: File, release: OperatorRelease) {
        val flags = if (Build.VERSION.SDK_INT >= 28) PackageManager.GET_SIGNING_CERTIFICATES
            else PackageManager.GET_SIGNATURES
        fun signers(info: PackageInfo) = if (Build.VERSION.SDK_INT >= 28)
            info.signingInfo?.apkContentsSigners.orEmpty().toSet() else info.signatures.orEmpty().toSet()
        val apk = checkNotNull(pm.getPackageArchiveInfo(file.path, flags))
        val installed = pm.getPackageInfo(activity.packageName, flags)
        check(apk.packageName == installed.packageName && apk.versionName == release.name)
        check(PackageInfoCompat.getLongVersionCode(apk) == release.code)
        check(release.isNewerThan(PackageInfoCompat.getLongVersionCode(installed)))
        val trusted = signers(installed)
        check(trusted.isNotEmpty() && signers(apk) == trusted)
    }

    fun resumeInstaller(): Boolean {
        val file = awaitingPermission ?: return false
        awaitingPermission = null
        if (!pm.canRequestPackageInstalls()) {
            toast("未获得安装权限，可稍后在连接页检查更新")
            return false
        }
        return install(file)
    }

    private fun install(file: File): Boolean = try {
        if (!pm.canRequestPackageInstalls()) {
            awaitingPermission = file
            val pkg = Uri.parse("package:${activity.packageName}")
            toast("请允许 SpacemiT 控制台安装应用，返回后继续更新")
            activity.startActivity(Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES, pkg))
        } else {
            check(file.isFile)
            val uri = FileProvider.getUriForFile(activity, "${activity.packageName}.updates", file)
            activity.startActivity(Intent(Intent.ACTION_VIEW)
                .setDataAndType(uri, "application/vnd.android.package-archive")
                .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION))
        }
        true
    } catch (_: Exception) {
        awaitingPermission = null
        toast("无法打开系统安装界面，请检查安装权限")
        false
    }
}
