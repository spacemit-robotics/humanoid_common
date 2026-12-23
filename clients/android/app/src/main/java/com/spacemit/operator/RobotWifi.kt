/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.net.ConnectivityManager
import android.net.LinkProperties
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.net.wifi.WifiManager
import android.os.Handler
import android.os.Looper
import org.json.JSONObject
import java.net.HttpURLConnection
import java.net.Inet4Address
import java.net.Proxy
import java.net.URL
import java.util.concurrent.Executors

/** Use the robot Wi-Fi even when Android keeps mobile data as its default route. */
internal class RobotWifi(private val context: Context, private val changed: () -> Unit) {
    private val manager = context.getSystemService(ConnectivityManager::class.java)
    private val thread = Executors.newSingleThreadExecutor()
    private val main = Handler(Looper.getMainLooper())
    var network: Network? = null
        private set
    private var gateway: String? = null
    private var closed = false
    private val callback = object : ConnectivityManager.NetworkCallback() {
        override fun onLinkPropertiesChanged(net: Network, properties: LinkProperties) {
            if (closed) return
            val router = properties.routes.firstOrNull {
                it.isDefaultRoute && it.gateway is Inet4Address && it.gateway?.isSiteLocalAddress == true
            }?.gateway?.hostAddress
            if (net == network && gateway == router) return
            if (!manager.bindProcessToNetwork(net)) return
            network = net
            gateway = router
            changed()
        }

        override fun onLost(net: Network) {
            if (!closed && net == network) {
                network = null
                gateway = null
                changed()
                manager.bindProcessToNetwork(null)
            }
        }
    }

    val connected get() = network != null

    fun start() {
        val request = NetworkRequest.Builder().addTransportType(NetworkCapabilities.TRANSPORT_WIFI).build()
        manager.registerNetworkCallback(request, callback, main)
    }

    fun close() {
        closed = true
        manager.unregisterNetworkCallback(callback)
        if (network != null) manager.bindProcessToNetwork(null)
        thread.shutdownNow()
    }

    // A remembered HTTP link must not be offered automatically to the same IP on a new Wi-Fi.
    @Suppress("DEPRECATION")
    fun accessPoint(): String? {
        if (!connected || context.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)
            != PackageManager.PERMISSION_GRANTED) return null
        val wifi = context.applicationContext.getSystemService(WifiManager::class.java)
        return runCatching { wifi.connectionInfo?.bssid }.getOrNull()?.takeUnless {
            it.isBlank() || it == "02:00:00:00:00:00" || it == "00:00:00:00:00:00"
        }
    }

    fun discover(callback: (RobotLink?) -> Unit) {
        val net = network
        val host = gateway
        if (net == null || host == null) return callback(null)
        thread.execute {
            val found = listOf(8766, 8765).firstNotNullOfOrNull { port ->
                val origin = "http://$host:$port"
                if (supportsHotspot(net, origin)) RobotLink.parse("$origin/#token=hotspot") else null
            }
            main.post { if (!closed && network == net && host == gateway) callback(found) }
        }
    }

    // Only probe the Wi-Fi gateway. Never send a pairing credential or follow redirects here.
    private fun supportsHotspot(net: Network, origin: String): Boolean = runCatching {
        val url = URL("$origin/api/v1/hotspot")
        val conn = net.openConnection(url, Proxy.NO_PROXY) as HttpURLConnection
        try {
            conn.connectTimeout = 800
            conn.readTimeout = 1000
            conn.instanceFollowRedirects = false
            conn.useCaches = false
            if (conn.responseCode != 200 || conn.contentLength !in 1..512) return false
            val bytes = ByteArray(conn.contentLength)
            java.io.DataInputStream(conn.inputStream).use { it.readFully(bytes) }
            val result = JSONObject(bytes.toString(Charsets.UTF_8))
            result.optString("application") == "spacemit-operator" && result.optInt("version") == 1
        } finally {
            conn.disconnect()
        }
    }.getOrDefault(false)
}
