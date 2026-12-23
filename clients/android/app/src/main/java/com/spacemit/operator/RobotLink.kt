/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import java.net.URI

/** Accept only operator roots, never user info, arbitrary paths or query credentials. */
internal class RobotLink private constructor(val origin: String, val fragment: String) {
    val url get() = "$origin/#$fragment"
    val hotspot get() = fragment == "token=hotspot"

    fun sameOrigin(other: String): Boolean = runCatching {
        val uri = URI(other)
        uri.rawUserInfo == null && origin == originOf(uri)
    }.getOrDefault(false)

    companion object {
        private val credential = Regex("(token|pair)=[a-zA-Z0-9._~%+=-]{1,2048}")

        private fun originOf(uri: URI): String {
            val scheme = uri.scheme.lowercase()
            require(scheme == "http" || scheme == "https")
            val host = requireNotNull(uri.host).lowercase()
            require('%' !in host && (uri.port == -1 || uri.port in 1..65535))
            val default = if (scheme == "https") 443 else 80
            return "$scheme://$host" + if (uri.port == -1 || uri.port == default) "" else ":${uri.port}"
        }

        fun parse(text: String): RobotLink? = runCatching {
            require(text.length <= 2400)
            val uri = URI(text.trim())
            require(uri.rawPath == "" || uri.rawPath == "/")
            require(uri.rawUserInfo == null && uri.rawQuery == null)
            val fragment = requireNotNull(uri.rawFragment)
            require(credential.matches(fragment))
            require(!fragment.startsWith("pair=") || uri.scheme == "https")
            RobotLink(originOf(uri), fragment)
        }.getOrNull()
    }
}
