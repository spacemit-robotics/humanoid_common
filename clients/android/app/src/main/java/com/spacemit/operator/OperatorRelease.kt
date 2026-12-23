/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import java.io.DataInputStream
import java.io.File
import java.io.InputStream
import java.net.HttpURLConnection
import java.net.URL
import java.security.MessageDigest

/** Transport only. Never use a URL, package name or installer intent supplied by the page. */
internal class OperatorRelease private constructor(val code: Long, val name: String, val size: Long, private val sha256: String) {
    fun isNewerThan(installed: Long) = code > installed

    companion object {
        private val tag = Regex("""<meta name="spacemit-operator-apk" content="([1-9][0-9]{0,9}):""" +
            """([0-9]{1,6}[.][0-9]{1,6}[.][0-9]{1,6}):([1-9][0-9]{0,8}):([0-9a-f]{64})"/>""")

        fun parse(page: String): OperatorRelease? {
            val (code, name, size, digest) = tag.find(page.substringBefore("</head>"))?.destructured ?: return null
            if (size.toLong() > 96L * 1024 * 1024 || code.toLong() > Int.MAX_VALUE) return null
            return OperatorRelease(code.toLong(), name, size.toLong(), digest)
        }

        private fun <T> read(connection: HttpURLConnection, timeout: Int, body: (Long, InputStream) -> T): T {
            try {
                connection.instanceFollowRedirects = false
                connection.useCaches = false
                connection.connectTimeout = timeout
                connection.readTimeout = timeout
                connection.setRequestProperty("Accept-Encoding", "identity")
                check(connection.responseCode == HttpURLConnection.HTTP_OK)
                return connection.inputStream.use { body(connection.contentLengthLong, it) }
            } finally {
                connection.disconnect()
            }
        }

        fun checkPage(origin: String, open: (URL) -> HttpURLConnection): OperatorRelease? =
            read(open(URL("$origin/")), 1000) { length, input ->
                require(length in 1..262144L)
                val bytes = ByteArray(length.toInt())
                DataInputStream(input).readFully(bytes)
                parse(bytes.toString(Charsets.UTF_8))
            }
    }

    fun download(origin: String, open: (URL) -> HttpURLConnection, destination: File, progress: (Int) -> Unit) {
        val url = URL("$origin/downloads/SpacemiT-Operator.apk")
        read(open(url), 6000) { length, input ->
            check(length == size)
            val sha = MessageDigest.getInstance("SHA-256")
            destination.outputStream().buffered().use { out ->
                var received = 0L
                val buffer = ByteArray(65536)
                while (received < size) {
                    val n = input.read(buffer, 0, minOf(buffer.size.toLong(), size - received).toInt())
                    check(n > 0)
                    sha.update(buffer, 0, n)
                    out.write(buffer, 0, n)
                    received += n
                    progress((100 * received / size).toInt())
                }
            }
            check(input.read() == -1)
            check(sha.digest().joinToString("") { "%02x".format(it) } == sha256)
        }
    }
}
