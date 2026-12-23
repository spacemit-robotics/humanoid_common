/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.net.HttpURLConnection
import java.net.URL

class OperatorReleaseTest {
    @get:Rule val temp = TemporaryFolder()
    private val origin = "http://192.168.50.1:8766"
    private val sha = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    private val page = """<head><meta name="spacemit-operator-apk" content="5:0.2.3:3:$sha"/></head>"""
    private val release = checkNotNull(OperatorRelease.parse(page))

    private fun response(url: URL, text: String, status: Int = 200, size: Long = text.length.toLong()) =
        object : HttpURLConnection(url) {
            override fun connect() {}
            override fun disconnect() {}
            override fun usingProxy() = false
            override fun getResponseCode() = status
            override fun getContentLengthLong() = size
            override fun getInputStream() = text.byteInputStream()
        }

    @Test fun versionUsesCodeAndNeverDowngrades() {
        assertTrue(release.isNewerThan(4))
        assertFalse(release.isNewerThan(5))
        assertFalse(release.isNewerThan(6))
        assertEquals("0.2.3", release.name)
    }

    @Test fun missingOrMalformedMetadataDoesNotAdvertiseAnUpdate() {
        assertNull(OperatorRelease.parse("<head></head>"))
        assertNull(OperatorRelease.parse("</head>$page"))
        assertNull(OperatorRelease.parse(page.replace(sha, "x")))
        assertNull(OperatorRelease.parse(page.replace(":3:", ":999999999:")))
        assertNull(OperatorRelease.parse(page.replace("0.2.3", "http://other/")))
    }

    @Test fun onlyFetchesTheFixedUrlsAndVerifiesBytes() {
        val open = { url: URL ->
            when (url.toString()) {
                "$origin/" -> response(url, page)
                "$origin/downloads/SpacemiT-Operator.apk" -> response(url, "abc")
                else -> error("unexpected URL $url")
            }
        }
        val latest = checkNotNull(OperatorRelease.checkPage(origin, open))
        val file = temp.newFile()
        val progress = mutableListOf<Int>()
        latest.download(origin, open, file) { progress.add(it) }
        assertEquals("abc", file.readText())
        assertEquals(100, progress.last())
    }

    @Test fun rejectsRedirectsBadSizesAndModifiedFiles() {
        val redirect = response(URL(origin), page, 302)
        assertThrows(IllegalStateException::class.java) { OperatorRelease.checkPage(origin) { redirect } }
        assertFalse(redirect.instanceFollowRedirects)
        assertThrows(IllegalArgumentException::class.java) {
            OperatorRelease.checkPage(origin) { response(it, page, size = Long.MAX_VALUE) }
        }
        for (bad in listOf(response(URL(origin), "bad"), response(URL(origin), "ab", size = 3),
                response(URL(origin), "abcd"), response(URL(origin), "abc", 301))) {
            assertThrows(IllegalStateException::class.java) {
                release.download(origin, { bad }, temp.newFile()) {}
            }
        }
    }
}
