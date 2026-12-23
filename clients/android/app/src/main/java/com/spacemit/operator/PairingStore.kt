/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
package com.spacemit.operator

import android.content.Context
import android.security.keystore.KeyGenParameterSpec
import android.security.keystore.KeyProperties
import android.util.Base64
import java.security.KeyStore
import javax.crypto.Cipher
import javax.crypto.KeyGenerator
import javax.crypto.SecretKey
import javax.crypto.spec.GCMParameterSpec

/** Keep just one successfully authenticated pairing. Never store admin credentials. */
internal class PairingStore(context: Context) {
    private val prefs = context.getSharedPreferences("operator", Context.MODE_PRIVATE)
    private val alias = "operator.pairing"
    private val algorithm = "AES/GCM/NoPadding"

    private fun key(): SecretKey {
        val store = KeyStore.getInstance("AndroidKeyStore").apply { load(null) }
        (store.getKey(alias, null) as? SecretKey)?.let { return it }
        val generator = KeyGenerator.getInstance(KeyProperties.KEY_ALGORITHM_AES, "AndroidKeyStore")
        generator.init(KeyGenParameterSpec.Builder(alias,
            KeyProperties.PURPOSE_ENCRYPT or KeyProperties.PURPOSE_DECRYPT)
            .setBlockModes(KeyProperties.BLOCK_MODE_GCM)
            .setEncryptionPaddings(KeyProperties.ENCRYPTION_PADDING_NONE).build())
        return generator.generateKey()
    }

    fun save(link: RobotLink, accessPoint: String?) {
        require(!link.hotspot)
        val cipher = Cipher.getInstance(algorithm)
        cipher.init(Cipher.ENCRYPT_MODE, key())
        val content = "${accessPoint.orEmpty()}\n${link.url}".toByteArray()
        val data = cipher.iv + cipher.doFinal(content)
        check(cipher.iv.size == 12)
        prefs.edit().putString("pairing", Base64.encodeToString(data, Base64.NO_WRAP)).apply()
    }

    class Saved(val link: RobotLink, val accessPoint: String)

    fun load(): Saved? {
        val saved = prefs.getString("pairing", null) ?: return null
        return runCatching {
            val data = Base64.decode(saved, Base64.NO_WRAP)
            val cipher = Cipher.getInstance(algorithm)
            cipher.init(Cipher.DECRYPT_MODE, key(), GCMParameterSpec(128, data, 0, 12))
            val plain = cipher.doFinal(data, 12, data.size - 12).toString(Charsets.UTF_8)
            Saved(requireNotNull(RobotLink.parse(plain.substringAfter('\n'))), plain.substringBefore('\n'))
        }.getOrNull()
    }

    fun forget() {
        prefs.edit().clear().apply()
        runCatching { KeyStore.getInstance("AndroidKeyStore").apply { load(null) }.deleteEntry(alias) }
    }
}
