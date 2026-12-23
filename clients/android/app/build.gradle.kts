import java.security.MessageDigest

plugins { id("com.android.application"); kotlin("android") }
android {
    namespace = "com.spacemit.operator"
    compileSdk = 35
    buildToolsVersion = "35.0.0"
    defaultConfig {
        applicationId = "com.spacemit.operator"
        minSdk = 26
        targetSdk = 35
        versionCode = 6
        versionName = "0.2.4"
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
}
dependencies {
    implementation("androidx.activity:activity-ktx:1.9.3")
    implementation("com.journeyapps:zxing-android-embedded:4.3.0")
    testImplementation("junit:junit:4.13.2")
}

// Keep release metadata next to the signed package. The robot needs no Android SDK.
val updateInfo = tasks.register("writeDebugUpdateInfo") {
    dependsOn("packageDebug")
    val apk = layout.buildDirectory.file("outputs/apk/debug/app-debug.apk")
    val info = layout.buildDirectory.file("outputs/operator/SpacemiT-Operator.meta")
    val code = android.defaultConfig.versionCode!!
    val name = android.defaultConfig.versionName!!
    inputs.file(apk)
    inputs.property("versionCode", code)
    inputs.property("versionName", name)
    outputs.file(info)
    doLast {
        require(name.matches(Regex("[0-9]+[.][0-9]+[.][0-9]+")))
        val file = apk.get().asFile
        val sha = MessageDigest.getInstance("SHA-256")
        file.inputStream().buffered().use { input ->
            val buffer = ByteArray(65536)
            while (true) {
                val count = input.read(buffer)
                if (count < 0) break
                sha.update(buffer, 0, count)
            }
        }
        val digest = sha.digest().joinToString("") { "%02x".format(it) }
        info.get().asFile.writeText("$code:$name:${file.length()}:$digest\n")
    }
}
tasks.matching { it.name == "assembleDebug" }.configureEach { dependsOn(updateInfo) }
