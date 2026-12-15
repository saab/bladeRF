import org.gradle.api.DefaultTask
import org.gradle.api.file.DirectoryProperty
import org.gradle.api.file.RegularFileProperty
import org.gradle.api.provider.Property
import org.gradle.api.tasks.Input
import org.gradle.api.tasks.InputFile
import org.gradle.api.tasks.OutputDirectory
import org.gradle.api.tasks.PathSensitive
import org.gradle.api.tasks.PathSensitivity
import org.gradle.api.tasks.TaskAction

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.plugin.compose")
}

// The FPGA images bundled in the APK: the newest hdl/quartus/<rev>xA9-<date>/
// <rev>xA9.rbf of this tree (directory names carry the build time), or the
// file given with -PfftRbf=... / -PscanfftRbf=...
val repo: File = rootDir.resolve("../../..").canonicalFile

fun bitstream(rev: String): File {
    (findProperty("${rev}Rbf") as String?)?.let { return file(it) }
    val dirs = repo.resolve("hdl/quartus").listFiles { f -> f.isDirectory && f.name.startsWith("${rev}xA9-") }
        ?.filter { it.resolve("${rev}xA9.rbf").isFile }?.sortedBy { it.name }
    val dir = dirs?.lastOrNull() ?: throw GradleException("no hdl/quartus/${rev}xA9-*/${rev}xA9.rbf: build it or pass -P${rev}Rbf=FILE")
    return dir.resolve("${rev}xA9.rbf")
}

abstract class BitstreamTask : DefaultTask() {
    @get:Input abstract val rev: Property<String>
    @get:InputFile @get:PathSensitive(PathSensitivity.NONE) abstract val rbf: RegularFileProperty
    @get:OutputDirectory abstract val outputDir: DirectoryProperty

    @TaskAction
    fun copy() {
        val out = outputDir.get().asFile
        out.deleteRecursively()
        out.resolve("fpga").mkdirs()
        val r = rev.get()
        rbf.get().asFile.copyTo(out.resolve("fpga/${r}xA9.rbf"))
        // which build was bundled, shown in the app
        out.resolve("fpga/sources.txt").writeText("$r: ${rbf.get().asFile.parentFile.name}\n")
    }
}

// one app per viewer: flavor name = FPGA revision
val VIEWERS = mapOf("fft" to "bladeRF FFT", "scanfft" to "bladeRF Scan")

val bitstreamTasks = VIEWERS.keys.associateWith { r ->
    tasks.register<BitstreamTask>("bitstream_$r") {
        rev.set(r)
        rbf.set(bitstream(r))
    }
}

android {
    namespace = "bladerf.viewer"
    compileSdk {
        version = release(37) { minorApiLevel = 2 }
    }
    ndkVersion = "28.2.13676358"

    defaultConfig {
        minSdk = 26
        targetSdk = 36
        versionCode = 1
        versionName = "1.0"
        ndk { abiFilters += listOf("arm64-v8a") }
        externalNativeBuild {
            cmake { arguments += listOf("-DANDROID_STL=c++_static") }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.31.6"
        }
    }

    flavorDimensions += "viewer"
    productFlavors {
        for ((r, label) in VIEWERS) create(r) {
            dimension = "viewer"
            applicationId = "bladerf.$r"
            resValue("string", "app_name", label)
            externalNativeBuild { cmake { arguments += "-DVIEWER=$r" } }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            // signed with the debug key so `assembleRelease` installs as is
            signingConfig = signingConfigs.getByName("debug")
        }
    }

    buildFeatures {
        compose = true
        resValues = true
    }
}

androidComponents {
    onVariants { variant ->
        val task = bitstreamTasks.getValue(variant.flavorName!!)
        variant.sources.assets?.addGeneratedSourceDirectory(task, BitstreamTask::outputDir)
    }
}

dependencies {
    implementation(platform("androidx.compose:compose-bom:2026.12.00"))
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.foundation:foundation")
    implementation("androidx.compose.material3:material3")
    implementation("androidx.activity:activity-compose:1.13.0")
    testImplementation("junit:junit:4.13.2")
}
