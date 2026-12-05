plugins {
    alias(libs.plugins.android.application)
}

fun gitVersionName(): String {
    return providers.exec {
        commandLine("git", "describe", "--tags", "--always")
    }.standardOutput.asText.get().trim()
}

providers.gradleProperty("flycastBuildDir").orNull?.let {
    layout.buildDirectory.set(file(it))
}

android {
    namespace = "com.flycast.emulator"
    ndkVersion = "28.2.13676358"
    compileSdk = 36

    defaultConfig {
        applicationId = "com.flycast.emulator"
        minSdk = 21
        targetSdk = 35
        versionCode = 3304
        versionName = "${gitVersionName()}-andr36oid"
        vectorDrawables.useSupportLibrary = true
        ndk {
            abiFilters += "arm64-v8a"
        }

        externalNativeBuild {
            cmake {
                arguments += "-DANDROID_ARM_MODE=arm"
                arguments += "-DSENTRY_UPLOAD_URL="
                arguments += "-DUSE_OPENMP=OFF"
                arguments += "-DANDROID_WEAK_API_DEFS=ON"
                arguments += "-DCMAKE_JOB_POOLS=flycastCompile=6;flycastLink=1"
                arguments += "-DCMAKE_JOB_POOL_COMPILE=flycastCompile"
                arguments += "-DCMAKE_JOB_POOL_LINK=flycastLink"
                arguments += "-DFLYCAST_A35=ON"
                arguments += "-DFLYCAST_PGO=" + providers.gradleProperty("flycastPgo").getOrElse("")
                arguments += "-DFLYCAST_A35_LTO=" + providers.gradleProperty("flycastThinLto").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_JIT_MAP=" + providers.gradleProperty("flycastJitMap").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_REGISTER_CYCLES=" + providers.gradleProperty("flycastRegisterCycles").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_AICA_WORKER=" + providers.gradleProperty("flycastAicaWorker").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_AICA_PROBE=" + providers.gradleProperty("flycastAicaProbe").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_AICA_BATCHED=" + providers.gradleProperty("flycastAicaBatched").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_AICA_BATCH_SIZE=" + providers.gradleProperty("flycastAicaBatchSize").getOrElse("44")
                arguments += "-DFLYCAST_A35_AICA_DEFERRED=" + providers.gradleProperty("flycastAicaDeferred").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_FIGHT_JIT=" + providers.gradleProperty("flycastFightJit").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_TA_WORKER=" + providers.gradleProperty("flycastTaWorker").getOrElse("OFF")
                arguments += "-DFLYCAST_A35_MALI=" + providers.gradleProperty("flycastMali").getOrElse("OFF")
            }
        }

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
    externalNativeBuild {
        cmake {
            path = file("../../../CMakeLists.txt")
            version = "3.22.1"
            buildStagingDirectory = layout.buildDirectory.dir("native").get().asFile
        }
    }
    packaging {
        jniLibs {
            // not used
            excludes += "lib/*/libz.so"
            // This is necessary for libadrenotools custom driver loading
            useLegacyPackaging = true
        }
        resources {
            excludes += "META-INF/DEPENDENCIES"
        }
    }
}

dependencies {
    implementation(libs.appcompat)
    implementation(libs.commons.lang3)
    implementation(libs.httpclient5)
    implementation(libs.slf4j.android)
    implementation(fileTree("libs") { include("*.aar", "*.jar") })
    implementation(libs.documentfile)
    testImplementation(libs.junit)
    androidTestImplementation(libs.espresso.core)
    androidTestImplementation(libs.ext.junit)
}
