import org.jetbrains.kotlin.gradle.dsl.JvmTarget

plugins {
    alias(libs.plugins.android.library)
    alias(libs.plugins.kotlin.android)
    `maven-publish`
}

android {
    namespace = "com.rmsftc.autopark.ftc"
    compileSdk = 34

    defaultConfig {
        minSdk = 24

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_1_8
        targetCompatibility = JavaVersion.VERSION_1_8
    }

    publishing {
        singleVariant("release") {
            withSourcesJar()
        }
    }

    testOptions {
        unitTests.all {
            it.useJUnitPlatform()
        }
    }
}

kotlin {
    compilerOptions {
        jvmTarget = JvmTarget.JVM_1_8
        // FTC SDK 12.0.0 is compiled with Kotlin 2.4 (metadata 2.4.0);
        // this project's compiler is 2.1.20, which reads metadata up to
        // 2.2.0. Without this flag those classes are "incompatible" and
        // the FIR checker crashes reporting them ("source must not be
        // null" in FirIncompatibleClassTypeChecker). Same flag as the
        // BehaviorArchitectures ftc module.
        freeCompilerArgs.add("-Xskip-metadata-version-check")
    }
}

dependencies {
    // The core types are part of this module's public API.
    api(project(":core"))

    // Pedro types appear in the public API (Pose, Path, Follower), so the
    // stdlib and Pedro must be visible to consumers too.
    api(kotlin("stdlib"))
    api(libs.pedropathing.core)

    // Direct FTCUtils Logger use in the ftc converters, same as core.
    // implementation, not api: consumers already receive :logger
    // transitively through core's api dependency (api(project(":core"))
    // above re-exports it), so an api declaration here would only
    // duplicate it in this module's published metadata.
    implementation(libs.ftcutils.logger)

    // Provided by the host robot app at runtime. Compile against the same
    // version the consuming Quickstart uses; never use implementation here.
    // (This module's own code does not reference FTC SDK types; the
    // dependency is here so consumers compiling against the published
    // artifact resolve the types Pedro's hardware classes reference.)
    compileOnly(libs.bundles.ftc)
    testImplementation(libs.bundles.ftc)

    implementation(libs.androidx.appcompat)
    implementation(libs.androidx.core.ktx)
    implementation(libs.material)

    // JUnit 4 for the template ExampleUnitTest.
    testImplementation(libs.junit)
    // JUnit 5 for the converter/path tests.
    testImplementation(libs.junit.jupiter)
    testImplementation(libs.junit.platform.suite)
    // Lets the JUnit 4 tests keep running under the JUnit Platform.
    testImplementation(libs.junit.vintage.engine)

    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(libs.androidx.junit)
}

publishing {
    publications {
        register<MavenPublication>("release") {
            groupId = project.group.toString()
            artifactId = "ftc"
            version = project.version.toString()

            afterEvaluate {
                from(components["release"])
            }
        }
    }
}
