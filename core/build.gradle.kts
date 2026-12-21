import org.jetbrains.kotlin.gradle.dsl.JvmTarget

plugins {
    `java-library`
    alias(libs.plugins.kotlin.jvm)
    `maven-publish`
}

java {
    sourceCompatibility = JavaVersion.VERSION_1_8
    targetCompatibility = JavaVersion.VERSION_1_8
    withSourcesJar()
}

kotlin {
    compilerOptions {
        jvmTarget = JvmTarget.JVM_1_8
    }
}

dependencies {
    // JTS types appear in the public API (Obstacle wraps a Geometry),
    // so it must be visible to consumers too.
    api(libs.jts.core)

    api(kotlin("stdlib"))

    // Direct FTCUtils Logger use (no autopark Log wrapper): the
    // lightweight :logger module only, not all of FTCUtils core. api
    // (not implementation) is required, not a preference:
    // logging.AutoParkLogType implements FTCUtils' LogType in this
    // module's public API and consumers pass it to
    // Logger.enableType(...), so the supertype must be on consumers'
    // compile classpath; hiding it behind implementation would break
    // that call site. Same pattern as BehaviorArchitectures' pure
    // modules. Tradeoff: core is no longer dependency-free for
    // logging — it gains this one small pure-JVM module so planners
    // log to the plain Logger.
    api(libs.ftcutils.logger)

    testImplementation(libs.junit)
    testImplementation(libs.junit.jupiter)
    testImplementation(libs.junit.platform.suite)
}

tasks.test {
    useJUnitPlatform()
}

publishing {
    publications {
        create<MavenPublication>("release") {
            groupId = project.group.toString()
            artifactId = "core"
            version = project.version.toString()

            afterEvaluate {
                from(components["java"])
            }
        }
    }
}
