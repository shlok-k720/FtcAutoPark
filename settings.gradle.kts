pluginManagement {
    repositories {
        google()
        mavenCentral()
        gradlePluginPortal()
    }
}

dependencyResolutionManagement {
    repositories {
        google()
        mavenCentral()
        maven { url = uri("https://jitpack.io") }
        maven { url = uri("https://repo.dairy.foundation/releases") } // frozenmilk Sloth
    }
}

rootProject.name = "FtcAutoPark"

include(":core")
include(":ftc")
