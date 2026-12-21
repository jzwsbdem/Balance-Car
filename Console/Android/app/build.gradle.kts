plugins {
    id("com.android.application")
}

val sharedAssets = layout.buildDirectory.dir("generated/consoleAssets")
val desktopStyle = rootProject.file("../style.css")
val desktopTheme = layout.buildDirectory.file("generated/desktopTheme/desktop-theme.css")
val extractConsoleTheme by tasks.registering {
    inputs.file(desktopStyle)
    outputs.file(desktopTheme)
    doLast {
        val variables = Regex(":root\\s*\\{[^}]*}").find(desktopStyle.readText())
            ?: error("Desktop Console theme is missing")
        val output = desktopTheme.get().asFile
        output.parentFile.mkdirs()
        output.writeText(variables.value + "\n")
    }
}
val syncConsoleAssets by tasks.registering(Sync::class) {
    dependsOn(extractConsoleTheme)
    from(desktopTheme)
    from(rootProject.file("../js")) {
        include("protocol.js", "oled-font.js", "oled-menu.js", "oled.js", "scope.js", "gamepad.js")
        into("js")
    }
    into(sharedAssets)
}

android {
    namespace = "sirius.jzwsbdem.balance"
    compileSdk = 35
    buildToolsVersion = "35.0.0"
    defaultConfig {
        applicationId = "sirius.jzwsbdem.balance"
        minSdk = 26
        targetSdk = 34
        versionCode = 2
        versionName = "1.1"
    }
    sourceSets["main"].assets.srcDir(sharedAssets)
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
}

tasks.named("preBuild") { dependsOn(syncConsoleAssets) }
tasks.withType<JavaCompile>().configureEach { options.encoding = "UTF-8" }

tasks.register<Copy>("packagePortable") {
    dependsOn("assembleDebug")
    from(layout.buildDirectory.file("outputs/apk/debug/app-debug.apk"))
    into(rootProject.layout.projectDirectory.dir("dist"))
    rename { "BalanceCarConsole-Portable.apk" }
}
