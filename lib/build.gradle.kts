import com.vanniktech.maven.publish.AndroidSingleVariantLibrary
import org.gradle.testing.jacoco.plugins.JacocoTaskExtension
import org.jetbrains.kotlin.gradle.dsl.JvmTarget

// Android SDK level used for compileSdk, targetSdk and the Sonar android.jar path.
val androidSdkLevel = 37
// Minor API level of the compile SDK: Compose 1.13 (BOM 2026.12.00) requires android-37.1
val androidSdkMinorLevel = 1

plugins {
    alias(libs.plugins.android.library)
    alias(libs.plugins.dokka)
    alias(libs.plugins.sonarqube)
    alias(libs.plugins.publish)
}

val libraryVersion = "1.1.1-SNAPSHOT"

android {
    namespace = "com.irurueta.android.navigation.inertial"
    compileSdk {
        version = release(androidSdkLevel) { minorApiLevel = androidSdkMinorLevel }
    }

    defaultConfig {
        minSdk = 26
        testOptions.targetSdk = androidSdkLevel

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"

        val buildNumber = System.getenv("BUILD_NUMBER")
        val apkPrefixLabels = listOf("inertial-navigation", libraryVersion, buildNumber)
        base.archivesName = apkPrefixLabels.filter({ it != "" }) .joinToString("-")
    }

    buildTypes {
        debug {
            enableUnitTestCoverage = true
            enableAndroidTestCoverage = true
        }
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    buildFeatures {
        buildConfig = true
    }
    testOptions {
        unitTests {
            isIncludeAndroidResources = true
            all {
                // two test processes on the same machine: most of the time goes to simulations that
                // use one or two threads, so a single process leaves cores of a 4-core CI runner idle.
                // Each process has its own heap (see maxHeapSize in the root build file). The test
                // task ends when both processes have ended, and both append to one coverage file.
                it.maxParallelForks = 2
                // classes loaded by Robolectric's sandbox class loader have no code source and
                // are otherwise missing from the unit test coverage report
                it.extensions.configure(JacocoTaskExtension::class.java) {
                    isIncludeNoLocationClasses = true
                    excludes = listOf("jdk.internal.*")
                }
            }
        }
    }
    packaging {
        resources {
            excludes.add("META-INF/LICENSE-notice.md")
            excludes.add("META-INF/LICENSE.md")
        }
    }
}
kotlin {
    compilerOptions {
        jvmTarget = JvmTarget.JVM_17
    }
}

sonar {
    properties {
        property("sonar.scanner.skipJreProvisioning", true)
        property("sonar.projectKey", "albertoirurueta_irurueta-android-navigation-inertial")
        property("sonar.projectName", "irurueta-android-navigation-inertial")
        property("sonar.organization", "albertoirurueta-github")
        property("sonar.host.url", "https://sonarcloud.io")

        // Absolute paths: the Sonar plugin appends the Android source directories as absolute paths and
        // de-duplicates by resolving each path against the working directory (the root project), so
        // relative paths here would be indexed twice ("can't be indexed twice").
        property("sonar.tests", listOf(file("src/test/java"), file("src/androidTest/java")))
        property("sonar.test.inclusions",
            listOf("**/*Test*/**", "src/androidTest/**", "src/test/**"))
        property("sonar.test.exclusions",
            listOf("**/*Test*/**", "src/androidTest/**", "src/test/**"))
        property("sonar.sourceEncoding", "UTF-8")
        property("sonar.sources", file("src/main/java"))
        property("sonar.exclusions", "**/*Test*/**,*.json,'**/*test*/**,**/.gradle/**,**/R.class")

        val libraries = androidComponents.sdkComponents.sdkDirectory.get().asFile.path + "/platforms/android-$androidSdkLevel.$androidSdkMinorLevel/android.jar"
        property("sonar.libraries", libraries)
        property("sonar.java.libraries", libraries)
        property("sonar.java.test.libraries", libraries)
        property("sonar.binaries", "build/intermediates/javac/debug/compileDebugJavaWithJavac/classes,build/intermediates/built_in_kotlinc/debug/compileDebugKotlin/classes")
        property("sonar.java.binaries", "build/intermediates/javac/debug/compileDebugJavaWithJavac/classes,build/intermediates/built_in_kotlinc/debug/compileDebugKotlin/classes")

        property("sonar.coverage.jacoco.xmlReportPaths",
            listOf("build/reports/coverage/androidTest/debug/connected/report.xml",
                "build/reports/coverage/test/report.xml"))
        property("sonar.java.coveragePlugin", "jacoco")
        property("sonar.junit.reportsPath",
            listOf("build/test-results/testDebugUnitTest",
                "build/outputs/androidTest-results/connected/debug"))
        property("sonar.android.lint.report", "build/reports/lint-results-debug.xml")
    }
}

dependencies {
    implementation(libs.material)
    api(libs.irurueta.algebra)
    api(libs.irurueta.navigation)
    api(libs.irurueta.navigation.inertial)
    api(libs.irurueta.navigation.inertial.extra)
    implementation(libs.play.services.location)
    testImplementation(libs.junit)
    testImplementation(libs.mockk.android)
    testImplementation(libs.robolectric)
    testImplementation(libs.androidx.test.core.ktx)
    testImplementation(libs.kotlin.reflect)
    testImplementation(libs.irurueta.test.utils)
    androidTestImplementation(libs.androidx.junit)
    androidTestImplementation(libs.androidx.rules)
    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(libs.androidx.test.core.ktx)
    androidTestImplementation(libs.androidx.test.ext.junit.ktx)
    androidTestImplementation(libs.mockk.android)
    androidTestImplementation(libs.irurueta.test.utils)
}

mavenPublishing {
    configure(AndroidSingleVariantLibrary(
        // the published variant
        variant = "release",
        // whether to publish a sources jar
        sourcesJar = true,
        // whether to publish a javadoc jar
        publishJavadocJar = true,
    ))

    publishToMavenCentral()
    signAllPublications()

    coordinates("com.irurueta", "irurueta-android-navigation-inertial", libraryVersion)

    pom {
        name.set("irurueta-android-navigation-inertial")
        description.set("Services and views to support inertial navigation")
        inceptionYear.set("2025")
        url.set("https://github.com/albertoirurueta/irurueta-android-navigation-inertial/")
        licenses {
            license {
                name.set("Apache License 2.0")
                url.set("https://github.com/albertoirurueta/irurueta-android-navigation-inertial/blob/main/LICENSE")
                distribution.set("https://github.com/albertoirurueta/irurueta-android-navigation-inertial/blob/main/LICENSE")
            }
        }
        developers {
            developer {
                id.set("albertoirurueta")
                name.set("Alberto Irurueta")
                email.set("alberto@irurueta.com")
                url.set("https://github.com/albertoirurueta/")
            }
        }
        scm {
            url.set("https://github.com/albertoirurueta/irurueta-android-navigation-inertial/")
            connection.set("scm:git:github.com/albertoirurueta/irurueta-android-navigation-inertial.git")
            developerConnection.set("scm:git:ssh://github.com/albertoirurueta/irurueta-android-navigation-inertial.git")
        }
    }
}

dokka {
    dokkaSourceSets {
        // Built-in Kotlin (AGP 9) no longer registers a source set named "main"
        configureEach {
            includes.from("module.md")
        }
    }
}
