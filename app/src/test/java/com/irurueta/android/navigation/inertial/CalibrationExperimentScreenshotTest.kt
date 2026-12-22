/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package com.irurueta.android.navigation.inertial

import androidx.activity.ComponentActivity
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.platform.LocalLayoutDirection
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.unit.LayoutDirection
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.ParameterizedRobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * Captures [CalibrationExperimentScreen] in every state (default, running, empty, error and the
 * calibrating steps initializing, still and solving, and a result with every block or with the
 * accelerometer only, a finished rotation run and a running half-turn run) with
 * minimal (1 variant), typical (3) and many (12) variants, in LTR/RTL and light/dark, as
 * `.ui-screenshots/screen/CalibrationExperimentScreen/<state>--<direction>--<theme>--<size>.png`.
 * One test instance per combination, because a single compose activity can only be captured once
 * under Robolectric.
 *
 * @property stateName kebab-case visual state.
 * @property sizeName kebab-case fixture size.
 * @property rtl true for right-to-left layout.
 * @property dark true for the dark theme.
 */
@RunWith(ParameterizedRobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(qualifiers = "w360dp-h1600dp-xxhdpi")
class CalibrationExperimentScreenshotTest(
    private val stateName: String,
    private val sizeName: String,
    private val rtl: Boolean,
    private val dark: Boolean
) {

    @get:Rule
    val composeRule = createAndroidComposeRule<ComponentActivity>()

    @Test
    fun capture_stateSizeDirectionTheme() {
        composeRule.setContent {
            CompositionLocalProvider(
                LocalLayoutDirection provides if (rtl) LayoutDirection.Rtl else LayoutDirection.Ltr
            ) {
                MaterialTheme(colorScheme = if (dark) darkColorScheme() else lightColorScheme()) {
                    CalibrationExperimentScreen(ExperimentFixtures.screen(stateName, sizeName))
                }
            }
        }
        composeRule.waitForIdle()

        val file = UiScreenshots.capture(
            composeRule.activity.window.decorView, "screen", "CalibrationExperimentScreen",
            stateName, if (rtl) "rtl" else "ltr", if (dark) "dark" else "light", sizeName
        )

        assertTrue(file.exists() && file.length() > 0)
    }

    companion object {
        /**
         * Test parameters: every state x size x direction x theme.
         *
         * @return parameter rows.
         */
        @JvmStatic
        @ParameterizedRobolectricTestRunner.Parameters(name = "{0}-{1}-rtl={2}-dark={3}")
        fun parameters(): List<Array<Any>> = ExperimentFixtures.SCREEN_STATES.flatMap { state ->
            ExperimentFixtures.SIZES.flatMap { size ->
                listOf(false, true).flatMap { rtl ->
                    listOf(false, true).map { dark -> arrayOf<Any>(state, size, rtl, dark) }
                }
            }
        }
    }
}
