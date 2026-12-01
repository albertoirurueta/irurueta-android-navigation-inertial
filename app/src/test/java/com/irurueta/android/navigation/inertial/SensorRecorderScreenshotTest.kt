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

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.platform.LocalLayoutDirection
import androidx.compose.ui.test.assertTextContains
import androidx.activity.ComponentActivity
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.unit.LayoutDirection
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.ParameterizedRobolectricTestRunner
import org.robolectric.annotation.GraphicsMode

/**
 * Captures [SensorRecorderScreen] in its idle, recording and stopped states, in LTR/RTL and
 * light/dark, as `.ui-screenshots/screen/SensorRecorderScreen/<state>--<direction>--<theme>.png`.
 * One test instance per combination, because a single compose activity can only be captured once
 * under Robolectric.
 *
 * @property stateName kebab-case name of the visual state.
 * @property state UI state to render.
 * @property rtl true for right-to-left layout.
 * @property dark true for the dark theme.
 */
@RunWith(ParameterizedRobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class SensorRecorderScreenshotTest(
    private val stateName: String,
    private val state: RecorderUiState,
    private val rtl: Boolean,
    private val dark: Boolean
) {

    @get:Rule
    val composeRule = createAndroidComposeRule<ComponentActivity>()

    @Test
    fun capture_stateDirectionTheme() {
        composeRule.setContent {
            CompositionLocalProvider(
                LocalLayoutDirection provides if (rtl) LayoutDirection.Rtl else LayoutDirection.Ltr
            ) {
                MaterialTheme(colorScheme = if (dark) darkColorScheme() else lightColorScheme()) {
                    SensorRecorderScreen(state, {}, {}, {})
                }
            }
        }

        composeRule.onNodeWithContentDescription("Recording status")
            .assertTextContains(statusText(state))
        val file = UiScreenshots.capture(
            composeRule.activity.window.decorView, "screen", "SensorRecorderScreen", stateName,
            if (rtl) "rtl" else "ltr", if (dark) "dark" else "light"
        )

        assertTrue(file.exists() && file.length() > 0)
    }

    companion object {
        private val STATES = linkedMapOf(
            "idle" to RecorderUiState(fileName = "run1.csv"),
            "recording" to RecorderUiState(
                phase = RecorderPhase.RECORDING, rateHz = 100, fileName = "run1.csv",
                sampleCount = 1234, filePath = "/sdcard/recordings/run1.csv"
            ),
            "stopped" to RecorderUiState(
                phase = RecorderPhase.STOPPED, rateHz = 100, fileName = "run1.csv",
                sampleCount = 5678, filePath = "/sdcard/recordings/run1.csv"
            )
        )

        /**
         * Test parameters: every state x direction x theme.
         *
         * @return parameter rows.
         */
        @JvmStatic
        @ParameterizedRobolectricTestRunner.Parameters(name = "{0}-rtl={2}-dark={3}")
        fun parameters(): List<Array<Any>> = STATES.flatMap { (name, state) ->
            listOf(false, true).flatMap { rtl ->
                listOf(false, true).map { dark -> arrayOf<Any>(name, state, rtl, dark) }
            }
        }
    }
}
