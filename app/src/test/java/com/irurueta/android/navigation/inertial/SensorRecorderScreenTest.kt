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
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.platform.LocalLayoutDirection
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.assertTextContains
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.performClick
import androidx.compose.ui.unit.LayoutDirection
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour and accessibility tests of [SensorRecorderScreen]. Screenshots of every
 * state x direction x theme are produced by [SensorRecorderScreenshotTest].
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as
 * `A11Y|...` lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class SensorRecorderScreenTest {

    @get:Rule
    val composeRule = createComposeRule()

    private val states = linkedMapOf(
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

    private class Config(val state: RecorderUiState, val rtl: Boolean, val dark: Boolean)

    private var config by mutableStateOf<Config?>(null)
    private var contentSet = false
    private var onRate: (Int) -> Unit = {}
    private var onName: (String) -> Unit = {}
    private var onStartStop: () -> Unit = {}

    private fun show(
        state: RecorderUiState,
        rtl: Boolean,
        dark: Boolean,
        onRate: (Int) -> Unit = {},
        onName: (String) -> Unit = {},
        onStartStop: () -> Unit = {}
    ) {
        this.onRate = onRate
        this.onName = onName
        this.onStartStop = onStartStop
        config = Config(state, rtl, dark)
        if (!contentSet) {
            contentSet = true
            composeRule.setContent {
                val c = config ?: return@setContent
                CompositionLocalProvider(
                    LocalLayoutDirection provides
                            if (c.rtl) LayoutDirection.Rtl else LayoutDirection.Ltr
                ) {
                    MaterialTheme(
                        colorScheme = if (c.dark) darkColorScheme() else lightColorScheme()
                    ) {
                        SensorRecorderScreen(
                            c.state, { onRate(it) }, { onName(it) }, { onStartStop() }
                        )
                    }
                }
            }
        }
        composeRule.waitForIdle()
    }

    @Test
    fun idle_controlsAreEnabledAndButtonStarts() {
        var clicks = 0
        show(states.getValue("idle"), rtl = false, dark = false, onStartStop = { clicks++ })

        composeRule.onNodeWithContentDescription("Start recording").assertIsEnabled().performClick()
        composeRule.onNodeWithContentDescription("Recording file name").assertIsEnabled()
        assertEquals(1, clicks)
    }

    @Test
    fun recording_controlsAreDisabledButStopWorks() {
        var clicks = 0
        show(states.getValue("recording"), rtl = false, dark = false, onStartStop = { clicks++ })

        composeRule.onNodeWithContentDescription("Stop recording").assertIsEnabled().performClick()
        composeRule.onNodeWithContentDescription("Recording file name").assertIsNotEnabled()
        composeRule.onNodeWithText("200 Hz").assertIsNotEnabled()
        assertEquals(1, clicks)
    }

    @Test
    fun rateSelector_reportsSelectedRate() {
        var rate = 0
        show(states.getValue("idle"), rtl = false, dark = false, onRate = { rate = it })

        composeRule.onNodeWithText("500 Hz").performClick()

        assertEquals(500, rate)
    }

    @Test
    fun accessibility_report() {
        // report level: every control must expose a name; findings are printed, never failing
        for ((name, state) in states) {
            show(state, rtl = false, dark = false)
            val nodes = composeRule.onRoot().fetchSemanticsNode()
            var unnamed = 0
            fun visit(n: androidx.compose.ui.semantics.SemanticsNode) {
                val config = n.config
                val clickable = config.contains(androidx.compose.ui.semantics.SemanticsActions.OnClick)
                val named = config.contains(androidx.compose.ui.semantics.SemanticsProperties.ContentDescription) ||
                        config.contains(androidx.compose.ui.semantics.SemanticsProperties.Text)
                if (clickable && !named) unnamed++
                n.children.forEach { visit(it) }
            }
            visit(nodes)
            println("A11Y|SensorRecorderScreen|$name|clickable nodes without name=$unnamed")
        }
    }

    @Test
    fun statusText_whenIdleWithError_showsTheError() {
        assertEquals(
            "Cannot record: run1.csv already exists",
            statusText(RecorderUiState(error = "run1.csv already exists"))
        )
        assertEquals("Ready to record", statusText(RecorderUiState()))
    }
}
