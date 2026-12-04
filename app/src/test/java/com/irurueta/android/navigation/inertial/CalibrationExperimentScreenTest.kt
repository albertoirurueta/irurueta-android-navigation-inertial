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
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollToNode
import androidx.compose.ui.test.hasScrollAction
import androidx.compose.ui.test.hasText
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour and accessibility tests of [CalibrationExperimentScreen]. Screenshots of every
 * state x size x direction x theme are produced by [CalibrationExperimentScreenshotTest].
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(qualifiers = "w360dp-h1200dp-xxhdpi")
class CalibrationExperimentScreenTest {

    @get:Rule
    val composeRule = createComposeRule()

    private var current by mutableStateOf(CalibrationExperimentUiState())
    private var events = CalibrationExperimentEvents()
    private var contentSet = false

    @Test
    fun empty_disablesSaveRestoreAndShare_andStartButtonsWork() {
        var startCalibration = 0
        var startExperiment = 0
        show(
            ExperimentFixtures.screen("empty", "typical"),
            CalibrationExperimentEvents(
                onStartCalibration = { startCalibration++ },
                onStartExperiment = { startExperiment++ }
            )
        )

        composeRule.onNodeWithText("Save result").assertIsNotEnabled()
        composeRule.onNodeWithText("Restore result").assertIsNotEnabled()
        composeRule.onNodeWithText("Share as text").assertIsNotEnabled()
        composeRule.onNodeWithText("Share as JSON").assertIsNotEnabled()
        composeRule.onNodeWithText("Start calibration").assertIsEnabled().performClick()
        composeRule.onNodeWithText("Start experiment").assertIsEnabled().performClick()
        assertEquals(1, startCalibration)
        assertEquals(1, startExperiment)
    }

    @Test
    fun default_enablesSaveRestoreAndShare() {
        var save = 0
        var restore = 0
        var text = 0
        var json = 0
        show(
            ExperimentFixtures.screen("default", "typical"),
            CalibrationExperimentEvents(
                onSaveResult = { save++ }, onRestoreResult = { restore++ },
                onExportText = { text++ }, onExportJson = { json++ }
            )
        )

        composeRule.onNodeWithText("Calibration solved.").assertIsDisplayed()
        composeRule.onNodeWithText("Save result").assertIsEnabled().performClick()
        composeRule.onNodeWithText("Restore result").assertIsEnabled().performClick()
        composeRule.onNodeWithText("Share as text").assertIsEnabled().performClick()
        composeRule.onNodeWithText("Share as JSON").assertIsEnabled().performClick()
        assertEquals(listOf(1, 1, 1, 1), listOf(save, restore, text, json))
    }

    @Test
    fun running_showsStopAndElapsed_andDisablesProtocolAndShare() {
        var stops = 0
        show(
            ExperimentFixtures.screen("running", "minimal"),
            CalibrationExperimentEvents(onStopExperiment = { stops++ })
        )

        composeRule.onNodeWithText("Elapsed: 42 s").assertIsDisplayed()
        composeRule.onNodeWithText("At rest, 6DoF (60 s)").assertIsNotEnabled()
        composeRule.onNodeWithText("Share as text").assertIsNotEnabled()
        composeRule.onNodeWithText("Start calibration").assertIsNotEnabled()
        composeRule.onNodeWithText("Stop experiment").performClick()
        assertEquals(1, stops)
    }

    @Test
    fun calibrating_showsStopCalibration() {
        var stops = 0
        show(
            CalibrationExperimentUiState(calibratorPhase = CalibratorPhase.RUNNING),
            CalibrationExperimentEvents(onStopCalibration = { stops++ })
        )

        composeRule.onNodeWithText("Start experiment").assertIsNotEnabled()
        composeRule.onNodeWithText("Stop calibration").performClick()
        assertEquals(1, stops)
    }

    @Test
    fun error_showsCalibratorAndStorageErrors() {
        show(ExperimentFixtures.screen("error", "minimal"))

        composeRule.onNodeWithText("Calibration failed: UNRELIABLE_SENSOR").assertIsDisplayed()
        composeRule.onNodeWithText("There is no saved result").assertIsDisplayed()
    }

    @Test
    fun protocolSelector_reportsTheSelectedProtocol() {
        var selected: ExperimentProtocol? = null
        show(
            ExperimentFixtures.screen("empty", "minimal"),
            CalibrationExperimentEvents(onProtocolSelected = { selected = it })
        )

        composeRule.onNodeWithText("Move 0.5 m and stop (15 s)").performClick()

        assertEquals(ExperimentProtocol.MOVE, selected)
    }

    @Test
    fun manyVariants_areListedLazily_andLastOneIsReachable() {
        show(ExperimentFixtures.screen("default", "many"))

        composeRule.onNode(hasScrollAction())
            .performScrollToNode(hasText("Uncalibrated sensors with Android bias 12", substring = true))
        composeRule.onNodeWithText("Uncalibrated sensors with Android bias 12").assertIsDisplayed()
    }

    @Test
    fun accessibility_report() {
        // report level: findings are printed, never failing
        for (state in ExperimentFixtures.STATES) for (size in ExperimentFixtures.SIZES) {
            show(ExperimentFixtures.screen(state, size))
            val density = RuntimeEnvironment.getApplication().resources.displayMetrics.density
            UiAccessibility.check(
                composeRule.onRoot().fetchSemanticsNode(), density,
                "CalibrationExperimentScreen|$state-$size"
            )
        }
    }

    private fun show(
        state: CalibrationExperimentUiState,
        newEvents: CalibrationExperimentEvents = CalibrationExperimentEvents()
    ) {
        events = newEvents
        current = state
        if (!contentSet) {
            contentSet = true
            composeRule.setContent {
                MaterialTheme(colorScheme = lightColorScheme()) {
                    CalibrationExperimentScreen(
                        current,
                        CalibrationExperimentEvents(
                            onStartCalibration = { events.onStartCalibration() },
                            onStopCalibration = { events.onStopCalibration() },
                            onSaveResult = { events.onSaveResult() },
                            onRestoreResult = { events.onRestoreResult() },
                            onProtocolSelected = { events.onProtocolSelected(it) },
                            onStartExperiment = { events.onStartExperiment() },
                            onStopExperiment = { events.onStopExperiment() },
                            onExportText = { events.onExportText() },
                            onExportJson = { events.onExportJson() }
                        )
                    )
                }
            }
        }
        composeRule.waitForIdle()
    }
}
