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
import androidx.compose.ui.semantics.ProgressBarRangeInfo
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.assertIsNotSelected
import androidx.compose.ui.test.assertIsSelected
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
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
    fun calibratingInitializing_showsKeepStillWarningAndProgress_withoutPositions() {
        show(ExperimentFixtures.screen("calibrating-initializing", "minimal"))

        composeRule.onNodeWithText("Calibrating.").assertIsDisplayed()
        assertOnlyStepTexts(INITIALIZING, INITIALIZATION_PROGRESS_40)
        assertAbsent(POSITIONS_PREFIX)
        assertProgress(0.4f)
    }

    @Test
    fun calibratingWaiting_beforeMeasurement_showsInitializationComplete() {
        show(
            CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING,
                calibrationStep = CalibrationStep.WAITING_FOR_POSITION,
                initializationProgress = 1f
            )
        )

        assertOnlyStepTexts(INITIALIZED)
        assertAbsent(POSITIONS_PREFIX)
    }

    @Test
    fun calibratingMoving_afterPositionRecorded_showsPositionRecordedAndCount() {
        show(
            CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING,
                calibrationStep = CalibrationStep.MOVING,
                initializationProgress = 1f, measurementsFound = 3, measurementsRequired = 13,
                lastPositionRecorded = true
            )
        )

        assertOnlyStepTexts(MOVING_CHIP, RECORDED_3)
        composeRule.onNodeWithText(POSITIONS_3_OF_13).assertIsDisplayed()
    }

    @Test
    fun calibratingSolving_disablesStopCalibration() {
        var stops = 0
        show(
            ExperimentFixtures.screen("calibrating-solving", "minimal"),
            CalibrationExperimentEvents(onStopCalibration = { stops++ })
        )

        composeRule.onNodeWithText("Stop calibration").assertIsNotEnabled().performClick()
        assertEquals(0, stops)
    }

    @Test
    fun calibratingMoving_showsMovingChipAndStep() {
        show(
            CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING, calibrationStep = CalibrationStep.MOVING,
                initializationProgress = 1f, measurementsFound = 3, measurementsRequired = 13
            )
        )

        assertOnlyStepTexts(MOVING_CHIP, MOVING_STEP)
        composeRule.onNodeWithText(POSITIONS_3_OF_13).assertIsDisplayed()
    }

    @Test
    fun calibratingStill_showsStillChipStepAndPositionsProgress() {
        show(ExperimentFixtures.screen("calibrating-still", "minimal"))

        assertOnlyStepTexts(STILL_CHIP, STILL_STEP)
        composeRule.onNodeWithText(POSITIONS_3_OF_13).assertIsDisplayed()
        assertProgress(3f / 13f)
    }

    @Test
    fun calibratingSkipped_showsSkippedNote_alsoOnceStillAgain() {
        show(
            CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING, calibrationStep = CalibrationStep.STILL,
                initializationProgress = 1f, measurementsFound = 3, measurementsRequired = 13,
                lastPositionSkipped = true
            )
        )

        assertOnlyStepTexts(STILL_CHIP, STILL_STEP, SKIPPED)
    }

    @Test
    fun calibratingSolving_showsSolvingAndIndeterminateProgress() {
        show(ExperimentFixtures.screen("calibrating-solving", "minimal"))

        assertOnlyStepTexts(SOLVING)
        composeRule.onNode(
            SemanticsMatcher.expectValue(
                SemanticsProperties.ProgressBarRangeInfo, ProgressBarRangeInfo.Indeterminate
            ),
            useUnmergedTree = true
        ).assertExists()
    }

    @Test
    fun notCalibrating_showsNoStepTexts() {
        show(ExperimentFixtures.screen("default", "minimal"))

        assertOnlyStepTexts()
    }

    @Test
    fun result_showsTheCalibrationResultCard() {
        show(ExperimentFixtures.screen("result", "minimal"))

        for (text in listOf(
            "Calibration result",
            "Temperature: 31.5 °C",
            "Sensor: uncalibrated accelerometer",
            "Not saved: only this experiment uses it until you press Save result",
            "x 0.0213",
            "y -0.0345",
            "z 0.0412",
            "2.100",
            "-0.900",
            "-1.200",
            "1.600",
            "Noise profile: measured",
            "Gyroscope bias (rad/s, device axes)",
            "x 0.0123",
            "y -0.0234",
            "z 0.0345",
            "Magnetometer hard iron (µT, device axes)",
            "x 12.34",
            "y -23.45",
            "z 34.56"
        )) {
            scrollTo(text)
            composeRule.onNodeWithText(text).assertIsDisplayed()
        }
        assertAbsent("not calibrated")
    }

    @Test
    fun result_ofAccelerometerOnly_saysTheOtherBlocksAreAbsent() {
        show(ExperimentFixtures.screen("result-accelerometer-only", "minimal"))

        for (text in listOf(
            "x 0.0213",
            "Noise profile: not measured",
            "Gyroscope: not calibrated",
            "Magnetometer: not calibrated (its calibration needs the location of the device)"
        )) {
            scrollTo(text)
            composeRule.onNodeWithText(text).assertIsDisplayed()
        }
        assertAbsent("Gyroscope bias")
        assertAbsent("Magnetometer hard iron")
    }

    @Test
    fun result_withoutAccelerometer_saysItIsAbsent() {
        val state = ExperimentFixtures.screen("result", "minimal")
        show(state.copy(resultSummary = ExperimentFixtures.RESULT_SUMMARY.copy(accelerometer = null)))

        scrollTo("Accelerometer: not calibrated")
        composeRule.onNodeWithText("Accelerometer: not calibrated").assertIsDisplayed()
        assertAbsent("Sensor: uncalibrated accelerometer")
    }

    @Test
    fun result_cardDescribesEveryBlock() {
        show(ExperimentFixtures.screen("result", "minimal"))

        composeRule.onNode(hasScrollAction()).performScrollToNode(
            hasContentDescription("gyroscope bias and magnetometer hard iron", substring = true)
        )
        composeRule.onNodeWithContentDescription("noise profile", substring = true)
            .assertIsDisplayed()
    }

    @Test
    fun result_whenSaved_saysItIsUsedByTheOtherScreens() {
        show(ExperimentFixtures.screen("result", "minimal").copy(resultSaved = true))

        scrollTo("Saved: used by the 3DoF and 6DoF screens when \"Use stored calibration\" is on")
        composeRule.onNodeWithText("Use stored calibration", substring = true).assertIsDisplayed()
        assertAbsent("Not saved")
    }

    @Test
    fun result_isHiddenWhileCalibratingAndWithoutResult() {
        show(
            ExperimentFixtures.screen("result", "minimal")
                .copy(calibratorPhase = CalibratorPhase.RUNNING)
        )
        assertAbsent("Calibration result")
    }

    @Test
    fun noResult_showsNoResultCard() {
        show(ExperimentFixtures.screen("default", "minimal"))

        assertAbsent("Calibration result")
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
    fun protocolSelector_offersTheRotationAndHalfTurnRuns() {
        val selected = mutableListOf<ExperimentProtocol>()
        show(
            ExperimentFixtures.screen("empty", "minimal"),
            CalibrationExperimentEvents(onProtocolSelected = { selected.add(it) })
        )

        composeRule.onNodeWithText("Rotate 90 º and stop (15 s)").performClick()
        composeRule.onNodeWithText("Half turn and stop (60 s)").performClick()

        assertEquals(
            listOf(ExperimentProtocol.ROTATION, ExperimentProtocol.HALF_TURN), selected
        )
    }

    @Test
    fun instruction_followsTheSelectedProtocol() {
        for ((protocol, instruction) in listOf(
            ExperimentProtocol.REST_ATTITUDE to "Put the device flat on the table",
            ExperimentProtocol.REST_POSE to "Put the device flat on the table",
            ExperimentProtocol.MOVE to "move the device 0.5 m",
            ExperimentProtocol.ROTATION to
                    "rotate the device 90 degrees flat on the table, then leave it still",
            ExperimentProtocol.HALF_TURN to
                    "turn it half a turn flat on the table, then leave it still"
        )) {
            show(ExperimentFixtures.screen("empty", "minimal").copy(protocol = protocol))

            composeRule.onNodeWithText(instruction, substring = true).assertIsDisplayed()
        }
    }

    @Test
    fun filterSelector_marksAndReportsTheFilter() {
        val selected = mutableListOf<ExperimentAttitudeFilter>()
        show(
            ExperimentFixtures.screen("empty", "minimal"),
            CalibrationExperimentEvents(onAttitudeFilterSelected = { selected.add(it) })
        )

        composeRule.onNodeWithText("Complementary").assertIsSelected()
        composeRule.onNodeWithText("Kalman").assertIsNotSelected().performClick()

        assertEquals(listOf(ExperimentAttitudeFilter.KALMAN), selected)
    }

    @Test
    fun filterSelector_isDisabledWhileRunning() {
        show(ExperimentFixtures.screen("running-half-turn", "minimal"))

        composeRule.onNodeWithText("Complementary").assertIsNotEnabled()
        composeRule.onNodeWithText("Kalman").assertIsNotEnabled()
    }

    @Test
    fun rotationRun_showsTheRotationErrorInTheRows() {
        show(ExperimentFixtures.screen("rotation", "minimal"))

        composeRule.onNodeWithText("Kalman").assertIsSelected()
        composeRule.onNode(hasScrollAction())
            .performScrollToNode(hasText("Rotation error: 1.234 º"))
        composeRule.onNodeWithText("Rotation error: 1.234 º").assertIsDisplayed()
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
        for (state in ExperimentFixtures.SCREEN_STATES) for (size in ExperimentFixtures.SIZES) {
            show(ExperimentFixtures.screen(state, size))
            val density = RuntimeEnvironment.getApplication().resources.displayMetrics.density
            UiAccessibility.check(
                composeRule.onRoot().fetchSemanticsNode(), density,
                "CalibrationExperimentScreen|$state-$size"
            )
        }
    }

    private fun assertOnlyStepTexts(vararg expected: String) {
        for (text in expected) {
            composeRule.onNodeWithText(text, substring = text !in CHIP_TEXTS).assertIsDisplayed()
        }
        for (text in STEP_TEXTS - expected.toSet()) {
            assertAbsent(text)
        }
    }

    private fun scrollTo(text: String) {
        composeRule.onNode(hasScrollAction()).performScrollToNode(hasText(text))
    }

    private fun assertAbsent(text: String) {
        composeRule.onAllNodesWithText(text, substring = text !in CHIP_TEXTS, useUnmergedTree = true)
            .assertCountEquals(0)
    }

    private fun assertProgress(current: Float) {
        composeRule.onNode(
            SemanticsMatcher.expectValue(
                SemanticsProperties.ProgressBarRangeInfo, ProgressBarRangeInfo(current, 0f..1f)
            ),
            useUnmergedTree = true
        ).assertExists()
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
                            onAttitudeFilterSelected = { events.onAttitudeFilterSelected(it) },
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

    private companion object {
        const val INITIALIZING = "Keep the device completely still. Place it on a flat"
        const val INITIALIZATION_PROGRESS_40 = "Initializing: 40%"
        const val INITIALIZED = "Initialization complete."
        const val RECORDED_3 = "Position 3 recorded."
        const val MOVING_CHIP = "Moving"
        const val MOVING_STEP = "Moving. Place the device in a new position"
        const val STILL_CHIP = "Still"
        const val STILL_STEP = "Still. Hold this position"
        const val SKIPPED = "The last position was not held long enough"
        const val SOLVING = "All positions recorded. Solving the calibration"
        const val POSITIONS_PREFIX = "Positions recorded:"
        const val POSITIONS_3_OF_13 = "Positions recorded: 3 of 13"

        /** Chip texts, matched exactly because the step texts start with them. */
        val CHIP_TEXTS = setOf(MOVING_CHIP, STILL_CHIP)

        /** Texts that belong to one calibration step each. */
        val STEP_TEXTS = setOf(
            INITIALIZING, INITIALIZATION_PROGRESS_40, INITIALIZED, RECORDED_3, MOVING_CHIP,
            MOVING_STEP, STILL_CHIP, STILL_STEP, SKIPPED, SOLVING
        )
    }
}
