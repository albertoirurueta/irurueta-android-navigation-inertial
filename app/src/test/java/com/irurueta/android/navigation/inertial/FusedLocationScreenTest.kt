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
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.assertTextContains
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.onAllNodesWithContentDescription
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour and accessibility tests of [FusedLocationScreen], [CheckpointPanel] and
 * [FusionHealthPanel]. Screenshots are produced by [FusedLocationScreenshotTest].
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class FusedLocationScreenTest {

    @get:Rule
    val composeRule = createComposeRule()

    private val plan = FusedLocationFixtures.plan(4)

    @Test
    fun stopped_showsStartAndTheButtonStartsTheRun() {
        var clicks = 0
        show(FusedLocationFixtures.screen(plan, FusedLocationUiState()), FusedLocationScreenActions(onStartStop = { clicks++ }))

        composeRule.onNodeWithContentDescription("Start").performScrollTo().assertIsEnabled().performClick()

        assertEquals(1, clicks)
    }

    @Test
    fun running_showsStopAndTheButtonStopsTheRun() {
        var clicks = 0
        show(
            FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30),
            FusedLocationScreenActions(onStartStop = { clicks++ })
        )

        composeRule.onNodeWithContentDescription("Stop").performScrollTo().performClick()

        assertEquals(1, clicks)
    }

    @Test
    fun resetAndRecordButtons_raiseTheirEvents() {
        var reset = 0
        var record = 0
        show(
            FusedLocationFixtures.screen(plan, FusedLocationUiState()),
            FusedLocationScreenActions(onReset = { reset++ }, onRecordToggle = { record++ })
        )

        composeRule.onNodeWithContentDescription("Reset").performScrollTo().performClick()
        composeRule.onNodeWithContentDescription("Record").performScrollTo().performClick()

        assertEquals(1, reset)
        assertEquals(1, record)
    }

    @Test
    fun recording_offersToStopTheRecordingAndShowsThePath() {
        show(FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30), FusedLocationScreenActions())

        composeRule.onNodeWithContentDescription("Stop recording").assertIsEnabled()
        composeRule.onNodeWithContentDescription("Fused location status")
            .assertTextContains("Recording: /sdcard/recordings/run1_fused.csv", substring = true)
    }

    @Test
    fun checkpointButton_marksTheNextCheckpointOnlyWhileRunning() {
        var marks = 0
        val actions = FusedLocationScreenActions(onMarkCheckpoint = { marks++ })
        show(FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30), actions)

        composeRule.onNodeWithContentDescription("Mark checkpoint c3").performScrollTo().assertIsEnabled().performClick()
        assertEquals(1, marks)

        show(FusedLocationFixtures.screen(plan, FusedLocationUiState()), actions)
        composeRule.onNodeWithContentDescription("Mark checkpoint c1").performScrollTo().assertIsNotEnabled()
    }

    @Test
    fun checkpointButton_withoutNextCheckpoint_isDisabled() {
        show(
            FusedLocationFixtures.screen(plan, FusedLocationFixtures.running()).copy(nextCheckpointId = null),
            FusedLocationScreenActions()
        )

        composeRule.onNodeWithContentDescription("No checkpoint to mark").performScrollTo().assertIsNotEnabled()
    }

    @Test
    fun optionSwitches_reportTheNewOptions() {
        var options: FusedLocationOptions? = null
        var calibration: Boolean? = null
        val start = FusedLocationFixtures.screen(plan, FusedLocationUiState())
        show(
            start,
            FusedLocationScreenActions(
                onOptionsChange = { options = it }, onCalibrationChange = { calibration = it }
            )
        )

        composeRule.onNodeWithText("Magnetometer").performScrollTo().performClick()
        assertEquals(start.options.copy(useMagnetometer = false), options)
        composeRule.onNodeWithText("Floor constraint").performScrollTo().performClick()
        assertEquals(start.options.copy(floorConstraint = true), options)
        composeRule.onNodeWithText("Pedestrian dead reckoning").performScrollTo().performClick()
        assertEquals(start.options.copy(pedestrian = false), options)
        composeRule.onNodeWithText("Submit ranges (off: Wi-Fi position fixes)").performScrollTo().performClick()
        assertEquals(start.options.copy(source = FusionSource.FIXES), options)
        composeRule.onNodeWithText("Use stored calibration").performScrollTo().performClick()
        assertEquals(true, calibration)
    }

    @Test
    fun calibrationSwitch_isHiddenWhenNothingIsStored() {
        show(
            FusedLocationFixtures.screen(plan, FusedLocationUiState()).copy(calibrationAvailable = false),
            FusedLocationScreenActions()
        )

        composeRule.onAllNodesWithText("Use stored calibration").assertCountEquals(0)
    }

    @Test
    fun planButtons_raiseTheirEvents() {
        var sample = 0
        var open = 0
        show(
            FusedLocationFixtures.screen(plan, FusedLocationUiState()),
            FusedLocationScreenActions(onUseSamplePlan = { sample++ }, onOpenPlan = { open++ })
        )

        composeRule.onNodeWithContentDescription("Use sample plan").performScrollTo().performClick()
        composeRule.onNodeWithContentDescription("Open plan file").performScrollTo().performClick()

        assertEquals(1, sample)
        assertEquals(1, open)
    }

    @Test
    fun floorPlan_isExposedWithADescription() {
        show(FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30), FusedLocationScreenActions())

        composeRule.onNode(hasContentDescription("Floor plan: 4 access points", substring = true)).assertExists()
    }

    @Test
    fun noPlan_saysSo() {
        show(FusedLocationFixtures.screen(null, FusedLocationUiState()), FusedLocationScreenActions())

        composeRule.onNodeWithText("No floor plan loaded").assertExists()
        composeRule.onNodeWithContentDescription("Fused location status")
            .assertTextContains("No floor plan", substring = true)
    }

    @Test
    fun noSignal_saysItWaitsForRanges() {
        show(FusedLocationFixtures.screen(plan, FusedLocationFixtures.noSignal()), FusedLocationScreenActions())

        composeRule.onNodeWithText("Waiting for Wi-Fi ranges").assertExists()
    }

    @Test
    fun examplePlan_saysThatNoPositionCanAppear() {
        val text = javaClass.classLoader!!.getResource("assets/floor_plan_sample.txt")?.readText()
            ?: java.io.File("src/main/assets/floor_plan_sample.txt").readText()
        val example = FusedFloorPlanParser.parse(text)
        show(FusedLocationFixtures.screen(example, FusedLocationFixtures.noSignal()), FusedLocationScreenActions())

        composeRule.onNodeWithText("Example plan: no range can be received").assertExists()
        composeRule.onNodeWithContentDescription("Fused location status")
            .assertTextContains("only an example", substring = true)
    }

    @Test
    fun nearbyAccessPoints_listsTheOnesThatCanBeRanged() {
        show(FusedLocationFixtures.screen(plan, FusedLocationUiState()), FusedLocationScreenActions())

        composeRule.onNodeWithText("4 of the 5 access points in range support Wi-Fi RTT").performScrollTo().assertExists()
        composeRule.onNodeWithText("02:00:00:00:00:02  office  -42 dBm").performScrollTo().assertExists()
        composeRule.onAllNodesWithText("02:00:00:00:01:00", substring = true).assertCountEquals(0)
    }

    @Test
    fun nearbyAccessPoints_aboveTheLimit_countsTheRest() {
        show(
            FusedLocationFixtures.screen(FusedLocationFixtures.plan(40), FusedLocationUiState()),
            FusedLocationScreenActions()
        )

        composeRule.onNodeWithText("and 20 more").performScrollTo().assertExists()
    }

    @Test
    fun healthPanel_exposesTheLinesAsOneElement() {
        show(FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30), FusedLocationScreenActions())

        composeRule.onNode(hasContentDescription("Fusion health. Heading: 45.0°", substring = true))
            .performScrollTo().assertExists()
    }

    @Test
    fun accessibility_report() {
        val states = linkedMapOf(
            "no-plan" to FusedLocationFixtures.screen(null, FusedLocationUiState()),
            "no-signal" to FusedLocationFixtures.screen(plan, FusedLocationFixtures.noSignal()),
            "running" to FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), 30)
        )
        for ((name, state) in states) {
            show(state, FusedLocationScreenActions())
            val report = UiAccessibility.check(
                composeRule.onRoot().fetchSemanticsNode(), 1f, "FusedLocationScreen|$name"
            )
            assertEquals(0, report.unnamedClickables)
        }
    }

    @Test
    fun keepsScreenOn_whileRunningOrRecording() {
        val idle = FusedLocationFixtures.screen(plan, FusedLocationUiState())
        assertFalse(keepsScreenOn(idle))
        assertTrue(keepsScreenOn(idle.copy(ui = FusedLocationUiState(running = true))))
        assertTrue(keepsScreenOn(idle.copy(recording = true)))
    }

    @Test
    fun recordAction_startsTheRunBeforeRecordingWhenStopped() {
        assertEquals(RecordAction.START_RUN_AND_RECORD, recordAction(running = false, recording = false))
        assertEquals(RecordAction.RECORD, recordAction(running = true, recording = false))
        assertEquals(RecordAction.STOP_RECORDING, recordAction(running = true, recording = true))
        assertEquals(RecordAction.STOP_RECORDING, recordAction(running = false, recording = true))
    }

    @Test
    fun statusMessage_prefersTheMessageThenDescribesPlanHardwareAndPermissions() {
        val base = FusedLocationFixtures.screen(plan, FusedLocationUiState())

        assertEquals("boom", statusMessage(base.copy(message = "boom")))
        assertEquals(
            "Plan: Sample plan (4 access points)\nAccess points of the plan: 4 of 4 in range, 4 with Wi-Fi RTT",
            statusMessage(base)
        )
        assertTrue(statusMessage(base.copy(rttSupported = false)).contains("no Wi-Fi RTT"))
        assertTrue(statusMessage(base.copy(permissionsGranted = false)).contains("Permission needed"))
        assertTrue(statusMessage(base.copy(plan = null)).startsWith("No floor plan"))
        assertTrue(statusMessage(base.copy(recordingPath = "/a.csv")).endsWith("Recorded: /a.csv"))
        assertTrue(statusMessage(base.copy(recordingPath = "/a.csv", recording = true)).endsWith("Recording: /a.csv"))
        assertTrue(
            statusMessage(
                base.copy(recordingPath = "/a.csv", recording = true, ui = FusedLocationUiState(recordingErrorCount = 2L))
            ).endsWith("2 lines could not be written")
        )
    }

    @Test
    fun fusionHealthLines_formatValuesAndMarkMissingOnesWithADash() {
        val lines = fusionHealthLines(FusedLocationFixtures.running())

        assertEquals("Heading: 45.0° ± 4.6°  aligned", lines[0])
        assertEquals("Updates: 340 accepted, 12 rejected, 3 skipped", lines[1])
        assertEquals("Queue: 1 stale, 0 dropped", lines[2])
        assertEquals("Innovation (NIS): range 0.90, fix -", lines[3])
        assertEquals("Last range: 0.4 s ago, 355 received", lines[4])
        assertEquals("Output rate: 198 Hz", lines[5])

        val empty = fusionHealthLines(FusedLocationUiState())
        assertEquals("Heading: - ± -  unaligned", empty[0])
        assertEquals("Last range: - s ago, 0 received", empty[4])
        assertEquals("Output rate: - Hz", empty[5])
        assertTrue(
            fusionHealthLines(FusedLocationUiState(headingAidingState = HeadingAidingState.LOST))[0].endsWith("lost")
        )
    }

    @Test
    fun checkpointSummaryText_formatsErrorsInMeters() {
        assertEquals("Wi-Fi: no checkpoints", checkpointSummaryText("Wi-Fi", CheckpointSummary()))
        assertEquals(
            "Fused: n=2, RMS 0.60 m, 95% 0.80 m, max 0.85 m",
            checkpointSummaryText("Fused", CheckpointSummary(2, 0.6, 0.8, 0.85))
        )
    }

    private fun show(state: FusedLocationScreenState, actions: FusedLocationScreenActions) {
        if (!contentSet) {
            contentSet = true
            composeRule.setContent {
                val current = current ?: return@setContent
                MaterialTheme { FusedLocationScreen(current.first, current.second) }
            }
        }
        current = state to actions
        composeRule.waitForIdle()
    }

    private var contentSet = false
    private var current by mutableStateOf<Pair<FusedLocationScreenState, FusedLocationScreenActions>?>(null)
}
