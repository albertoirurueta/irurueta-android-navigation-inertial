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

import android.os.SystemClock
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.junit4.createEmptyComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.lifecycle.Lifecycle
import androidx.test.core.app.ActivityScenario
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Smoke test of the fused location screen ([FusedLocationActivity]) on a device or emulator.
 *
 * It launches the screen with the floor plan bundled in the assets, checks that the floor plan,
 * the fusion health panel and the checkpoint button are displayed, and starts and stops the run,
 * which must survive on a device without Wi-Fi RTT support (an emulator): the screen then runs
 * with the inertial sensors alone. A crash of the application process fails the test.
 *
 * Run it with `./gradlew :app:connectedDebugAndroidTest`; the continuous integration runs it on an
 * emulator, which has no Wi-Fi RTT. It does not grant any runtime
 * permission, so on a device that supports RTT the permission request would cover the screen
 * after tapping Start.
 */
@RunWith(AndroidJUnit4::class)
class FusedLocationSmokeTest {

    /**
     * Compose test rule that does not launch any activity, so that the test launches the screen
     * with an [ActivityScenario].
     */
    @get:Rule
    val composeRule = createEmptyComposeRule()

    /**
     * The screen shows its title, the floor plan, the checkpoint button and the fusion health
     * panel, and survives a start and a stop of the run.
     */
    @Test
    fun fusedLocationActivity_whenStartedAndStopped_showsPanelsAndSurvives() {
        ActivityScenario.launch(FusedLocationActivity::class.java).use { scenario ->
            composeRule.onNodeWithText(TITLE).assertIsDisplayed()
            composeRule.onNodeWithContentDescription(FLOOR_PLAN, substring = true).assertIsDisplayed()
            composeRule.onNodeWithText(CHECKPOINTS).performScrollTo().assertIsDisplayed()
            composeRule.onNodeWithContentDescription(MARK_CHECKPOINT)
                .performScrollTo().assertIsDisplayed()
            composeRule.onNodeWithContentDescription(FUSION_HEALTH, substring = true)
                .performScrollTo().assertIsDisplayed()

            composeRule.onNodeWithContentDescription(START).performScrollTo().performClick()
            scenario.moveToState(Lifecycle.State.RESUMED)
            SystemClock.sleep(SETTLE_MILLIS)
            composeRule.waitUntil(WAIT_MILLIS) {
                composeRule.onAllNodes(hasContentDescription(STOP)).fetchSemanticsNodes().isNotEmpty()
            }
            composeRule.onNodeWithContentDescription(STOP).performScrollTo().performClick()
            InstrumentationRegistry.getInstrumentation().waitForIdleSync()

            assertEquals(Lifecycle.State.RESUMED, scenario.state)
            scenario.onActivity { activity -> assertFalse(activity.isFinishing) }
        }
    }

    private companion object {
        /** Time the run is left active, in milliseconds. */
        const val SETTLE_MILLIS = 1500L

        /** Maximum time waited for the run to start, in milliseconds. */
        const val WAIT_MILLIS = 10000L

        const val TITLE = "Fused location"
        const val FLOOR_PLAN = "Floor plan"
        const val CHECKPOINTS = "Checkpoints"
        /** Description of the checkpoint button with the first checkpoint of the bundled plan. */
        const val MARK_CHECKPOINT = "Mark checkpoint c1"
        const val FUSION_HEALTH = "Fusion health"
        const val START = "Start"
        const val STOP = "Stop"
    }
}
