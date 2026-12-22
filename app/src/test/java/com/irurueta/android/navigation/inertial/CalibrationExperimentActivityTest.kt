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

import androidx.compose.ui.test.assertIsSelected
import androidx.compose.ui.test.hasScrollAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollToNode
import androidx.lifecycle.Lifecycle
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

/**
 * Tests of the wiring of [CalibrationExperimentActivity].
 */
@RunWith(RobolectricTestRunner::class)
@Config(qualifiers = "w360dp-h1200dp-xxhdpi")
class CalibrationExperimentActivityTest {

    @get:Rule
    val composeRule = createAndroidComposeRule<CalibrationExperimentActivity>()

    @Test
    fun attitudeFilterSelection_reachesTheScreen_andPausingStopsCleanly() {
        composeRule.onNode(hasScrollAction()).performScrollToNode(hasText("Kalman"))
        composeRule.onNodeWithText("Kalman").performClick()

        composeRule.onNodeWithText("Kalman").assertIsSelected()
        composeRule.activityRule.scenario.moveToState(Lifecycle.State.STARTED)
    }
}
