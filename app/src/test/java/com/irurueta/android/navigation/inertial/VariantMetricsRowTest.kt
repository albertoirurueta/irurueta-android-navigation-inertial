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
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.unit.LayoutDirection
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour and accessibility tests of [VariantMetricsRow]. Screenshots of every state x size x
 * direction x theme are produced by [VariantMetricsRowScreenshotTest].
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class VariantMetricsRowTest {

    @get:Rule
    val composeRule = createComposeRule()

    private var current by mutableStateOf<VariantMetricsState?>(null)
    private var contentSet = false

    @Test
    fun default_showsNameAndBothMetrics() {
        show(ExperimentFixtures.row("default", "typical"))

        composeRule.onNodeWithText("Uncalibrated sensors with Android bias").assertIsDisplayed()
        composeRule.onNodeWithText("Attitude drift: 0.351 º").assertIsDisplayed()
        composeRule.onNodeWithText("Position error: 0.043 m").assertIsDisplayed()
    }

    @Test
    fun running_showsRunningAndPartialMetrics() {
        show(ExperimentFixtures.row("running", "minimal"))

        composeRule.onNodeWithText("Running").assertIsDisplayed()
        composeRule.onNodeWithText("Attitude drift: 0.120 º").assertIsDisplayed()
    }

    @Test
    fun running_withoutMetrics_showsOnlyRunning() {
        show(VariantMetricsState("v", "Android", VariantStatus.RUNNING))

        composeRule.onNodeWithText("Running").assertIsDisplayed()
    }

    @Test
    fun empty_showsNoDataYet() {
        show(ExperimentFixtures.row("empty", "minimal"))

        composeRule.onNodeWithText("No data yet").assertIsDisplayed()
    }

    @Test
    fun error_showsTheReason() {
        show(ExperimentFixtures.row("error", "minimal"))

        composeRule.onNodeWithText("Error: no sensor").assertIsDisplayed()
    }

    @Test
    fun rotation_showsRotationAndPositionErrors_withoutDrift() {
        show(ExperimentFixtures.row("rotation", "minimal"))

        composeRule.onNodeWithContentDescription(
            "Android. Position error: 0.031 m. Rotation error: 1.234 º"
        ).assertIsDisplayed()
    }

    @Test
    fun rowIsOneAccessibilityNodeWithNameAndContent() {
        show(ExperimentFixtures.row("default", "minimal"))

        composeRule.onNodeWithContentDescription(
            "Android. Attitude drift: 0.351 º. Position error: 0.043 m"
        ).assertIsDisplayed()
    }

    @Test
    fun accessibility_report() {
        for (state in ExperimentFixtures.ROW_STATES) for (size in ExperimentFixtures.SIZES) {
            show(ExperimentFixtures.row(state, size))
            val density = RuntimeEnvironment.getApplication().resources.displayMetrics.density
            val report = UiAccessibility.check(
                composeRule.onRoot().fetchSemanticsNode(), density, "VariantMetricsRow|$state-$size"
            )
            // the row is not interactive
            assertEquals(0, report.violations)
        }
    }

    private fun show(state: VariantMetricsState) {
        current = state
        if (!contentSet) {
            contentSet = true
            composeRule.setContent {
                val row = current ?: return@setContent
                CompositionLocalProvider(LocalLayoutDirection provides LayoutDirection.Ltr) {
                    MaterialTheme(colorScheme = lightColorScheme()) {
                        VariantMetricsRow(row)
                    }
                }
            }
        }
        composeRule.waitForIdle()
    }
}
