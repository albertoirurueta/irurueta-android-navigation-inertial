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
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.unit.LayoutDirection
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.ParameterizedRobolectricTestRunner
import org.robolectric.annotation.GraphicsMode

/**
 * Screenshots of [FusedLocationScreen] for every state x direction x theme x size, written to
 * `.ui-screenshots/screen/FusedLocationScreen/<state>--<direction>--<theme>--<size>.png`.
 *
 * States: `no-plan` (only with the `minimal` size), `default` (plan and positions, short trail),
 * `no-signal` (running, no range) and `long-trail`. Sizes: one, four and forty access points.
 */
@RunWith(ParameterizedRobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class FusedLocationScreenshotTest(
    private val stateName: String,
    private val sizeName: String,
    private val state: FusedLocationScreenState,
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
                    FusedLocationScreen(state, FusedLocationScreenActions())
                }
            }
        }

        composeRule.onNodeWithContentDescription("Fused location status").assertExists()
        val file = UiScreenshots.capture(
            composeRule.activity.window.decorView, "screen", "FusedLocationScreen", stateName,
            if (rtl) "rtl" else "ltr", if (dark) "dark" else "light", sizeName
        )

        assertTrue(file.exists() && file.length() > 0)
    }

    companion object {
        private const val SHORT_TRAIL = 40
        private const val LONG_TRAIL = 600

        /**
         * Test parameters: every state x size x direction x theme.
         *
         * @return parameter rows.
         */
        @JvmStatic
        @ParameterizedRobolectricTestRunner.Parameters(name = "{0}-{1}-rtl={3}-dark={4}")
        fun parameters(): List<Array<Any>> {
            val rows = ArrayList<Array<Any>>()
            for (rtl in listOf(false, true)) {
                for (dark in listOf(false, true)) {
                    rows.add(
                        arrayOf(
                            "no-plan", "minimal",
                            FusedLocationFixtures.screen(null, FusedLocationUiState()), rtl, dark
                        )
                    )
                    for ((size, count) in FusedLocationFixtures.SIZES) {
                        val plan = FusedLocationFixtures.plan(count)
                        val states = linkedMapOf(
                            "default" to FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), SHORT_TRAIL),
                            "no-signal" to FusedLocationFixtures.screen(plan, FusedLocationFixtures.noSignal()),
                            "long-trail" to FusedLocationFixtures.screen(plan, FusedLocationFixtures.running(), LONG_TRAIL)
                        )
                        for ((name, state) in states) {
                            rows.add(arrayOf(name, size, state, rtl, dark))
                        }
                    }
                }
            }
            return rows
        }
    }
}
