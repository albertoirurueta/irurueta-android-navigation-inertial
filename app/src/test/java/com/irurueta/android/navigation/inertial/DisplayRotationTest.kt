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

import android.view.Surface
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf

/**
 * Tests of [DisplayRotation]: the conversion of the surface rotation constants and the rotation
 * read for a screen whose context reports no display.
 */
@RunWith(RobolectricTestRunner::class)
class DisplayRotationTest {

    @Test
    fun surfaceRotationToRadians_convertsTheFourRotations() {
        assertEquals(0.0, DisplayRotation.surfaceRotationToRadians(Surface.ROTATION_0), 0.0)
        assertEquals(
            Math.PI / 2.0, DisplayRotation.surfaceRotationToRadians(Surface.ROTATION_90), 0.0
        )
        assertEquals(Math.PI, DisplayRotation.surfaceRotationToRadians(Surface.ROTATION_180), 0.0)
        assertEquals(
            3.0 * Math.PI / 2.0, DisplayRotation.surfaceRotationToRadians(Surface.ROTATION_270), 0.0
        )
    }

    @Test
    fun surfaceRotationToRadians_withUnknownValue_isZero() {
        assertEquals(0.0, DisplayRotation.surfaceRotationToRadians(-1), 0.0)
    }

    @Test
    fun radians_inNaturalOrientation_isZero() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()

        assertEquals(0.0, DisplayRotation.radians(activity), 0.0)
    }

    @Suppress("DEPRECATION")
    @Test
    fun radians_withRotatedDisplay_isThatRotation() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        shadowOf(activity.windowManager.defaultDisplay).setRotation(Surface.ROTATION_90)

        assertEquals(Math.PI / 2.0, DisplayRotation.radians(activity), 0.0)
    }
}
