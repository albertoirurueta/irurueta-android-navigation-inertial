/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.collectors.measurements

/**
 * Defines coordinate system used in device sensors and measurements.
 *
 * Android reports sensor values in a device frame whose axes match an East-North-Up world frame
 * when the device lies flat with its top pointing north, while the navigation algorithms of the
 * library work in North-East-Down. Both conventions describe the same physical quantity; one is
 * obtained from the other by swapping x and y and negating z.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
enum class SensorCoordinateSystem {
    /**
     * East-North-Up coordinate system, used by Android. For a value in the device frame: x points
     * to the right of the screen, y to its top and z out of the screen.
     */
    ENU,

    /**
     * North-East-Down coordinate system, used by the navigation algorithms. For a value in the
     * device (body) frame: x points to the top of the screen, y to its right and z into the
     * screen.
     */
    NED
}