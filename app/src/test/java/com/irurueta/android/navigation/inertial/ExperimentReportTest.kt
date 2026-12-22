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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of the text and JSON formats of [ExperimentReport].
 */
class ExperimentReportTest {

    private val device = DeviceInfo("Pixel \"X\"", "15 (API 35)", 0L, 31.5)

    private val variants = listOf(
        VariantMetricsState(
            "ANDROID_CALIBRATED", "Android calibrated", VariantStatus.DEFAULT, 0.25, 0.0125
        ),
        VariantMetricsState(
            "LIBRARY_CALIBRATION", "Library", VariantStatus.ERROR, error = "no\nresult"
        )
    )

    @Test
    fun toText_containsDeviceAndVariants() {
        val text = ExperimentReport(device, ExperimentProtocol.REST_POSE, variants, 0L).toText()

        assertTrue(text.contains("Device: Pixel \"X\""))
        assertTrue(text.contains("Android: 15 (API 35)"))
        assertTrue(text.contains("Timestamp: 1970-01-01T00:00:00Z"))
        assertTrue(text.contains("Battery temperature: 31.5000 C"))
        assertTrue(text.contains("Protocol: REST_POSE (60.0000 s)"))
        assertTrue(text.contains("- Android calibrated [DEFAULT], attitude drift 0.2500 deg, position error 0.0125 m"))
        assertTrue(text.contains("- Library [ERROR], error: no\nresult"))
    }

    @Test
    fun toText_withUnknownTemperatureAndNoCalibration_saysSo() {
        val text = ExperimentReport(
            device.copy(batteryTemperatureCelsius = null), ExperimentProtocol.MOVE, emptyList()
        ).toText()

        assertTrue(text.contains("Battery temperature: unknown"))
        assertTrue(text.contains("Library calibration: none"))
    }

    @Test
    fun toText_andToJson_containTheFilterAndTheRotationError() {
        val report = ExperimentReport(
            device,
            ExperimentProtocol.HALF_TURN,
            listOf(
                VariantMetricsState(
                    "ANDROID_CALIBRATED", "Android calibrated", VariantStatus.DEFAULT,
                    positionErrorMeters = 0.5, rotationErrorDegrees = 2.5
                )
            ),
            attitudeFilter = ExperimentAttitudeFilter.KALMAN
        )

        val text = report.toText()
        val json = report.toJson()

        assertTrue(text.contains("Protocol: HALF_TURN (60.0000 s)"))
        assertTrue(text.contains("Attitude filter: KALMAN"))
        assertTrue(
            text.contains("- Android calibrated [DEFAULT], position error 0.5000 m, rotation error 2.5000 deg")
        )
        assertTrue(json.contains("\"attitudeFilter\": \"KALMAN\""))
        assertTrue(json.contains("\"rotationErrorDegrees\": 2.5, \"error\": null"))
    }

    @Test
    fun toText_andToJson_defaultToTheComplementaryFilter_withoutRotationError() {
        val report = ExperimentReport(device, ExperimentProtocol.REST_POSE, variants)

        assertTrue(report.toText().contains("Attitude filter: COMPLEMENTARY"))
        assertTrue(!report.toText().contains("rotation error"))
        assertTrue(report.toJson().contains("\"attitudeFilter\": \"COMPLEMENTARY\""))
        assertTrue(report.toJson().contains("\"rotationErrorDegrees\": null"))
    }

    @Test
    fun toJson_escapesAndNullsMissingValues() {
        val json = ExperimentReport(device, ExperimentProtocol.REST_POSE, variants, null).toJson()

        assertTrue(json.contains("\"model\": \"Pixel \\\"X\\\"\""))
        assertTrue(json.contains("\"batteryTemperatureCelsius\": 31.5"))
        assertTrue(json.contains("\"calibrationTimestamp\": null"))
        assertTrue(
            json.contains(
                "\"attitudeDriftDegrees\": 0.25, \"positionErrorMeters\": 0.0125, " +
                        "\"rotationErrorDegrees\": null, \"error\": null"
            )
        )
        assertTrue(json.contains("\"error\": \"no\\nresult\""))
        assertTrue(json.contains("\"attitudeDriftDegrees\": null, \"positionErrorMeters\": null"))
    }

    @Test
    fun toJson_withNoVariants_hasEmptyArray() {
        val json = ExperimentReport(
            device.copy(batteryTemperatureCelsius = null), ExperimentProtocol.MOVE, emptyList()
        ).toJson()

        assertTrue(json.contains("\"variants\": []"))
        assertTrue(json.contains("\"batteryTemperatureCelsius\": null"))
        assertEquals('}', json.trim().last())
    }

    @Test
    fun toJson_escapesControlCharacters() {
        val json = ExperimentReport(
            device.copy(model = "a\u0001b\tc\rd\\e"), ExperimentProtocol.MOVE, emptyList()
        ).toJson()

        assertTrue(json.contains("a\\u0001b\\tc\\rd\\\\e"))
    }
}
