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
package com.irurueta.android.navigation.inertial.calibration

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import com.irurueta.android.navigation.inertial.calibration.intervals.AccelerometerIntervalDetector
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerAndGyroscopeMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerGyroscopeAndMagnetometerMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.CalibrationMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.GyroscopeMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.MagnetometerMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.collectors.AccelerometerSensorCollector
import com.irurueta.android.navigation.inertial.collectors.MagnetometerSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.callPrivateFuncWithResult
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeNonLinearCalibrator
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasEasyGyroscopeCalibrator
import com.irurueta.units.MagneticFluxDensityConverter
import io.mockk.every
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Verifies that calibrators seed their initial bias (or hard iron) from the bias reported by
 * Android with the first uncalibrated measurement, that values set explicitly take precedence
 * and survive `start()`, and that the gyroscope calibrator uses the accelerometer bias.
 */
@RunWith(RobolectricTestRunner::class)
class CalibratorInitialBiasTest {

    private val context = mockk<Context>()
    private val sensorManager = mockk<SensorManager>()
    private val sensors = mutableMapOf<Int, Sensor>()

    @Before
    fun setUp() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(any()) }.answers {
            sensors.getOrPut(firstArg<Int>()) {
                mockk<Sensor>(relaxed = true).also { sensor ->
                    every { sensor.type }.returns(firstArg<Int>())
                }
            }
        }
        every {
            sensorManager.registerListener(
                any<SensorEventListener>(),
                any<Sensor>(),
                any<Int>(),
                any<Handler>()
            )
        }.returns(true)
        every { sensorManager.unregisterListener(any<SensorEventListener>(), any<Sensor>()) }
            .returns(Unit)
        every { sensorManager.unregisterListener(any<SensorEventListener>()) }.returns(Unit)
    }

    @Test
    fun accelerometerCalibrator_whenFirstMeasurementReceived_seedsReportedBias() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        assertNull(calibrator.accelerometerInitialBiasX)
        assertNull(calibrator.accelerometerInitialBiasAsTriad)

        processAccelerometer(calibrator, uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))

        assertAccelerometerBias(calibrator.accelerometerBias(), 0.2f, 0.1f, -0.3f)
        val triad = calibrator.accelerometerInitialBiasAsTriad
        requireNotNull(triad)
        assertEquals(0.2f.toDouble(), triad.valueX, 0.0)

        // seed is taken once
        processAccelerometer(calibrator, uncalibratedAccelerometer(0.7f, 0.8f, 0.9f))
        assertAccelerometerBias(calibrator.accelerometerBias(), 0.2f, 0.1f, -0.3f)
    }

    @Test
    fun accelerometerCalibrator_whenCalibratedSensorType_seedsZero() {
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER
        )

        processAccelerometer(
            calibrator,
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 9.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER
            )
        )

        assertAccelerometerBias(calibrator.accelerometerBias(), 0.0f, 0.0f, 0.0f)
    }

    @Test
    fun accelerometerCalibrator_whenExplicitValueSet_survivesStartAndTakesPrecedence() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        calibrator.accelerometerInitialBiasX = 5.0

        calibrator.start()
        assertEquals(5.0, calibrator.accelerometerInitialBiasX!!, 0.0)
        assertNull(calibrator.accelerometerInitialBiasY)

        processAccelerometer(calibrator, uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))
        assertEquals(5.0, calibrator.accelerometerInitialBiasX!!, 0.0)
        assertEquals(0.1f.toDouble(), calibrator.accelerometerInitialBiasY!!, 0.0)
        assertEquals(-0.3f.toDouble(), calibrator.accelerometerInitialBiasZ!!, 0.0)
        calibrator.stop()

        // seeded values are discarded by a new run, explicit ones are kept
        calibrator.start()
        assertEquals(5.0, calibrator.accelerometerInitialBiasX!!, 0.0)
        assertNull(calibrator.accelerometerInitialBiasY)
        assertNull(calibrator.accelerometerInitialBiasZ)
        calibrator.stop()
    }

    @Test
    fun accelerometerCalibrator_whenRunning_explicitValueCannotBeSet() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        calibrator.start()

        assertThrows(IllegalStateException::class.java) {
            calibrator.accelerometerInitialBiasX = 1.0
        }
        calibrator.stop()
    }

    @Test
    fun gyroscopeCalibrator_whenFirstMeasurementsReceived_seedsAccelerometerAndGyroscopeBias() {
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        assertEquals(0.0, calibrator.accelerometerInitialBiasX, 0.0)
        assertNull(calibrator.gyroscopeInitialBiasX)

        val processor = processorOf<GyroscopeMeasurementGeneratorProcessor>(calibrator)
        processor.processAccelerometerMeasurement(uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))
        processor.processGyroscopeMeasurement(uncalibratedGyroscope(0.01f, 0.02f, 0.03f))

        assertEquals(0.2f.toDouble(), calibrator.accelerometerInitialBiasX, 0.0)
        assertEquals(0.1f.toDouble(), calibrator.accelerometerInitialBiasY, 0.0)
        assertEquals(-0.3f.toDouble(), calibrator.accelerometerInitialBiasZ, 0.0)
        assertEquals(0.02f.toDouble(), calibrator.gyroscopeInitialBiasX!!, 0.0)
        assertEquals(0.01f.toDouble(), calibrator.gyroscopeInitialBiasY!!, 0.0)
        assertEquals(-0.03f.toDouble(), calibrator.gyroscopeInitialBiasZ!!, 0.0)
    }

    @Test
    fun gyroscopeCalibrator_whenCalibratedSensorTypes_seedsZero() {
        val calibrator = StaticIntervalGyroscopeCalibrator(
            context,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER,
            gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE
        )

        val processor = processorOf<GyroscopeMeasurementGeneratorProcessor>(calibrator)
        processor.processAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 9.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER
            )
        )
        processor.processGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                0.1f, 0.2f, 0.3f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE
            )
        )

        assertEquals(0.0, calibrator.accelerometerInitialBiasX, 0.0)
        assertEquals(0.0, calibrator.accelerometerInitialBiasY, 0.0)
        assertEquals(0.0, calibrator.accelerometerInitialBiasZ, 0.0)
        assertEquals(0.0, calibrator.gyroscopeInitialBiasX!!, 0.0)
        assertEquals(0.0, calibrator.gyroscopeInitialBiasY!!, 0.0)
        assertEquals(0.0, calibrator.gyroscopeInitialBiasZ!!, 0.0)
    }

    @Test
    fun gyroscopeCalibrator_whenExplicitValuesSet_surviveStartAndTakePrecedence() {
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        calibrator.accelerometerInitialBiasY = 4.0
        calibrator.gyroscopeInitialBiasZ = 3.0

        calibrator.start()
        assertEquals(4.0, calibrator.accelerometerInitialBiasY, 0.0)
        assertEquals(3.0, calibrator.gyroscopeInitialBiasZ!!, 0.0)

        val processor = processorOf<GyroscopeMeasurementGeneratorProcessor>(calibrator)
        processor.processAccelerometerMeasurement(uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))
        processor.processGyroscopeMeasurement(uncalibratedGyroscope(0.01f, 0.02f, 0.03f))

        // explicit values win, the rest is seeded
        assertEquals(0.2f.toDouble(), calibrator.accelerometerInitialBiasX, 0.0)
        assertEquals(4.0, calibrator.accelerometerInitialBiasY, 0.0)
        assertEquals(-0.3f.toDouble(), calibrator.accelerometerInitialBiasZ, 0.0)
        assertEquals(0.02f.toDouble(), calibrator.gyroscopeInitialBiasX!!, 0.0)
        assertEquals(3.0, calibrator.gyroscopeInitialBiasZ!!, 0.0)
        calibrator.stop()

        calibrator.start()
        assertEquals(0.0, calibrator.accelerometerInitialBiasX, 0.0)
        assertEquals(4.0, calibrator.accelerometerInitialBiasY, 0.0)
        assertNull(calibrator.gyroscopeInitialBiasX)
        assertEquals(3.0, calibrator.gyroscopeInitialBiasZ!!, 0.0)
        calibrator.stop()
    }

    @Test
    fun gyroscopeCalibrator_whenInternalCalibratorBuilt_usesSeededAccelerometerBias() {
        val calibrator = StaticIntervalGyroscopeCalibrator(
            context,
            isGyroscopeGroundTruthInitialBias = true
        )
        calibrator.gyroscopeInitialBiasX = 0.0
        calibrator.gyroscopeInitialBiasY = 0.0
        calibrator.gyroscopeInitialBiasZ = 0.0
        addGyroscopeMeasurements(calibrator)
        assertNull(calibrator.estimatedAccelerometerBiasX)

        val processor = processorOf<GyroscopeMeasurementGeneratorProcessor>(calibrator)
        processor.processAccelerometerMeasurement(uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))

        val internalCalibrator: GyroscopeNonLinearCalibrator? =
            calibrator.callPrivateFuncWithResult("buildGyroscopeInternalCalibrator")
        requireNotNull(internalCalibrator)
        val known = internalCalibrator as KnownBiasEasyGyroscopeCalibrator

        // accelerometer bias reported by Android is the one passed to the internal calibrator
        assertEquals(0.2f.toDouble(), known.accelerometerBiasX, 0.0)
        assertEquals(0.1f.toDouble(), known.accelerometerBiasY, 0.0)
        assertEquals(-0.3f.toDouble(), known.accelerometerBiasZ, 0.0)
        assertEquals(0.2f.toDouble(), calibrator.estimatedAccelerometerBiasX!!, 0.0)
        assertEquals(0.1f.toDouble(), calibrator.estimatedAccelerometerBiasY!!, 0.0)
        assertEquals(-0.3f.toDouble(), calibrator.estimatedAccelerometerBiasZ!!, 0.0)
        val triad = calibrator.estimatedAccelerometerBiasAsTriad
        requireNotNull(triad)
        assertEquals(0.2f.toDouble(), triad.valueX, 0.0)
    }

    @Test
    fun gyroscopeCalibrator_whenAccelerometerBiasChanges_internalCalibratorFollows() {
        val calibrator = StaticIntervalGyroscopeCalibrator(
            context,
            isGyroscopeGroundTruthInitialBias = true
        )
        calibrator.gyroscopeInitialBiasX = 0.0
        calibrator.gyroscopeInitialBiasY = 0.0
        calibrator.gyroscopeInitialBiasZ = 0.0
        addGyroscopeMeasurements(calibrator)

        calibrator.accelerometerInitialBiasX = 1.0
        calibrator.accelerometerInitialBiasY = 2.0
        calibrator.accelerometerInitialBiasZ = 3.0
        val first = buildKnownBias(calibrator)
        val firstX = first.accelerometerBiasX
        assertEquals(1.0, firstX, 0.0)
        assertEquals(2.0, first.accelerometerBiasY, 0.0)
        assertEquals(3.0, first.accelerometerBiasZ, 0.0)

        calibrator.accelerometerInitialBiasX = 4.0
        val second = buildKnownBias(calibrator)
        assertNotEquals(firstX, second.accelerometerBiasX, 0.0)
        assertEquals(4.0, second.accelerometerBiasX, 0.0)
        assertEquals(4.0, calibrator.estimatedAccelerometerBiasX!!, 0.0)
    }

    @Test
    fun gyroscopeCalibrator_whenStarted_clearsPreviousEstimatedAccelerometerBias() {
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        addGyroscopeMeasurements(calibrator)
        calibrator.accelerometerInitialBiasX = 1.0
        val internalCalibrator: GyroscopeNonLinearCalibrator? =
            calibrator.callPrivateFuncWithResult("buildGyroscopeInternalCalibrator")
        requireNotNull(internalCalibrator)
        assertEquals(1.0, calibrator.estimatedAccelerometerBiasX!!, 0.0)

        calibrator.start()

        assertNull(calibrator.estimatedAccelerometerBiasX)
        assertNull(calibrator.estimatedAccelerometerBiasAsTriad)
        calibrator.stop()
    }

    @Test
    fun magnetometerCalibrator_whenFirstMeasurementReceived_seedsReportedHardIron() {
        val calibrator = StaticIntervalMagnetometerCalibrator(context)
        assertNull(calibrator.magnetometerInitialHardIronX)

        val processor = processorOf<MagnetometerMeasurementGeneratorProcessor>(calibrator)
        processor.processMagnetometerMeasurement(uncalibratedMagnetometer(1.0f, 2.0f, 3.0f))

        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            calibrator.magnetometerInitialHardIronX!!,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(1.0),
            calibrator.magnetometerInitialHardIronY!!,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(-3.0),
            calibrator.magnetometerInitialHardIronZ!!,
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun magnetometerCalibrator_whenCalibratedSensorType_seedsZero() {
        val calibrator = StaticIntervalMagnetometerCalibrator(
            context,
            magnetometerSensorType = MagnetometerSensorType.MAGNETOMETER
        )

        val processor = processorOf<MagnetometerMeasurementGeneratorProcessor>(calibrator)
        processor.processMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER
            )
        )

        assertEquals(0.0, calibrator.magnetometerInitialHardIronX!!, 0.0)
        assertEquals(0.0, calibrator.magnetometerInitialHardIronY!!, 0.0)
        assertEquals(0.0, calibrator.magnetometerInitialHardIronZ!!, 0.0)
    }

    @Test
    fun magnetometerCalibrator_whenExplicitValueSet_survivesStartAndTakesPrecedence() {
        val calibrator = StaticIntervalMagnetometerCalibrator(context)
        calibrator.magnetometerInitialHardIronZ = 1e-5

        calibrator.start()
        assertEquals(1e-5, calibrator.magnetometerInitialHardIronZ!!, 0.0)

        val processor = processorOf<MagnetometerMeasurementGeneratorProcessor>(calibrator)
        processor.processMagnetometerMeasurement(uncalibratedMagnetometer(1.0f, 2.0f, 3.0f))
        assertEquals(1e-5, calibrator.magnetometerInitialHardIronZ!!, 0.0)
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            calibrator.magnetometerInitialHardIronX!!,
            ABSOLUTE_ERROR
        )
        calibrator.stop()

        calibrator.start()
        assertNull(calibrator.magnetometerInitialHardIronX)
        assertEquals(1e-5, calibrator.magnetometerInitialHardIronZ!!, 0.0)
        calibrator.stop()
    }

    @Test
    fun accelerometerAndGyroscopeCalibrator_seedsAndKeepsExplicitValues() {
        val calibrator = StaticIntervalAccelerometerAndGyroscopeCalibrator(context)
        calibrator.gyroscopeInitialBiasX = 7.0

        calibrator.start()
        val processor =
            processorOf<AccelerometerAndGyroscopeMeasurementGeneratorProcessor>(calibrator)
        processor.processAccelerometerMeasurement(uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))
        processor.processGyroscopeMeasurement(uncalibratedGyroscope(0.01f, 0.02f, 0.03f))

        assertAccelerometerBias(calibrator.accelerometerBias(), 0.2f, 0.1f, -0.3f)
        assertEquals(7.0, calibrator.gyroscopeInitialBiasX!!, 0.0)
        assertEquals(0.01f.toDouble(), calibrator.gyroscopeInitialBiasY!!, 0.0)
        assertEquals(-0.03f.toDouble(), calibrator.gyroscopeInitialBiasZ!!, 0.0)
        calibrator.stop()

        calibrator.start()
        assertNull(calibrator.accelerometerInitialBiasX)
        assertNull(calibrator.gyroscopeInitialBiasY)
        assertEquals(7.0, calibrator.gyroscopeInitialBiasX!!, 0.0)
        calibrator.stop()
    }

    @Test
    fun accelerometerGyroscopeAndMagnetometerCalibrator_seedsAndKeepsExplicitValues() {
        val calibrator = StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context)
        calibrator.magnetometerInitialHardIronY = 2e-5

        calibrator.start()
        val processor =
            processorOf<AccelerometerGyroscopeAndMagnetometerMeasurementGeneratorProcessor>(
                calibrator
            )
        processor.processAccelerometerMeasurement(uncalibratedAccelerometer(0.1f, 0.2f, 0.3f))
        processor.processGyroscopeMeasurement(uncalibratedGyroscope(0.01f, 0.02f, 0.03f))
        processor.processMagnetometerMeasurement(uncalibratedMagnetometer(1.0f, 2.0f, 3.0f))

        assertEquals(0.2f.toDouble(), calibrator.accelerometerInitialBiasX!!, 0.0)
        assertEquals(0.01f.toDouble(), calibrator.gyroscopeInitialBiasY!!, 0.0)
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            calibrator.magnetometerInitialHardIronX!!,
            ABSOLUTE_ERROR
        )
        assertEquals(2e-5, calibrator.magnetometerInitialHardIronY!!, 0.0)
        calibrator.stop()

        calibrator.start()
        assertNull(calibrator.accelerometerInitialBiasX)
        assertNull(calibrator.gyroscopeInitialBiasY)
        assertNull(calibrator.magnetometerInitialHardIronX)
        assertEquals(2e-5, calibrator.magnetometerInitialHardIronY!!, 0.0)
        calibrator.stop()
    }

    @Test
    fun singleSensorAccelerometerCalibrator_whenFirstMeasurementReceived_seedsReportedBias() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(context)
        assertEquals(0.0, calibrator.initialBiasX, 0.0)

        processDetectorMeasurement<AccelerometerSensorMeasurement, AccelerometerSensorCollector>(
            calibrator, uncalibratedAccelerometer(0.1f, 0.2f, 0.3f)
        )

        assertEquals(0.2f.toDouble(), calibrator.initialBiasX, 0.0)
        assertEquals(0.1f.toDouble(), calibrator.initialBiasY, 0.0)
        assertEquals(-0.3f.toDouble(), calibrator.initialBiasZ, 0.0)
        val triad = calibrator.initialBiasAsTriad
        assertEquals(0.2f.toDouble(), triad.valueX, 0.0)
    }

    @Test
    fun singleSensorAccelerometerCalibrator_whenCalibratedSensorType_seedsZero() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            sensorType = AccelerometerSensorType.ACCELEROMETER
        )

        processDetectorMeasurement<AccelerometerSensorMeasurement, AccelerometerSensorCollector>(
            calibrator,
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 9.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER
            )
        )

        assertEquals(0.0, calibrator.initialBiasX, 0.0)
        assertEquals(0.0, calibrator.initialBiasY, 0.0)
        assertEquals(0.0, calibrator.initialBiasZ, 0.0)
    }

    @Test
    fun singleSensorAccelerometerCalibrator_whenExplicitValueSet_survivesStart() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(context)
        calibrator.initialBiasX = 5.0

        calibrator.start()
        processDetectorMeasurement<AccelerometerSensorMeasurement, AccelerometerSensorCollector>(
            calibrator, uncalibratedAccelerometer(0.1f, 0.2f, 0.3f)
        )

        assertEquals(5.0, calibrator.initialBiasX, 0.0)
        assertEquals(0.1f.toDouble(), calibrator.initialBiasY, 0.0)
        calibrator.stop()

        calibrator.start()
        assertEquals(5.0, calibrator.initialBiasX, 0.0)
        assertEquals(0.0, calibrator.initialBiasY, 0.0)
        calibrator.stop()
    }

    @Test
    fun singleSensorMagnetometerCalibrator_whenFirstMeasurementReceived_seedsReportedHardIron() {
        val calibrator = SingleSensorStaticIntervalMagnetometerCalibrator(context)
        assertEquals(0.0, calibrator.initialHardIronX, 0.0)

        processDetectorMeasurement<MagnetometerSensorMeasurement, MagnetometerSensorCollector>(
            calibrator, uncalibratedMagnetometer(1.0f, 2.0f, 3.0f)
        )

        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            calibrator.initialHardIronX,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(1.0),
            calibrator.initialHardIronY,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(-3.0),
            calibrator.initialHardIronZ,
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun singleSensorMagnetometerCalibrator_whenCalibratedSensorType_seedsZero() {
        val calibrator = SingleSensorStaticIntervalMagnetometerCalibrator(
            context,
            sensorType = MagnetometerSensorType.MAGNETOMETER
        )

        processDetectorMeasurement<MagnetometerSensorMeasurement, MagnetometerSensorCollector>(
            calibrator,
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER
            )
        )

        assertEquals(0.0, calibrator.initialHardIronX, 0.0)
        assertEquals(0.0, calibrator.initialHardIronY, 0.0)
        assertEquals(0.0, calibrator.initialHardIronZ, 0.0)
    }

    @Test
    fun singleSensorMagnetometerCalibrator_whenExplicitValueSet_survivesStart() {
        val calibrator = SingleSensorStaticIntervalMagnetometerCalibrator(context)
        calibrator.initialHardIronZ = 1e-5

        calibrator.start()
        processDetectorMeasurement<MagnetometerSensorMeasurement, MagnetometerSensorCollector>(
            calibrator, uncalibratedMagnetometer(1.0f, 2.0f, 3.0f)
        )

        assertEquals(1e-5, calibrator.initialHardIronZ, 0.0)
        calibrator.stop()

        calibrator.start()
        assertEquals(1e-5, calibrator.initialHardIronZ, 0.0)
        assertEquals(0.0, calibrator.initialHardIronX, 0.0)
        calibrator.stop()
    }

    @Test
    fun singleSensorCalibrators_whenStarted_attachSameSeederToDetector() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(context)
        val seeder: InitialBiasSeeder? = calibrator.getPrivateProperty("initialBiasSeeder")
        val detector: AccelerometerIntervalDetector? =
            calibrator.getPrivateProperty("intervalDetector")
        requireNotNull(detector)

        assertSame(seeder, detector.initialBiasSeeder)
        assertTrue(seeder != null)
    }

    private fun addGyroscopeMeasurements(calibrator: StaticIntervalGyroscopeCalibrator) {
        val measurement = BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>()
        (1..16).forEach { _ ->
            calibrator.gyroscopeMeasurements.add(measurement)
        }
    }

    private fun buildKnownBias(
        calibrator: StaticIntervalGyroscopeCalibrator
    ): KnownBiasEasyGyroscopeCalibrator {
        val internalCalibrator: GyroscopeNonLinearCalibrator? =
            calibrator.callPrivateFuncWithResult("buildGyroscopeInternalCalibrator")
        requireNotNull(internalCalibrator)
        return internalCalibrator as KnownBiasEasyGyroscopeCalibrator
    }

    private fun uncalibratedAccelerometer(
        bx: Float,
        by: Float,
        bz: Float
    ): AccelerometerSensorMeasurement {
        return AccelerometerSensorMeasurement(
            1.0f, 2.0f, 9.0f, bx, by, bz, TIMESTAMP, SensorAccuracy.HIGH,
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
        )
    }

    private fun uncalibratedGyroscope(
        bx: Float,
        by: Float,
        bz: Float
    ): GyroscopeSensorMeasurement {
        return GyroscopeSensorMeasurement(
            0.1f, 0.2f, 0.3f, bx, by, bz, TIMESTAMP, SensorAccuracy.HIGH,
            GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
        )
    }

    private fun uncalibratedMagnetometer(
        hardIronX: Float,
        hardIronY: Float,
        hardIronZ: Float
    ): MagnetometerSensorMeasurement {
        return MagnetometerSensorMeasurement(
            20.0f, 30.0f, 40.0f, hardIronX, hardIronY, hardIronZ, TIMESTAMP, SensorAccuracy.HIGH,
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        )
    }

    private fun assertAccelerometerBias(
        bias: Triple<Double?, Double?, Double?>,
        expectedX: Float,
        expectedY: Float,
        expectedZ: Float
    ) {
        assertEquals(expectedX.toDouble(), bias.first!!, 0.0)
        assertEquals(expectedY.toDouble(), bias.second!!, 0.0)
        assertEquals(expectedZ.toDouble(), bias.third!!, 0.0)
    }

    private fun StaticIntervalAccelerometerCalibrator.accelerometerBias() = Triple(
        accelerometerInitialBiasX,
        accelerometerInitialBiasY,
        accelerometerInitialBiasZ
    )

    private fun StaticIntervalAccelerometerAndGyroscopeCalibrator.accelerometerBias() = Triple(
        accelerometerInitialBiasX,
        accelerometerInitialBiasY,
        accelerometerInitialBiasZ
    )

    private fun processAccelerometer(
        calibrator: StaticIntervalAccelerometerCalibrator,
        measurement: AccelerometerSensorMeasurement
    ) {
        processorOf<CalibrationMeasurementGeneratorProcessor<*>>(calibrator)
            .processAccelerometerMeasurement(measurement)
    }

    @Suppress("UNCHECKED_CAST")
    private fun <P> processorOf(calibrator: Any): P {
        val generator = fieldOf(calibrator, "generator")
        return fieldOf(generator, "processor") as P
    }

    @Suppress("UNCHECKED_CAST")
    private fun <M : SensorMeasurement<M>, C : SensorCollector<M, C>> processDetectorMeasurement(
        calibrator: Any,
        measurement: M
    ) {
        val detector = fieldOf(calibrator, "intervalDetector")
        val listener = fieldOf(detector, "measurementListener")
                as SensorCollector.OnMeasurementListener<M, C>
        val collector = fieldOf(detector, "collector") as C
        listener.onMeasurement(collector, measurement)
    }

    private fun fieldOf(target: Any, name: String): Any {
        var type: Class<*>? = target.javaClass
        while (type != null) {
            try {
                val field = type.getDeclaredField(name)
                field.isAccessible = true
                return requireNotNull(field.get(target))
            } catch (_: NoSuchFieldException) {
                type = type.superclass
            }
        }
        throw NoSuchFieldException(name)
    }

    private companion object {
        const val TIMESTAMP = 1_000_000L

        const val ABSOLUTE_ERROR = 1e-15

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
