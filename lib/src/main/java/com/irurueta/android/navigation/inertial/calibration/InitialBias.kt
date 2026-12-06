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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType

/**
 * Initial accelerometer bias of a calibrator: the starting point of its solve, or the known
 * bias when it is taken as ground truth.
 *
 * Android defines an uncalibrated measurement as `calibrated + bias`, and calibrators work on
 * the raw uncalibrated values, so the bias reported by Android is the natural initial guess.
 * Calibrators seed it from the first measurement and let the caller override it.
 *
 * @see "Calibrators" page (calibrators.adoc, section "Initial bias seeding") of the documentation
 * site.
 * @see "Calibration" page (calibration.adoc, section "Initial bias") of the documentation site.
 */
interface AccelerometerInitialBias {

    /**
     * Gets or sets x-coordinate of accelerometer bias used as an initial guess and expressed in
     * meters per squared second (m/s^2), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isAccelerometerGroundTruthInitialBias`), it is
     * not estimated and `estimatedAccelerometerBiasX` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var accelerometerInitialBiasX: Double?

    /**
     * Gets or sets y-coordinate of accelerometer bias used as an initial guess and expressed in
     * meters per squared second (m/s^2), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isAccelerometerGroundTruthInitialBias`), it is
     * not estimated and `estimatedAccelerometerBiasY` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var accelerometerInitialBiasY: Double?

    /**
     * Gets or sets z-coordinate of accelerometer bias used as an initial guess and expressed in
     * meters per squared second (m/s^2), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isAccelerometerGroundTruthInitialBias`), it is
     * not estimated and `estimatedAccelerometerBiasZ` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var accelerometerInitialBiasZ: Double?
}

/**
 * Initial gyroscope bias of a calibrator: the starting point of its solve, or the known
 * bias when it is taken as ground truth.
 *
 * Android defines an uncalibrated measurement as `calibrated + bias`, and calibrators work on
 * the raw uncalibrated values, so the bias reported by Android is the natural initial guess.
 * Calibrators seed it from the first measurement and let the caller override it.
 *
 * @see "Calibrators" page (calibrators.adoc, section "Initial bias seeding") of the documentation
 * site.
 * @see "Calibration" page (calibration.adoc, section "Initial bias") of the documentation site.
 */
interface GyroscopeInitialBias {

    /**
     * Gets or sets x-coordinate of gyroscope bias used as an initial guess and expressed in
     * radians per second (rad/s), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([GyroscopeSensorType.GYROSCOPE_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isGyroscopeGroundTruthInitialBias`), it is
     * not estimated and `estimatedGyroscopeBiasX` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var gyroscopeInitialBiasX: Double?

    /**
     * Gets or sets y-coordinate of gyroscope bias used as an initial guess and expressed in
     * radians per second (rad/s), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([GyroscopeSensorType.GYROSCOPE_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isGyroscopeGroundTruthInitialBias`), it is
     * not estimated and `estimatedGyroscopeBiasY` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var gyroscopeInitialBiasY: Double?

    /**
     * Gets or sets z-coordinate of gyroscope bias used as an initial guess and expressed in
     * radians per second (rad/s), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the bias that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([GyroscopeSensorType.GYROSCOPE_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isGyroscopeGroundTruthInitialBias`), it is
     * not estimated and `estimatedGyroscopeBiasZ` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var gyroscopeInitialBiasZ: Double?
}

/**
 * Initial magnetometer hard iron of a calibrator: the starting point of its solve, or the known
 * hard iron when it is taken as ground truth.
 *
 * Android defines an uncalibrated measurement as `calibrated + hard iron`, and calibrators work on
 * the raw uncalibrated values, so the hard iron reported by Android is the natural initial guess.
 * Calibrators seed it from the first measurement and let the caller override it.
 *
 * @see "Calibrators" page (calibrators.adoc, section "Initial bias seeding") of the documentation
 * site.
 * @see "Calibration" page (calibration.adoc, section "Initial bias") of the documentation site.
 */
interface MagnetometerInitialHardIron {

    /**
     * Gets or sets x-coordinate of magnetometer hard iron used as an initial guess and expressed in
     * Teslas (T), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the hard iron that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isMagnetometerGroundTruthInitialHardIron`), it is
     * not estimated and `estimatedMagnetometerHardIronX` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var magnetometerInitialHardIronX: Double?

    /**
     * Gets or sets y-coordinate of magnetometer hard iron used as an initial guess and expressed in
     * Teslas (T), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the hard iron that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isMagnetometerGroundTruthInitialHardIron`), it is
     * not estimated and `estimatedMagnetometerHardIronY` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var magnetometerInitialHardIronY: Double?

    /**
     * Gets or sets z-coordinate of magnetometer hard iron used as an initial guess and expressed in
     * Teslas (T), in NED coordinates.
     * If not set explicitly, it is seeded once the calibrator starts from the hard iron that Android
     * reports with the first measurement of the sensor: for an uncalibrated sensor type
     * ([MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED]) this is the value used
     * internally by the device as part of its hardware calibration; for a calibrated sensor type
     * measurements are assumed to be already compensated and the seeded value is zero. Until the
     * first measurement arrives it is null.
     * A value set explicitly takes precedence and is kept when the calibrator is started or reset;
     * setting null returns to the seeded value.
     * If the calibrator takes this value as ground truth (`isMagnetometerGroundTruthInitialHardIron`), it is
     * not estimated and `estimatedMagnetometerHardIronZ` will be equal to it; otherwise it is only the starting
     * point of the solve.
     *
     * @throws IllegalStateException if set while calibrator is running.
     */
    var magnetometerInitialHardIronZ: Double?
}
