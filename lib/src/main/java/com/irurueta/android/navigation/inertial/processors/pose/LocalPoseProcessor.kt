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

package com.irurueta.android.navigation.inertial.processors.pose

import android.location.Location
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.ECEFtoNEDFrameConverter
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import kotlin.math.sqrt

/**
 * Estimates the 6DoF pose (attitude and position) of the device relative to where it started,
 * by integrating accelerometer measurements with an attitude supplied by the caller.
 *
 * This is a pure strapdown mechanisation: it contains no attitude filter and no sensor access.
 * The attitude of every sample is injected (for example from an attitude processor of this
 * library or from the Android rotation vector), which keeps the processor testable with a known
 * attitude.
 *
 * ## Frames
 *
 * - **Body frame** `b`: the device frame converted to NED-style axes (Android device x and y
 *   swapped, z negated), as produced by [AccelerometerSensorMeasurement.toNed].
 * - **Local navigation frame** `n`: North-East-Down axes whose origin is fixed at the position of
 *   the first processed sample (Groves section 2.1.3). It does not move with the device.
 * - **Start frame** `s`: origin at the start position, gravity aligned, with its heading equal to
 *   the heading of the device at the first sample. The public pose and velocity are expressed in
 *   this frame using ENU-style axes (z up), which is what a renderer expects.
 * - **ECEF** and **geodetic NED**: derived on request when an initial location is configured.
 *
 * ## Equations
 *
 * With `q` the body-to-navigation attitude (Hamilton quaternion, `C_b^n` as a matrix), `f_b` the
 * specific force measured by the accelerometer and `g` the gravity norm, the acceleration in the
 * navigation frame is (Groves eq. 5.46 without the Earth-rotation and transport-rate terms)
 *
 * ```
 * a_n = C_b^n f_b + [0, 0, g]
 * ```
 *
 * The accelerometer measures specific force, so at rest `C_b^n f_b = [0, 0, -g]` and `a_n` is
 * zero. Velocity `v` and displacement `d` are integrated with the trapezoidal rule over the time
 * `dt` between consecutive samples:
 *
 * ```
 * v_k = v_{k-1} + 0.5 (a_{k-1} + a_k) dt
 * v_k = (1 - zuptScore) v_k
 * d_k = d_{k-1} + 0.5 (v_{k-1} + v_k) dt
 * ```
 *
 * The first sample only initialises the state (there is no `dt` yet): the velocity is set to
 * [initialVelocity], the displacement to zero and the initial heading is extracted.
 *
 * ## Start frame and heading removal
 *
 * The initial heading is the twist about the down axis of the first attitude `q_0 = (a, b, c, d)`
 * (swing-twist decomposition):
 *
 * ```
 * q_h = (a, 0, 0, d) / sqrt(a² + d²)
 * ```
 *
 * The published pose is then
 *
 * ```
 * rotation    = q_h⁻¹ ⊗ q
 * translation = R(q_h)ᵀ d
 * ```
 *
 * both converted from NED-style to ENU-style axes with [ENUtoNEDConverter]. At the first sample
 * the rotation contains only the tilt of the device (no rotation about the vertical) and the
 * translation is zero.
 *
 * **Heading singularity.** The twist is undefined when `a² + d²` is zero, which only happens when
 * the device is exactly face down (a rotation of 180 degrees about a horizontal axis). In that
 * case (`a² + d² < 1e-12`) the heading falls back to zero, so the start frame is aligned with
 * North. Unlike Euler angles, the decomposition is well-defined with the device upright.
 *
 * ## Assumptions and limits
 *
 * - **Flat earth.** The navigation frame is a tangent plane fixed at the start: Earth rotation
 *   (Coriolis) and transport rate are ignored. They amount to about 1e-4 m/s², two orders of
 *   magnitude below the accelerometer bias of a phone.
 * - **Gravity** is constant: its norm is evaluated once, with the WGS84 model at the initial
 *   location when one is given, otherwise the standard gravity 9.80665 m/s². It always points
 *   along the down axis of the navigation frame.
 * - **Drift.** Position comes from a double integration, so any attitude or accelerometer error
 *   grows quadratically with time: 0.1 degrees of tilt error is about 0.85 m after 10 s. The
 *   result is only useful for a few seconds unless it is corrected externally.
 * - **Threading.** Instances are not thread-safe; call every method from the same thread.
 *   No memory is allocated per processed sample.
 *
 * ## Units
 *
 * Timestamps are nanoseconds, accelerations m/s², velocities m/s, distances meters. Latitude and
 * longitude of the derived NED frame are radians.
 *
 * ## References
 *
 * P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*,
 * 2nd ed.: section 2.2 (frame transformations, eq. 2.150 for `C_n^e`), sections 5.3 and 5.4
 * (navigation equations in the Earth and local navigation frames).
 *
 * @param initialLocation location of the device at the first sample, or `null` when unknown. It
 * is only used to evaluate gravity and to derive absolute frames. The instance is copied: it is
 * never modified, and later changes made to it by the caller have no effect on this processor.
 * @param initialVelocity velocity of the device at the first sample, in the local navigation
 * frame (NED) and m/s. Defaults to zero (device at rest). The instance is copied, like the
 * location: later changes made to it by the caller have no effect on this processor.
 * @property processorListener listener notified every time a new pose is available, or `null`.
 */
class LocalPoseProcessor(
    initialLocation: Location? = null,
    initialVelocity: NEDVelocity = NEDVelocity(),
    var processorListener: OnProcessedListener? = null
) {
    /**
     * Copy of the location given at construction, or `null` when none was given.
     * It is never written after construction: the estimated position is not stored into it.
     */
    val initialLocation: Location? = initialLocation?.let { Location(it) }

    /**
     * Copy of the velocity given at construction: velocity of the device at the first sample, in
     * the local navigation frame (NED) and m/s. Every run starts from the values it had at
     * construction, even if this instance is modified afterwards.
     */
    val initialVelocity: NEDVelocity =
        NEDVelocity(initialVelocity.vn, initialVelocity.ve, initialVelocity.vd)

    /**
     * Norm of gravity used to compensate the accelerometer, in m/s².
     * It is evaluated once: with the WGS84 gravity model (Groves eq. 2.134 to 2.139) at
     * [initialLocation] when there is one, otherwise it is the standard gravity 9.80665 m/s².
     */
    val gravityNorm: Double = this.initialLocation?.let {
        NEDGravityEstimator.estimateGravityAndReturnNew(Math.toRadians(it.latitude), it.altitude)
            .norm
    } ?: STANDARD_GRAVITY

    /**
     * Pose of the device relative to the start, expressed in the start frame with ENU-style
     * axes: the rotation converts device (body) coordinates into start-frame coordinates and the
     * translation is the displacement from the start position in meters.
     * The same instance is reused and updated by every call to [process] and [reset].
     */
    val poseTransformation = EuclideanTransformation3D()

    /**
     * Time elapsed between the last two processed samples, in seconds.
     * It is zero until two samples have been processed.
     */
    var timeIntervalSeconds = 0.0
        private set

    /**
     * Rotation instance held by [poseTransformation].
     */
    private val poseRotation = Quaternion()

    /**
     * Normalised body-to-navigation attitude of the last processed sample.
     */
    private val nedAttitude = Quaternion()

    /**
     * Inverse of the initial heading twist `q_h`.
     */
    private val inverseHeading = Quaternion()

    /**
     * Attitude relative to the start frame in NED-style axes: `q_h⁻¹ ⊗ q`.
     */
    private val relativeAttitude = Quaternion()

    /**
     * Accelerometer measurement converted to NED, reused between samples.
     */
    private val nedMeasurement = AccelerometerSensorMeasurement()

    /**
     * Bias-compensated specific force in the body frame, reused between samples.
     */
    private val specificForce = AccelerationTriad()

    /**
     * Scratch array used for point conversions between NED and ENU.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * ECEF position of [initialLocation]. Only meaningful when there is an initial location.
     */
    private val startEcefPosition = ECEFPosition()

    /**
     * `C_n^e` at the start position, in row-major order. Only meaningful when there is an initial
     * location.
     */
    private val nedToEcef = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * `C_n^e` at the start position as a quaternion. Only meaningful when there is an initial
     * location.
     */
    private val nedToEcefRotation = Quaternion()

    /**
     * Body-to-ECEF attitude, reused by [getEcefFrame].
     */
    private val bodyToEcefRotation = Quaternion()

    /**
     * ECEF frame reused by [getNedFrame].
     */
    private val ecefFrame = ECEFFrame()

    /** North component of the configured initial velocity, m/s. */
    private val initialVn = initialVelocity.vn

    /** East component of the configured initial velocity, m/s. */
    private val initialVe = initialVelocity.ve

    /** Down component of the configured initial velocity, m/s. */
    private val initialVd = initialVelocity.vd

    /**
     * Whether a first sample has been processed since construction or the last [reset].
     */
    private var initialized = false

    /**
     * Timestamp of the last processed sample, in nanoseconds.
     */
    private var previousTimestamp = 0L

    /**
     * Cosine of the initial heading.
     */
    private var cosHeading = 1.0

    /**
     * Sine of the initial heading.
     */
    private var sinHeading = 0.0

    /** North component of the velocity in the local navigation frame, m/s. */
    private var vn = 0.0

    /** East component of the velocity in the local navigation frame, m/s. */
    private var ve = 0.0

    /** Down component of the velocity in the local navigation frame, m/s. */
    private var vd = 0.0

    /** North component of the displacement from the start, m. */
    private var dn = 0.0

    /** East component of the displacement from the start, m. */
    private var de = 0.0

    /** Down component of the displacement from the start, m. */
    private var dd = 0.0

    /** North component of the acceleration of the previous sample, m/s². */
    private var previousAn = 0.0

    /** East component of the acceleration of the previous sample, m/s². */
    private var previousAe = 0.0

    /** Down component of the acceleration of the previous sample, m/s². */
    private var previousAd = 0.0

    /** North component of the acceleration of the sample being processed, m/s². */
    private var an = 0.0

    /** East component of the acceleration of the sample being processed, m/s². */
    private var ae = 0.0

    /** Down component of the acceleration of the sample being processed, m/s². */
    private var ad = 0.0

    init {
        poseTransformation.rotation = poseRotation

        this.initialLocation?.let {
            val position = it.toNEDPosition()
            val latitude = position.latitude
            val longitude = position.longitude
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
                latitude,
                longitude,
                position.height,
                0.0,
                0.0,
                0.0,
                startEcefPosition,
                ECEFVelocity()
            )

            val matrix = CoordinateTransformation.nedToEcefMatrix(latitude, longitude)
            for (row in 0 until COMPONENTS) {
                for (column in 0 until COMPONENTS) {
                    nedToEcef[row * COMPONENTS + column] = matrix.getElementAt(row, column)
                }
            }
            nedToEcefRotation.fromMatrix(matrix)
            nedToEcefRotation.normalize()
        }

        reset()
    }

    /**
     * Gets the current velocity of the device expressed in the start frame with ENU-style axes
     * (the frame of [poseTransformation]), in m/s.
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getVelocity(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        // R(q_h)ᵀ v, then NED-style to ENU-style axes
        ENUtoNEDConverter.convertPoint(
            cosHeading * vn + sinHeading * ve,
            -sinHeading * vn + cosHeading * ve,
            vd,
            result
        )
    }

    /**
     * Gets the displacement of the device from the start position expressed in the local
     * navigation frame (North, East, Down axes fixed at the start position), in meters.
     *
     * @param result array of length 3 where the north, east and down components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getNedDisplacement(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        result[0] = dn
        result[1] = de
        result[2] = dd
    }

    /**
     * Gets the absolute position (latitude, longitude, height), velocity and attitude of the
     * device as a geodetic NED frame. It is obtained by converting the frame of [getEcefFrame],
     * so its axes are the North, East and Down directions at the current position.
     *
     * Before any sample is processed the frame is at [initialLocation] with [initialVelocity]
     * and an identity attitude.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed, `false` when there is no initial location.
     */
    fun getNedFrame(result: NEDFrame): Boolean {
        if (!getEcefFrame(ecefFrame)) {
            return false
        }

        ECEFtoNEDFrameConverter.convertECEFtoNED(ecefFrame, result)
        return true
    }

    /**
     * Gets the absolute position, velocity and attitude of the device as an ECEF frame.
     *
     * The local state is mapped with the navigation-to-ECEF rotation `C_n^e` evaluated at the
     * start position (Groves eq. 2.150):
     *
     * ```
     * p_ecef = p0_ecef + C_n^e d
     * v_ecef = C_n^e v
     * C_b^e  = C_n^e C_b^n
     * ```
     *
     * Before any sample is processed the frame is at [initialLocation] with [initialVelocity]
     * and an identity body-to-navigation attitude.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed, `false` when there is no initial location.
     */
    fun getEcefFrame(result: ECEFFrame): Boolean {
        if (initialLocation == null) {
            return false
        }

        val m = nedToEcef
        result.setCoordinates(
            startEcefPosition.x + m[0] * dn + m[1] * de + m[2] * dd,
            startEcefPosition.y + m[3] * dn + m[4] * de + m[5] * dd,
            startEcefPosition.z + m[6] * dn + m[7] * de + m[8] * dd
        )
        result.setVelocityCoordinates(
            m[0] * vn + m[1] * ve + m[2] * vd,
            m[3] * vn + m[4] * ve + m[5] * vd,
            m[6] * vn + m[7] * ve + m[8] * vd
        )

        Quaternion.product(nedToEcefRotation, nedAttitude, bodyToEcefRotation)
        bodyToEcefRotation.normalize()
        result.setCoordinateTransformationRotation(bodyToEcefRotation)
        return true
    }

    /**
     * Processes one sample: integrates the accelerometer measurement using the provided attitude
     * and updates [poseTransformation], the velocity and the displacement.
     *
     * The first sample after construction or [reset] only initialises the state (start position,
     * initial heading, [initialVelocity]) and returns `false`. A sample whose timestamp is not
     * greater than the previous one, whose attitude is not finite or has zero norm, or whose
     * specific force is not finite, is ignored and leaves the state unchanged.
     *
     * @param attitude attitude of the device for this sample, as a body-to-navigation (NED)
     * quaternion, which is what the attitude processors of this library output. It does not need
     * to be normalised and it is not modified.
     * @param accelerometerMeasurement accelerometer measurement for this sample, in either ENU
     * (as delivered by Android) or NED coordinates. Its bias, when present, is subtracted. It is
     * not modified.
     * @param timestamp time of the sample in nanoseconds, from a monotonic clock.
     * @param zuptScore likelihood between 0.0 and 1.0 that the device is at rest. The integrated
     * velocity is multiplied by `1 - zuptScore`, so 0.0 has no effect and 1.0 zeroes the
     * velocity. Values outside that range are clamped to it and NaN is taken as 0.0.
     * @return `true` if a new pose was computed (and the listener notified), `false` for the
     * first sample, when the timestamp did not advance or when the sample is not valid.
     */
    fun process(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        timestamp: Long,
        zuptScore: Double = 0.0
    ): Boolean {
        if (!initialized) {
            initialize(attitude, accelerometerMeasurement, timestamp)
            return false
        }

        val dt = (timestamp - previousTimestamp) * NANOS_TO_SECONDS
        if (dt <= 0.0) {
            return false
        }

        if (!computeAcceleration(attitude, accelerometerMeasurement)) {
            return false
        }

        val previousVn = vn
        val previousVe = ve
        val previousVd = vd

        // trapezoidal integration of acceleration, then zero-velocity scaling
        val halfDt = 0.5 * dt
        val keep = 1.0 - if (zuptScore.isNaN()) 0.0 else zuptScore.coerceIn(0.0, 1.0)
        vn = (previousVn + halfDt * (previousAn + an)) * keep
        ve = (previousVe + halfDt * (previousAe + ae)) * keep
        vd = (previousVd + halfDt * (previousAd + ad)) * keep

        // trapezoidal integration of velocity
        dn += halfDt * (previousVn + vn)
        de += halfDt * (previousVe + ve)
        dd += halfDt * (previousVd + vd)

        previousAn = an
        previousAe = ae
        previousAd = ad
        previousTimestamp = timestamp
        timeIntervalSeconds = dt

        updatePose()

        processorListener?.onProcessed(this, timestamp, poseTransformation)
        return true
    }

    /**
     * Discards the estimated state (timestamp, attitude, initial heading, velocity and
     * displacement) so that the next processed sample starts again at the configured initial
     * location with [initialVelocity]. The pose becomes the identity.
     */
    fun reset() {
        initialized = false
        previousTimestamp = 0L
        timeIntervalSeconds = 0.0

        setIdentity(nedAttitude)
        setIdentity(inverseHeading)
        cosHeading = 1.0
        sinHeading = 0.0

        vn = initialVn
        ve = initialVe
        vd = initialVd

        dn = 0.0
        de = 0.0
        dd = 0.0

        previousAn = 0.0
        previousAe = 0.0
        previousAd = 0.0

        updatePose()
    }

    /**
     * Initialises the state with the first sample: start time, initial heading, acceleration
     * and initial velocity, with zero displacement.
     *
     * @param attitude body-to-navigation attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun initialize(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        timestamp: Long
    ) {
        if (!computeAcceleration(attitude, accelerometerMeasurement)) {
            // not a valid sample: wait for the next one to start
            return
        }

        // initial heading: twist of the attitude about the down axis
        val a = nedAttitude.a
        val d = nedAttitude.d
        val squaredNorm = a * a + d * d
        if (squaredNorm < HEADING_SINGULARITY_THRESHOLD) {
            // face down: heading is undefined, fall back to zero
            setIdentity(inverseHeading)
            cosHeading = 1.0
            sinHeading = 0.0
        } else {
            val norm = sqrt(squaredNorm)
            val headingA = a / norm
            val headingD = d / norm
            inverseHeading.a = headingA
            inverseHeading.b = 0.0
            inverseHeading.c = 0.0
            inverseHeading.d = -headingD
            cosHeading = headingA * headingA - headingD * headingD
            sinHeading = 2.0 * headingA * headingD
        }

        previousAn = an
        previousAe = ae
        previousAd = ad

        vn = initialVn
        ve = initialVe
        vd = initialVd

        dn = 0.0
        de = 0.0
        dd = 0.0

        previousTimestamp = timestamp
        timeIntervalSeconds = 0.0
        initialized = true

        updatePose()
    }

    /**
     * Stores the normalised attitude and computes the acceleration of the device in the local
     * navigation frame, `a_n = C_b^n f_b + [0, 0, g]`, into [an], [ae] and [ad].
     *
     * Nothing is stored when the sample is not valid, so one bad sample cannot make the state
     * NaN for the rest of the run.
     *
     * @param attitude body-to-navigation attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @return `true` if the attitude and the acceleration were stored, `false` when the attitude
     * is not finite or has zero norm, or the specific force is not finite.
     */
    private fun computeAcceleration(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement
    ): Boolean {
        val squaredNorm = attitude.a * attitude.a + attitude.b * attitude.b +
                attitude.c * attitude.c + attitude.d * attitude.d
        if (!squaredNorm.isFinite() || squaredNorm < ATTITUDE_NORM_THRESHOLD) {
            return false
        }
        val norm = sqrt(squaredNorm)

        // specific force in the body frame (NED-style axes), bias compensated
        accelerometerMeasurement.toNed(nedMeasurement)
        nedMeasurement.toTriad(specificForce)
        val fx = specificForce.valueX
        val fy = specificForce.valueY
        val fz = specificForce.valueZ
        if (!(fx.isFinite() && fy.isFinite() && fz.isFinite())) {
            return false
        }

        // rotate by C_b^n
        val a = attitude.a / norm
        val b = attitude.b / norm
        val c = attitude.c / norm
        val d = attitude.d / norm
        nedAttitude.a = a
        nedAttitude.b = b
        nedAttitude.c = c
        nedAttitude.d = d

        val qaa = a * a
        val qbb = b * b
        val qcc = c * c
        val qdd = d * d
        val qab = a * b
        val qac = a * c
        val qad = a * d
        val qbc = b * c
        val qbd = b * d
        val qcd = c * d

        an = (qaa + qbb - qcc - qdd) * fx + 2.0 * (qbc - qad) * fy + 2.0 * (qbd + qac) * fz
        ae = 2.0 * (qbc + qad) * fx + (qaa - qbb + qcc - qdd) * fy + 2.0 * (qcd - qab) * fz
        ad = 2.0 * (qbd - qac) * fx + 2.0 * (qcd + qab) * fy + (qaa - qbb - qcc + qdd) * fz +
                gravityNorm
        return true
    }

    /**
     * Updates [poseTransformation] from the current attitude and displacement: rotation
     * `q_h⁻¹ ⊗ q` and translation `R(q_h)ᵀ d`, converted to ENU-style axes.
     */
    private fun updatePose() {
        Quaternion.product(inverseHeading, nedAttitude, relativeAttitude)
        relativeAttitude.normalize()
        ENUtoNEDConverter.convert(relativeAttitude, poseRotation)

        ENUtoNEDConverter.convertPoint(
            cosHeading * dn + sinHeading * de,
            -sinHeading * dn + cosHeading * de,
            dd,
            point
        )
        poseTransformation.setTranslation(point[0], point[1], point[2])
    }

    /**
     * Sets the provided quaternion to the identity rotation.
     *
     * @param quaternion quaternion to be modified.
     */
    private fun setIdentity(quaternion: Quaternion) {
        quaternion.a = 1.0
        quaternion.b = 0.0
        quaternion.c = 0.0
        quaternion.d = 0.0
    }

    companion object {
        /**
         * Standard gravity in m/s², used when no initial location is available.
         */
        const val STANDARD_GRAVITY = 9.80665

        /**
         * Number of components of a 3D vector.
         */
        private const val COMPONENTS = 3

        /**
         * Converts nanoseconds to seconds.
         */
        private const val NANOS_TO_SECONDS = 1e-9

        /**
         * Squared norm below which an attitude quaternion is rejected as not valid.
         */
        private const val ATTITUDE_NORM_THRESHOLD = 1e-12

        /**
         * Squared norm of the twist part of the initial attitude below which the heading is
         * considered undefined (device face down).
         */
        private const val HEADING_SINGULARITY_THRESHOLD = 1e-12
    }

    /**
     * Listener notified when a new pose has been computed.
     */
    fun interface OnProcessedListener {
        /**
         * Called by [process] on the calling thread every time it returns `true`.
         *
         * @param processor processor that raised this event.
         * @param timestamp time of the processed sample in nanoseconds.
         * @param poseTransformation pose of the device relative to the start, in the start frame
         * with ENU-style axes. The instance is reused: copy it if it must outlive the call.
         */
        fun onProcessed(
            processor: LocalPoseProcessor,
            timestamp: Long,
            poseTransformation: EuclideanTransformation3D
        )
    }
}
