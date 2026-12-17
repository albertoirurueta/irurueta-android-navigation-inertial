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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

/**
 * Settings of the pedestrian dead reckoning (PDR) of the local pose pipeline (Groves 6.4, 16.2.4
 * and 15.4.2).
 *
 * While the bearer walks with the phone in the hand the zero-velocity updates never fire and the
 * inertial position drifts as `t²`. PDR bounds it to a fraction of the distance walked: every
 * detected step gives a step length `Δr = c0 + c1/τ + c2·σf² + c3·θ` ([stepLength]) and a speed
 * `Δr/τ` along the walking direction `ψ_nav + ψ_bh` (device heading plus boresight angle,
 * [boresight]), which is applied to the filter as a horizontal velocity pseudo-measurement:
 *
 * `z_along = Δr/τ`, `z_across = 0`, `R_along = σ_along² · inflation`,
 * `R_across = σ_across² · inflation + (Δr/τ · σ_ψbh)²` (last term only with [estimateBoresight])
 *
 * gated with `d² = δzᵀ S⁻¹ δz` against the chi-square quantile of [gateConfidence]. No update is
 * made below [minimumSpeed]. The heading itself is never corrected. The velocity
 * pseudo-measurement per step is the only update PDR makes. Everything is off by default: the
 * pipeline uses PDR only when a [PedestrianSettings] is given.
 *
 * All defaults are unvalidated orders of magnitude, not measured on a device.
 *
 * @property stepDetector settings of the step detector.
 * @property stepLength settings of the step length model.
 * @property activityClassifier settings of the activity classifier.
 * @property boresight boresight angle: fixed value, or start and limits of its estimation.
 * @property alongNoiseStandardDeviation standard deviation, in m/s, of the along-track velocity
 * pseudo-measurement. Must be positive and finite.
 * @property acrossNoiseStandardDeviation standard deviation, in m/s, of the across-track velocity
 * pseudo-measurement. Must be positive and finite.
 * @property noiseInflation factor multiplying both variances. Must be at least 1 and finite.
 * @property gateConfidence confidence of the innovation gate, in the open interval (0, 1).
 * @property minimumSpeed smallest speed, in m/s, for which an update is applied. Must not be
 * negative and must be finite.
 * @property estimateStepLength whether `c0` is estimated online from the position fixes.
 * @property estimateBoresight whether the boresight angle is estimated online from the position
 * fixes; otherwise it is [BoresightSettings.initialAngle]. Until fixes have determined it
 * ([BoresightSettings.maximumStandardDeviation]) no step is applied, so without position fixes this
 * option turns the updates off unless the initial standard deviation is below that limit.
 * @property calibrationMemorySeconds time constant, in seconds, with which the calibration of `c0`
 * and of the boresight angle forgets old position fixes ([PedestrianCalibrator]). Shorter follows
 * sooner a change in the way the device is held, and leaves more noise. Must be positive; infinite
 * never forgets.
 * @throws IllegalArgumentException if any value is out of the range stated above.
 * @see StepDetectorSettings
 * @see StepLengthSettings
 * @see ActivityClassifierSettings
 * @see BoresightSettings
 */
data class PedestrianSettings(
    val stepDetector: StepDetectorSettings = StepDetectorSettings(),
    val stepLength: StepLengthSettings = StepLengthSettings(),
    val activityClassifier: ActivityClassifierSettings = ActivityClassifierSettings(),
    val boresight: BoresightSettings = BoresightSettings(),
    val alongNoiseStandardDeviation: Double = DEFAULT_ALONG_NOISE_STANDARD_DEVIATION,
    val acrossNoiseStandardDeviation: Double = DEFAULT_ACROSS_NOISE_STANDARD_DEVIATION,
    val noiseInflation: Double = DEFAULT_NOISE_INFLATION,
    val gateConfidence: Double = DEFAULT_GATE_CONFIDENCE,
    val minimumSpeed: Double = DEFAULT_MINIMUM_SPEED,
    val estimateStepLength: Boolean = DEFAULT_ESTIMATE_STEP_LENGTH,
    val estimateBoresight: Boolean = DEFAULT_ESTIMATE_BORESIGHT,
    val calibrationMemorySeconds: Double = DEFAULT_CALIBRATION_MEMORY_SECONDS
) {
    init {
        require(alongNoiseStandardDeviation.isFinite() && alongNoiseStandardDeviation > 0.0) {
            "alongNoiseStandardDeviation must be positive and finite"
        }
        require(acrossNoiseStandardDeviation.isFinite() && acrossNoiseStandardDeviation > 0.0) {
            "acrossNoiseStandardDeviation must be positive and finite"
        }
        require(noiseInflation.isFinite() && noiseInflation >= 1.0) {
            "noiseInflation must be at least 1 and finite"
        }
        require(gateConfidence > 0.0 && gateConfidence < 1.0) {
            "gateConfidence must be in the open interval (0, 1)"
        }
        require(minimumSpeed.isFinite() && minimumSpeed >= 0.0) {
            "minimumSpeed must not be negative and must be finite"
        }
        require(calibrationMemorySeconds > 0.0) { "calibrationMemorySeconds must be positive" }
    }

    /**
     * Creates a [Builder] initialised with the values of these settings.
     *
     * @return a builder that can modify a copy of these settings.
     */
    fun toBuilder(): Builder = Builder(this)

    /**
     * Builder of [PedestrianSettings]. For configuration time only. Values are validated by
     * [build].
     *
     * @param initial settings the builder starts from; defaults when omitted.
     */
    class Builder(initial: PedestrianSettings = PedestrianSettings()) {
        /** Value of [PedestrianSettings.stepDetector] to build. */
        private var stepDetector = initial.stepDetector
        /** Value of [PedestrianSettings.stepLength] to build. */
        private var stepLength = initial.stepLength
        /** Value of [PedestrianSettings.activityClassifier] to build. */
        private var activityClassifier = initial.activityClassifier
        /** Value of [PedestrianSettings.boresight] to build. */
        private var boresight = initial.boresight
        /** Value of [PedestrianSettings.alongNoiseStandardDeviation] to build. */
        private var alongNoiseStandardDeviation = initial.alongNoiseStandardDeviation
        /** Value of [PedestrianSettings.acrossNoiseStandardDeviation] to build. */
        private var acrossNoiseStandardDeviation = initial.acrossNoiseStandardDeviation
        /** Value of [PedestrianSettings.noiseInflation] to build. */
        private var noiseInflation = initial.noiseInflation
        /** Value of [PedestrianSettings.gateConfidence] to build. */
        private var gateConfidence = initial.gateConfidence
        /** Value of [PedestrianSettings.minimumSpeed] to build. */
        private var minimumSpeed = initial.minimumSpeed
        /** Value of [PedestrianSettings.estimateStepLength] to build. */
        private var estimateStepLength = initial.estimateStepLength
        /** Value of [PedestrianSettings.estimateBoresight] to build. */
        private var estimateBoresight = initial.estimateBoresight
        /** Value of [PedestrianSettings.calibrationMemorySeconds] to build. */
        private var calibrationMemorySeconds = initial.calibrationMemorySeconds

        /** Sets the step detector settings. */
        fun setStepDetector(value: StepDetectorSettings) = apply { stepDetector = value }

        /** Sets the step length settings. */
        fun setStepLength(value: StepLengthSettings) = apply { stepLength = value }

        /** Sets the activity classifier settings. */
        fun setActivityClassifier(value: ActivityClassifierSettings) =
            apply { activityClassifier = value }

        /** Sets the boresight settings. */
        fun setBoresight(value: BoresightSettings) = apply { boresight = value }

        /** Sets the along-track noise standard deviation, in m/s. */
        fun setAlongNoiseStandardDeviation(value: Double) =
            apply { alongNoiseStandardDeviation = value }

        /** Sets the across-track noise standard deviation, in m/s. */
        fun setAcrossNoiseStandardDeviation(value: Double) =
            apply { acrossNoiseStandardDeviation = value }

        /** Sets the noise inflation factor. */
        fun setNoiseInflation(value: Double) = apply { noiseInflation = value }

        /** Sets the gate confidence. */
        fun setGateConfidence(value: Double) = apply { gateConfidence = value }

        /** Sets the minimum speed, in m/s. */
        fun setMinimumSpeed(value: Double) = apply { minimumSpeed = value }

        /** Sets whether the step length offset is estimated. */
        fun setEstimateStepLength(value: Boolean) = apply { estimateStepLength = value }

        /** Sets whether the boresight angle is estimated. */
        fun setEstimateBoresight(value: Boolean) = apply { estimateBoresight = value }

        /** Sets the memory of the calibration of `c0` and the boresight angle, in seconds. */
        fun setCalibrationMemorySeconds(value: Double) = apply { calibrationMemorySeconds = value }

        /**
         * Builds the settings.
         *
         * @return the new settings.
         * @throws IllegalArgumentException if any value is invalid.
         */
        fun build() = PedestrianSettings(
            stepDetector,
            stepLength,
            activityClassifier,
            boresight,
            alongNoiseStandardDeviation,
            acrossNoiseStandardDeviation,
            noiseInflation,
            gateConfidence,
            minimumSpeed,
            estimateStepLength,
            estimateBoresight,
            calibrationMemorySeconds
        )
    }

    /**
     * Default values of every setting. They are orders of magnitude, not validated on a device.
     */
    companion object {
        /** Default along-track noise standard deviation: 0.3 m/s. */
        const val DEFAULT_ALONG_NOISE_STANDARD_DEVIATION = 0.3

        /** Default across-track noise standard deviation: 0.3 m/s. */
        const val DEFAULT_ACROSS_NOISE_STANDARD_DEVIATION = 0.3

        /** Default noise inflation factor. */
        const val DEFAULT_NOISE_INFLATION = 1.5

        /** Default gate confidence. */
        const val DEFAULT_GATE_CONFIDENCE = 0.99

        /** Default minimum speed, in m/s. */
        const val DEFAULT_MINIMUM_SPEED = 0.3

        /** Step length estimation is off by default. */
        const val DEFAULT_ESTIMATE_STEP_LENGTH = false

        /** Boresight estimation is off by default. */
        const val DEFAULT_ESTIMATE_BORESIGHT = false

        /** Default memory of the calibration of `c0` and the boresight angle: 300 s. */
        const val DEFAULT_CALIBRATION_MEMORY_SECONDS = 300.0
    }
}
