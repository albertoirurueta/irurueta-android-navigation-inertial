# Module lib

Android library for inertial navigation using only the phone's IMU sensors (accelerometer,
gyroscope and magnetometer), with no camera. It samples and synchronizes raw sensor events,
converts them into the navigation frame used by the algorithms, and exposes estimators for
device orientation (3DoF) and, experimentally, position and orientation (6DoF).

# Package com.irurueta.android.navigation.inertial.collectors

Sensor collectors that sample the IMU sensors and deliver synchronized measurements. The base
class `SyncedSensorCollector` buffers events of every sensor in a time window, builds a synced
measurement for each sample of the primary sensor by interpolating (or picking the closest of)
the samples of the other sensors, and notifies it on a dedicated callback thread. Concrete
collectors (for example `AccelerometerAndGyroscopeSyncedSensorCollector` or
`GravityGyroscopeAndMagnetometerSyncedSensorCollector`) only declare which sensors they use, the
primary sensor, and how each event is converted. `SyncPolicy` selects whether a synced measurement
is emitted immediately (holding the latest sample of the other sensors) or delayed until every
other sensor has a sample at or after the primary timestamp.

See the "Sensor collectors" page (`sensor-collectors.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.collectors.measurements

Sensor measurement types populated from Android sensor events. Each measurement holds the
values reported by the sensor in the device frame together with timestamp, accuracy, sensor type
and coordinate system, and offers conversions to the ENU and NED coordinate systems and to
triad or norm representations. Uncalibrated sensor types additionally expose the estimated bias
(accelerometer and gyroscope) or hard iron offset (magnetometer), which is subtracted by the
triad and norm converters since Android defines uncalibrated = calibrated + bias.

See the "Sensor collectors" page (`sensor-collectors.adoc`) and "Conventions" page (`conventions.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.collectors.converters

Converters used by the sensor measurements. They convert measurements into
`AccelerationTriad`, `AngularSpeedTriad` and `MagneticFluxDensityTriad` values from the
irurueta navigation libraries, compute their norm, and change the coordinate system between
ENU and NED. Each sensor has a triad converter and a norm converter, each offering a
bias-compensated conversion and a raw conversion where applicable; they are stateless, with
the exception noted below.

`LocationPositionFixConverter` turns an Android `Location` from any provider into a geodetic
`GlobalPositionFixMeasurement` with its covariance, derived from the horizontal and vertical
accuracy of the location, and reports why a location cannot be used with `LocationFixStatus`.
It keeps a preallocated covariance matrix, so it is not thread safe and needs one instance per
thread.

See the "Sensor collectors" page (`sensor-collectors.adoc`) and "Conventions" page (`conventions.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.collectors.interpolators

Interpolators that obtain the value of a sensor at an arbitrary timestamp from a buffer of its
samples, which is how the synced collectors align the sensors of a synced measurement.
`SensorMeasurementInterpolator` finds the newest sample at or before the target timestamp and the
oldest one at or after it, and interpolates between them with factor
`alpha = (t - t0) / (t1 - t0)`; when only one of them exists that sample is held, so values are
never extrapolated. The accelerometer, gravity, gyroscope and magnetometer interpolators
interpolate linearly, and `AttitudeSensorMeasurementInterpolator` interpolates the quaternion
spherically (slerp).

See the "Sensor collectors" page (`sensor-collectors.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial

Shared helpers used across the library. `ENUtoNEDConverter` changes triads, rotations and
transformations between the Android ENU convention (device and world frame) and the NED convention
of the navigation algorithms (swap x and y, negate z). `GravityHelper` computes the gravity vector
and its norm at a location, `QuaternionHelper` computes the normalized dot product, squared norm
and norm of quaternions, and `DisplayOrientationHelper` returns the rotation of the display (0, 90,
180 or 270 degrees) for applications that draw a result; the library itself never applies it.
`LocationService` and
`LocationPermissionService` obtain the device location and its permission, the `LocationExtensions`
convert an Android `Location` into the position types of the navigation libraries, and
`SensorAvailabilityService` reports which sensors the device has.

See the "Conventions" page (`conventions.adoc`) and "Architecture" page (`architecture.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.attitude

Attitude processors. `ComplementaryAttitudeProcessor` fuses the gyroscope increment (applied on the
right of the body-to-NED quaternion) with the gravity direction and, optionally, the magnetic heading,
using corrections expressed as time constants so the result does not depend on the sampling rate.
`GeomagneticAttitudeProcessor` and `LevelingProcessor` estimate absolute or leveled attitude without gyroscope, and
`RelativeGyroscopeAttitudeProcessor` integrates the gyroscope alone.

`BaseGeomagneticAttitudeProcessor` estimates a leveled absolute attitude: roll and pitch come from the
gravity leveling, while yaw comes from the magnetometer. The magnetometer is low-pass filtered with a
gain derived from the sample time, samples whose norm is inconsistent with the expected field are
rejected, and magnetic declination is optionally taken from the World Magnetic Model.

`AccelerometerGravityProcessor` converts accelerometer samples to NED and low-pass filters them with
an exponential filter whose gain is derived from the elapsed time, `alpha = 1 - exp(-dt / tau)`, so
the gravity estimate does not depend on the sensor rate. `AccelerometerGeomagneticAttitudeProcessor`
combines that gravity estimate with the magnetometer to obtain a leveled absolute attitude.

`KalmanAbsoluteAttitudeProcessor` estimates the attitude with the error-state Kalman filter built
from the components of the `kalman` sub-package; with the magnetometer it is an absolute attitude,
without it the heading is arbitrary.

See the "Leveling and geomagnetic attitude" page (`leveling.adoc`) and "Gyroscope integration" page (`gyroscope-integration.adoc`) and "Complementary attitude filter" page (`complementary-attitude.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.attitude.kalman

Components of an error-state Kalman filter for attitude, in the style of Suh's indirect filter.
The filter state contains the attitude error quaternion vector, the gyroscope bias and the
accelerometer bias. `KalmanGyroscopePredictor` predicts the state from gyroscope measurements,
integrating the attitude with a quaternion step integrator and propagating the covariance with a
state transition matrix and a discrete-time process noise covariance (`PhiMatrixEstimator` and
`ProcessNoiseCovarianceIntegrator`). `KalmanAccelerometerCorrector` corrects the state with the
gravity direction measured by the accelerometer and estimates external acceleration with
`SuhExternalAccelerationCovarianceMatrixEstimator` or `SabatiniExternalAccelerationCovarianceMatrixEstimator`,
both derived from `ExternalAccelerationCovarianceMatrixEstimator`. `KalmanMagnetometerCorrector`
corrects the heading with the magnetic flux density, rejecting measurements whose norm is
inconsistent with the expected field. These components are experimental.

See the "Kalman attitude filter" page (`kalman-attitude.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.distance

Distance between two marked points of the 6DoF pose. `DistanceSettings` configures what is measured (the
straight-line 3D and horizontal distances, the 3D and horizontal path lengths), whether the variances are
estimated and the path length mode (speed integration or chords every `pathLengthInterval` seconds).
`DistanceEstimate` is the reusable result, holding the NED displacement with its covariance and, for each
distance, its value, variance, standard deviation and error margin. `DistanceMath` contains the allocation
free formulas: the distance `‖Δ‖` and its variance `uᵀ Σ u` with `u = Δ / ‖Δ‖`, the resolved test
(`d > k σ`), the bias-corrected distance and the covariance of a displacement from two correlated positions.
The variances are obtained by augmenting the pose error-state filter with clones of the position at the
marked points, so the errors common to both points cancel in the difference. Everything is pure code with no
sensor access, and the instances are reused so nothing is allocated per sample.

# Package com.irurueta.android.navigation.inertial.processors.external

Measurements from sources external to the inertial sensors, such as Wi-Fi RTT position fixes and
ranges to located access points, expressed in the map frame. `PositionFixMeasurement` and
`RangeMeasurement` are reusable measurements with their covariance that validate themselves, and
`ExternalMeasurement` is their common view. `ExternalMeasurementSettings` sets the capacity of the
pending queue and the time span and the sampling of the history of filter states, which is how a
delayed measurement is aligned with the state at its own time. `StateHistory` is the preallocated ring buffer of those states: it records
the pose at every kept sample, interpolates position and velocity linearly and the attitude by
normalised linear interpolation, and shifts its entries when a correction is fed back. Each
interpolated state is an `ExternalHistoricState`, a reusable snapshot of the position, the velocity
and the attitude. `HistoricMapPosition` is the reusable result of a query of the map position at a
past time (its position in the map frame and the current covariance of the position, since the history
keeps no covariance), and `HistoricPositionStatus` tells whether that query was answered or why not. `MapFrame` converts positions, displacements, velocities,
covariances and headings between the local NED frame of the filter and a map whose x and y axes are
horizontal in meters, with the y axis either counter-clockwise or clockwise from x; the start pose of
the filter in the map is a `MapAlignment`, and `MapGeoReference` optionally places the map on Earth.
`GeodeticMapConverter` converts positions, velocities and 3x3 covariances between geodetic coordinates,
ECEF, the true-north NED frame at the map origin and the map, without allocating; the map is the plane
tangent to the ellipsoid at its origin, so it is meant for a building or a campus.
When the origin of a map created by the library moves (`MapFrame.libraryCreated`, for example a map made from the first
global fix), the local NED frame of the filter is re-anchored: `MapMeasurementConverter` re-expresses the map fixes and
ranges still queued in the new map (through ECEF, with their covariances rotated), `StateHistory.transform` applies the same
rigid transform to the stored states, and `MeasurementQueue.transformPending` does it under the queue lock. A map given by
the caller never moves. It is off by default (`ExternalMeasurementSettings.reanchoringDistanceMeters`), each move is
notified to `OnReanchoringListener`, and `MapPlaneStatus` reports whether the device is within the range of the plane.
`GlobalPosition` values stay continuous; local and map coordinates jump.
`GlobalPositionFixMeasurement` is a reusable position fix in geodetic (`GlobalCoordinateSystem.GEODETIC`) or ECEF
coordinates, with its 3x3 covariance along the NED axes at the map origin or along the ECEF axes
(`GlobalCovarianceAxes`); `GlobalPosition` is the reusable result of a query of the position in those coordinates,
current or past, and `GlobalPositionStatus` tells whether it was written or why not. Converting a fix to the map
needs a geo-referenced map (`MapGeoReference`), which `ExternalMeasurementSettings.createGeoReferenceFromFirstFix`
can create from the first accepted fix when heading aiding is used.
Position fixes and ranges carry a `profile` (`PositionFixMeasurement.profile`, `GlobalPositionFixMeasurement.profile`, `RangeMeasurement.profile`): a number chosen by the caller that tells apart kinds of measurement of one `sourceId`, with 0 the default and no meaning about the technology. `ExternalMeasurementResult` reports the profile of each processed measurement.
`ExternalFrameTransform` holds the rigid NED-to-map transform handed to an `ExternalMeasurementUpdater`,
which decides how the filter is corrected. `ExternalMeasurementResult` reports the outcome of each
measurement (`MeasurementStatus`, `ExternalMeasurementKind`) to an `OnExternalMeasurementProcessedListener`.
Every conversion writes into a caller-provided array and does not allocate. The alignment can be given by
the caller or estimated while the device walks: `MapYawInitializer` (internal) is a closed-form weighted
2D rigid fit between the position fixes and the inertial positions at their times, which returns the
translation, the yaw and their first-order standard deviations. `HeadingAidingSettings` configures when
that coarse alignment is accepted (walked distance and predicted yaw uncertainty) and how the heading is
corrected afterwards, and `HeadingAidingState` (`UNALIGNED`, `ALIGNED`, `LOST`) reports whether the
alignment is known and whether position fixes are still arriving. `LocalPoseProcessor` and
`LocalPoseEstimator` run it when they are given a `HeadingAidingSettings`: a built-in updater feeds the
position fixes to the fit and, once aligned, applies them as position updates of the pose filter that also
correct the heading. In simulation the heading in the map is then known to about 16 degrees after a minute
of walking with fixes of 4 m, about twice the information bound of those fixes; nothing is measured on a
device.

# Package com.irurueta.android.navigation.inertial.processors.filters

Smoothing filters applied to a triad of sensor measurements, such as the accelerometer samples
that are low-pass filtered to obtain gravity. `AveragingFilter` measures the interval between
consecutive timestamps on every sample, so the amount of smoothing is set by a time constant in
seconds and does not depend on the sensor rate. `LowPassAveragingFilter` is a first order IIR
low-pass filter (`y[k] = b · y[k-1] + (1 - b) · x[k]`, `b = τ / (τ + dt)`), `MeanAveragingFilter`
is a moving average over a window of about one time constant, and `MedianAveragingFilter` is a
moving median over the same window, which rejects isolated spikes.

See the "Leveling and geomagnetic attitude" page (`leveling.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.uncertainty

Value classes and helpers that turn the covariance of an estimator into error margins. `AttitudeCovariance`
holds an attitude quaternion with the 3x3 covariance of its small rotation error (full angle, in the body or
NED frame) and derives the quaternion, Euler angle and rotation vector covariances with first-order Jacobians.
`PositionCovariance` holds a 3x3 position covariance in the local NED, published pose, ECEF or geodetic frame
and builds the error ellipse and ellipsoid on request. `ConfidenceFactor` converts a confidence level into the
per-axis (normal) or joint (chi-square) standard deviation factor, and `CovarianceTransforms` has the
allocation-free `J Σ Jᵀ` propagation and the frame Jacobians. Everything is pure code with no sensor access,
and the instances are reused so nothing is allocated per sample (the Euler angles and rotation vector conversions
allocate inside irurueta-geometry, so their margin getters are meant for display rate).

See the "Uncertainty of attitude and position" page (`uncertainty.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.pose

Pose processors that estimate position and orientation (6DoF) from IMU measurements, plus the
`zupt` sub-package with the ZUPT (Zero Velocity Update) detector that scores how likely the device
is to be at rest.

`LocalPoseProcessor` is a pure strapdown mechanisation that does not estimate attitude itself: the
caller injects the body-to-navigation attitude of every sample (for example from an attitude
processor or the Android rotation vector) and the processor only integrates the accelerometer
into velocity and position in a local NED frame fixed at the first sample, exposing the pose in an
ENU start frame with its heading removed. When an initial location is configured, the absolute NED
and ECEF frames are derived from the local state. It has no sensor access, so it can be tested with
synthetic trajectories. Without a filter, position drifts within seconds; with `PoseFilterSettings`
it runs the error-state filter below and applies zero-velocity updates while the stationarity
detector reports the device at rest, which bounds the drift only during those rests.
With `ExternalMeasurementSettings` it also keeps a short history of its states, so that
`getMapPositionAt` gives the map position at a past timestamp, a snapshot of the current estimate
rather than a replay of what was reported then.

`PoseErrorStateKalmanFilter` is the covariance part of a 15-state error-state (indirect) Kalman
filter that tracks how uncertain the strapdown solution is: attitude, velocity, position and the
accelerometer and gyroscope biases. It propagates the error covariance over every IMU interval
with the system noise of Groves eq. 14.82 and applies zero-velocity and zero position-displacement
updates and a walking-frame horizontal velocity update (`updateHorizontalVelocity`, with the normalised
innovation statistic `horizontalVelocityInnovationStatistic` for gating) that corrects only the velocity and
position along and across the walking direction, returning the estimated errors for the caller to feed back
into the nominal state. Its noise and initial uncertainty values are held by `PoseFilterSettings`, a plain
data holder with defaults for a consumer-grade phone IMU. The filter is experimental and has not
been validated on a device. Optionally it carries augmented states (clones of the position at two marked
instants and a path length state), which give the covariance of the distance and of the path length between
marked points without altering the 15 states (`FilterAugmentation`, internal).

See the "Pose mechanisation" page (`pose-mechanisation.adoc`) and "Pose error-state Kalman filter" page (`pose-error-state-filter.adoc`) of the documentation site.

`LocalPoseProcessor` also accepts position fixes in geodetic or ECEF coordinates and reports the current and a past
position in them with its covariance (`getGlobalPosition`, `getGlobalPositionAt`), through a geo-referenced map that
the first fix can create when heading aiding is used.

When the local frame is re-anchored, `PoseErrorStateKalmanFilter.rotateFrame` turns the covariance, the clones of the distance
augmentation and the range offset states with the rotation of the new frame (`FrameRotation.kt`, `rotateTriple`), so the
covariance stays consistent with the moved origin without a new initialisation.

The gate and the counters of the position fixes can differ per profile: `PositionFixProfileSettings` overrides the gate confidence and action, the re-initialisation count, the noise inflation and the minimum interval of the fixes of one profile (element `k - 1` of `PoseFilterSettings.positionFixProfiles` for profile `k >= 1`, profile 0 keeps the values of `PoseFilterSettings`). `PositionFixCounts` is a reusable result that reports, for one profile, how many fixes were applied, skipped, rejected, inflated and how many re-initialisations they triggered. Nothing is measured on a device.

# Package com.irurueta.android.navigation.inertial.processors.pose.pdr

Pedestrian dead reckoning helpers that describe the walk of a person from the accelerometer, with no
sensor access. `StepDetector` band-pass filters the norm of the specific force and reports one step per
accepted peak, with its duration, the variance of the force over the step and the peak height.
`StepLengthModel` (configured by `StepLengthSettings`) gives the length of a step from its duration,
the force variance and the slope of the path, and `PedestrianCalibrator` estimates its constant term and the
boresight angle (`BoresightSettings`, from the device heading to the walking direction) from position
fixes. `ActivityClassifier` tells walking from rest and from handheld motion.
`PedestrianSettings` groups the settings of all of them and the noise, gate and minimum speed of the
update. The walking direction and the step lengths they produce are the inputs of the walking-frame
horizontal velocity pseudo-measurement per step (`PoseErrorStateKalmanFilter.updateHorizontalVelocity`). When the origin of the map moves, `PedestrianCalibrator.transform` re-expresses the mean position of its fixes in the
new frame so that the calibration keeps what was learnt.

# Package com.irurueta.android.navigation.inertial.processors.pose.zupt

Zero velocity update (ZUPT) detection. `StationarityDetector` decides, from a moving time window of
accelerometer and gyroscope samples, whether the device is at rest. It computes four statistics
(the specific force magnitude error, the accelerometer variance, the gyroscope mean and the
gyroscope variance), divides each by its threshold derived from the sensor noise, and applies a
hysteresis and a minimum dwell time. It returns a confidence in `[0, 1]` that the pose processors
use to scale the zero-velocity measurement noise. `StationarityDetectorSettings` holds the window,
the thresholds and the noise values, with defaults for a consumer-grade phone IMU or values built
from noise estimations made at rest. Its gyroscope-variance threshold includes a tremor tolerance
(`gyroscopeTremorTolerance`), so that a device held still in a hand is still detected at rest.

See the "Stationarity detection and zero updates" page (`stationarity-zero-updates.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.estimators.attitude

Attitude estimators that connect a sensor collector to an attitude processor and expose listeners.
`RelativeGyroscopeAttitudeEstimator` estimates the attitude relative to the start attitude by
integrating only gyroscope samples, using the Euler or Runge-Kutta step scheme of
`RelativeGyroscopeAttitudeProcessor`. Heading is arbitrary and error grows with time, since no
gravity or magnetic reference is used.
`LevelingEstimator` estimates only roll and pitch from the gravity direction, using the accelerometer
or the system gravity sensor. `GeomagneticAttitudeEstimator` adds the yaw angle obtained from the
magnetometer to that leveling, without using the gyroscope. `ComplementaryAttitudeEstimator`
integrates the gyroscope and corrects its drift with the gravity direction (tilt) and, optionally,
with the magnetometer (heading), using time constants configured in seconds. `KalmanAbsoluteAttitudeEstimator` runs the
error-state Kalman filter of `KalmanAbsoluteAttitudeProcessor`, absolute with the magnetometer and
relative without it, and also publishes the estimated gyroscope and accelerometer biases.

See the "Attitude estimators" page (`attitude-estimators.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.estimators.pose

One pose estimator that connects sensor collectors to the pose processor and exposes listeners
notified with each new pose. `LocalPoseEstimator` estimates the 6DoF pose relative to the start in
a gravity-aligned local frame, feeding `LocalPoseProcessor`. It selects its attitude source
(`AttitudeSource`: Android rotation vector, complementary or Kalman filter) and produces a new pose
for every sample that has an attitude. Its `poseFilterSettings` parameter enables the error-state
filter and the zero-velocity updates by default; `null` runs the plain mechanisation.

See the "Pose estimators" page (`pose-estimators.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.calibration

Result types of the sensor calibration. `CalibrationResult` is an immutable value that holds the
optional accelerometer, gyroscope and magnetometer calibrations, the time and temperature at which
they were computed and the measured sensor noise profile, all in the body frame and SI units. The
accelerometer, gyroscope and magnetometer calibrations are plain value classes with their bias
vectors (accelerometer and gyroscope) or hard iron vector (magnetometer) and scale and cross-coupling
matrices, given and returned as copied 3x3 `Matrix` instances and saved as 9 row-major values. A result can be saved to and restored from a flat
`Properties` text format with a version key, which round trips every double exactly. Blocks that
were not calibrated are `null`.

The package also holds the calibrators. The `StaticInterval*Calibrator` classes collect sensor
measurements while the device is alternately held still and moved, turn every static interval (or
the sequence between two of them, for the gyroscope) into a calibration measurement and, once
enough are available, solve the bias (or hard iron) and the scale and cross-coupling matrix with
the solvers of `irurueta-navigation-inertial`. `SingleSensorStaticIntervalAccelerometerCalibrator`
and `SingleSensorStaticIntervalMagnetometerCalibrator` use one sensor only; the others detect the
intervals with the accelerometer and calibrate the accelerometer, the gyroscope, the magnetometer
or a combination of them. Measurements are converted from the device ENU frame to NED.
`BackgroundSolvingCalibrator` and `CalibrationSolveDispatcher` run the solve on a background
executor and notify its outcome on a callback handler, with only one solve in progress.
`InitialBiasSeeder` seeds the initial bias from the bias reported by Android, and
`CalibratorErrorReason` tells why a calibration failed.

See the "Calibrators" page (`calibrators.adoc`) and "Calibration" page (`calibration.adoc`) and "Applying a calibration" page (`calibration-application.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.calibration.builder

Builders used internally by the calibrators to choose and configure the solver of
`irurueta-navigation-inertial` that matches the available inputs. `InternalAccelerometerCalibratorBuilder`
chooses between a known position and a known gravity norm, `InternalMagnetometerCalibratorBuilder`
between a known position and instant and a known magnetic flux density norm, and
`InternalGyroscopeCalibratorBuilder` configures the gyroscope solver, which needs the accelerometer
bias and cross-coupling matrix; each one has a variant where the initial bias (or hard iron) is
taken as ground truth and is not estimated. When a robust method is set (RANSAC, MSAC, PROSAC,
LMedS or PROMedS) the robust variant of the solver is built, with its threshold derived from the
base noise level. The builders are used at configuration time, when a calibrator is about to
solve, never per sensor sample.

See the "Calibrators" page (`calibrators.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.calibration.intervals

Detection of static and dynamic intervals. An `IntervalDetector` (`AccelerometerIntervalDetector`,
`GyroscopeIntervalDetector`, `MagnetometerIntervalDetector`) first measures the noise of its sensor
while the device is kept still (the base noise level, a variance in the squared unit of the
sensor), and then compares a windowed variance of the measurements with a threshold that is a
multiple of that level to report when the device starts and stops moving. `Status` is the state of
the detector and `ErrorReason` tells why a detection failed (sudden motion during initialization or
an unreliable sensor).

See the "Static interval detection" page (`static-interval-detection.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.calibration.intervals.measurements

Generators of calibration measurements from the detected intervals. Intervals are always detected
with the accelerometer. Each static interval produces one accelerometer measurement (the average
specific force and its standard deviation) or one magnetometer measurement, and the gyroscope
samples of the dynamic interval between two static ones produce one gyroscope sequence. The
`*MeasurementGenerator` classes connect a sensor collector to the matching
`*MeasurementGeneratorProcessor`, which holds the logic without sensor access so that it can be
tested with synthetic data. Measurements are converted from the device ENU frame to NED.

See the "Static interval detection" page (`static-interval-detection.adoc`) and "Calibrators" page (`calibrators.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.calibration.noise

Noise measurement of the sensors with the device at rest. `SensorNoiseProfile` holds, for the
accelerometer, gyroscope and magnetometer, the standard deviation of one sample and the white-noise
power spectral density (`S = σ² τ_i`), each optional. It converts that noise into the settings of
the pose filter (`PoseFilterSettings`), the stationarity detector (`StationarityDetectorSettings`)
and the Kalman attitude processor (`KalmanNoiseParameters`), keeping the default of the target when
a value is missing or invalid. `fromEstimators` builds a profile from the finished accumulated
noise estimators of each sensor, ignoring those without a reliable result. The estimators and
processors of this package accumulate the samples taken at rest and compute these statistics.
Noise measured at rest excludes vibration and hand tremor, so the converted settings may need to be
enlarged when the filters are overconfident.

See the "Noise estimation" page (`noise-estimation.adoc`) of the documentation site.

# Package com.irurueta.android.navigation.inertial.processors.correction

Systematic error correction of raw sensor samples. `MeasurementCorrector` removes the bias, scale
factor and cross-coupling of the accelerometer, the bias and g-dependent bias of the gyroscope, and
the hard iron and soft iron of the magnetometer, following the error models of Groves sections 4.4.1
to 4.4.3. Its parameters are set with setters from any source, such as a calibration result, and
each correction converts the sample to SI units, applies the inverse of the stored matrices in
closed form and writes the result in the unit of the output triad, without allocating. It is
independent of how the parameters were obtained and is not thread safe.

See the "Applying a calibration" page (`calibration-application.adoc`) of the documentation site.
