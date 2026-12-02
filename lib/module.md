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

# Package com.irurueta.android.navigation.inertial.collectors.measurements

Sensor measurement types populated from Android sensor events. Each measurement holds the
values reported by the sensor in the device frame together with timestamp, accuracy, sensor type
and coordinate system, and offers conversions to the ENU and NED coordinate systems and to
triad or norm representations. Uncalibrated sensor types additionally expose the estimated bias
(accelerometer and gyroscope) or hard iron offset (magnetometer), which is subtracted by the
triad and norm converters since Android defines uncalibrated = calibrated + bias.

# Package com.irurueta.android.navigation.inertial.collectors.converters

Stateless converters used by the sensor measurements. They convert measurements into
`AccelerationTriad`, `AngularSpeedTriad` and `MagneticFluxDensityTriad` values from the
irurueta navigation libraries, compute their norm, and change the coordinate system between
ENU and NED. Each sensor has a triad converter and a norm converter, each offering a
bias-compensated conversion and a raw conversion where applicable.

# Package com.irurueta.android.navigation.inertial

Shared helpers used across the library. `QuaternionHelper` computes the normalized dot product,
squared norm and norm of quaternions, which the attitude processors use to detect divergence
between the gyroscope-based relative attitude and the leveling attitude.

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

# Package com.irurueta.android.navigation.inertial.processors.pose

Pose processors that estimate position and orientation (6DoF) from synced IMU measurements. Each
processor first estimates attitude and then uses the accelerometer, gyroscope and, when available,
ZUPT (Zero Velocity Update) scores to update velocity and position. `BaseLocalPoseProcessor`,
`BaseECEFAbsolutePoseProcessor` and `BaseRelativePoseProcessor` hold the navigation equations for
local plane (NED), ECEF absolute and relative navigation. The `BaseFused*PoseProcessor` classes
obtain attitude from a `ComplementaryAttitudeProcessor` that fuses gravity or accelerometer with
gyroscope (and magnetometer for absolute poses). Concrete processors (`FusedLocalPoseProcessor`,
`FusedECEFAbsolutePoseProcessor` and `FusedRelativePoseProcessor`) accept either gravity or
accelerometer based synced measurements. Position
drifts within seconds without external references, so these processors are intended for short-term
estimation.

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
with the magnetometer (heading), using time constants configured in seconds.

# Package com.irurueta.android.navigation.inertial.estimators.pose

Pose estimators that connect sensor collectors to the pose processors and expose listeners
notified with each new pose. `LocalPoseEstimator` estimates 6DoF pose in local plane (NED)
coordinates, `EcefAbsolutePoseEstimator` estimates absolute pose in ECEF coordinates and
`RelativePoseEstimator` estimates pose relative to the start, from an unknown location. Each
estimator can use the Android system attitude sensor or fuse accelerometer, gravity, gyroscope
and magnetometer sensors. `LocalPoseEstimator` and `EcefAbsolutePoseEstimator` compute the
pose transformation only when requested.
