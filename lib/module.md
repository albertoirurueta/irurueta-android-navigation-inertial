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

Attitude processors that fuse a gyroscope-based relative attitude with a leveling attitude
estimated from the gravity direction. `BaseLeveledRelativeAttitudeProcessor` integrates
gyroscope delta rotations, interpolates towards leveling with slerp (weighted by a fixed value or
by the current rotation velocity), falls back to the gyroscope when leveling diverges, and resets
to leveling after repeated divergent samples.
