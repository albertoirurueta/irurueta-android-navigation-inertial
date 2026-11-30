# Module lib

Android library for inertial navigation using only the phone's IMU sensors (accelerometer,
gyroscope and magnetometer), with no camera. It samples and synchronizes raw sensor events,
converts them into the navigation frame used by the algorithms, and exposes estimators for
device orientation (3DoF) and, experimentally, position and orientation (6DoF).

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
