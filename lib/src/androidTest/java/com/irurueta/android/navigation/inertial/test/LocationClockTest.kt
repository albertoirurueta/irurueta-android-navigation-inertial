/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.test

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Log
import androidx.test.core.app.ApplicationProvider
import androidx.test.filters.RequiresDevice
import androidx.test.platform.app.InstrumentationRegistry
import androidx.test.rule.GrantPermissionRule
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Rule
import org.junit.Test
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

/**
 * Manual check that [Location.getElapsedRealtimeNanos] is on the clock of [SensorEvent.timestamp].
 *
 * It only runs with the instrumentation argument `clockCheck=true`, so it is skipped in CI. It logs
 * with tag `LocationClockTest`, for several events of each kind, the timestamp of the event and the
 * values of [SystemClock.elapsedRealtimeNanos] and [SystemClock.uptimeMillis] when it is delivered.
 * No coordinates are read or logged.
 *
 * The two clocks of the system (elapsed realtime and uptime) only differ if the device has slept
 * since boot, so the check can only tell them apart in that case; the difference is logged too,
 * and the test is skipped when it is below one minute.
 */
@RequiresDevice
class LocationClockTest {

    @get:Rule
    val permissionRule: GrantPermissionRule = GrantPermissionRule.grant(
        android.Manifest.permission.ACCESS_COARSE_LOCATION,
        android.Manifest.permission.ACCESS_FINE_LOCATION
    )

    @SuppressLint("MissingPermission", "InlinedApi")
    @Test
    fun timestamps_ofSensorsAndLocations_shareTheElapsedRealtimeClock() {
        assumeTrue(
            "true" == InstrumentationRegistry.getArguments().getString(ARGUMENT)
        )

        val context = ApplicationProvider.getApplicationContext<Context>()
        // the test has no visible activity, so it requests locations from the background; the
        // permission exists from API 29 and is only granted when the check really runs
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            InstrumentationRegistry.getInstrumentation().uiAutomation.grantRuntimePermission(
                context.packageName,
                android.Manifest.permission.ACCESS_BACKGROUND_LOCATION
            )
        }
        val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
        val locationManager = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        val sensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        assumeTrue(sensor != null)
        assumeTrue(LocationManager.FUSED_PROVIDER in locationManager.allProviders)
        Log.i(
            TAG,
            "fused provider enabled: " +
                    locationManager.isProviderEnabled(LocationManager.FUSED_PROVIDER)
        )

        val sensorSamples = CopyOnWriteArrayList<Sample>()
        val locationSamples = CopyOnWriteArrayList<Sample>()
        val sensorLatch = CountDownLatch(EVENTS)
        val locationLatch = CountDownLatch(EVENTS)

        val sensorListener = object : SensorEventListener {
            override fun onSensorChanged(event: SensorEvent) {
                if (sensorSamples.size < EVENTS) {
                    sensorSamples.add(Sample(event.timestamp))
                    sensorLatch.countDown()
                }
            }

            override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
                // not used
            }
        }
        val locationListener = LocationListener { location: Location ->
            if (locationSamples.size < EVENTS) {
                locationSamples.add(Sample(location.elapsedRealtimeNanos))
                locationLatch.countDown()
            }
        }

        val thread = HandlerThread(TAG)
        thread.start()
        try {
            sensorManager.registerListener(
                sensorListener,
                sensor,
                SensorManager.SENSOR_DELAY_NORMAL,
                Handler(thread.looper)
            )
            locationManager.requestLocationUpdates(
                LocationManager.FUSED_PROVIDER,
                LOCATION_INTERVAL_MILLIS,
                0.0f,
                locationListener,
                thread.looper
            )
            sensorLatch.await(SENSOR_TIMEOUT_SECONDS, TimeUnit.SECONDS)
            locationLatch.await(LOCATION_TIMEOUT_SECONDS, TimeUnit.SECONDS)
        } finally {
            sensorManager.unregisterListener(sensorListener)
            locationManager.removeUpdates(locationListener)
            thread.quitSafely()
        }

        val sleptMillis =
            SystemClock.elapsedRealtime() - SystemClock.uptimeMillis()
        Log.i(TAG, "elapsedRealtime - uptime: $sleptMillis ms")
        log("sensor", sensorSamples)
        log("location", locationSamples)

        assumeTrue("no sensor events", sensorSamples.isNotEmpty())
        assumeTrue("no locations", locationSamples.isNotEmpty())
        // a timestamp on the uptime clock is only told apart by the assertions below if the
        // device has slept, since boot, for much longer than the largest accepted delay
        assumeTrue(
            "the device has not slept long enough since boot to tell the clocks apart",
            sleptMillis > MIN_SLEPT_MILLIS
        )

        for (sample in sensorSamples + locationSamples) {
            assertTrue(sample.delayNanos >= 0L)
        }
        // the first location can be one the system already had, so it can be older
        for (sample in sensorSamples + locationSamples.drop(1)) {
            assertTrue(sample.delayNanos < MAX_DELAY_NANOS)
        }
    }

    /**
     * Logs the samples of one kind of event.
     *
     * @param kind name of the kind of event.
     * @param samples samples to be logged.
     */
    private fun log(kind: String, samples: List<Sample>) {
        for ((index, sample) in samples.withIndex()) {
            Log.i(
                TAG,
                "$kind[$index] timestamp=${sample.timestampNanos} ns, " +
                        "elapsedRealtimeNanos=${sample.elapsedRealtimeNanos} ns, " +
                        "uptimeMillis=${sample.uptimeMillis} ms, " +
                        "delay=${sample.delayNanos} ns"
            )
        }
    }

    /**
     * Timestamp of an event together with the system clocks when the sample is created, which is
     * when the event is delivered.
     *
     * @property timestampNanos timestamp carried by the event.
     */
    private class Sample(val timestampNanos: Long) {
        /** Elapsed realtime at delivery, in nanoseconds. */
        val elapsedRealtimeNanos = SystemClock.elapsedRealtimeNanos()

        /** Uptime at delivery, in milliseconds. */
        val uptimeMillis = SystemClock.uptimeMillis()

        /** Time from the timestamp of the event to its delivery, in nanoseconds. */
        val delayNanos: Long
            get() = elapsedRealtimeNanos - timestampNanos
    }

    private companion object {
        const val TAG = "LocationClockTest"

        const val ARGUMENT = "clockCheck"

        const val EVENTS = 5

        const val LOCATION_INTERVAL_MILLIS = 1000L

        const val SENSOR_TIMEOUT_SECONDS = 10L

        const val LOCATION_TIMEOUT_SECONDS = 120L

        const val MAX_DELAY_NANOS = 10_000_000_000L

        /** Smallest difference between elapsed realtime and uptime that makes the check valid. */
        const val MIN_SLEPT_MILLIS = 60_000L
    }
}
