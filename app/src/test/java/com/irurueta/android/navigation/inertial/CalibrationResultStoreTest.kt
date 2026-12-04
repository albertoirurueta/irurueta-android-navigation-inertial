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

import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.io.IOException

/**
 * Tests of [CalibrationResultStore].
 */
class CalibrationResultStoreTest {

    @get:Rule
    val folder = TemporaryFolder()

    private val result = CalibrationResult(
        accelerometer = AccelerometerCalibration(0.01, -0.02, 0.03),
        timestampMillis = 1234L,
        temperatureCelsius = 30.5
    )

    @Test
    fun restore_withoutSavedResult_returnsNull() {
        val store = CalibrationResultStore(File(folder.root, "none/result.properties"))

        assertFalse(store.exists)
        assertNull(store.restore())
    }

    @Test
    fun saveAndRestore_isLossless_andCreatesFolders() {
        val store = CalibrationResultStore(File(folder.root, "nested/dir/result.properties"))

        store.save(result)
        val restored = store.restore()

        assertTrue(store.exists)
        assertEquals(result, restored)
        assertFalse(File(folder.root, "nested/dir/result.properties.tmp").exists())
    }

    @Test
    fun save_replacesPreviousResult() {
        val store = CalibrationResultStore(File(folder.root, "result.properties"))
        store.save(result)

        store.save(result.copy(timestampMillis = 99L))

        assertEquals(99L, store.restore()?.timestampMillis)
    }

    @Test
    fun restore_withCorruptFile_throwsIllegalArgument() {
        val file = File(folder.root, "result.properties")
        file.writeText("version=999\n")
        val store = CalibrationResultStore(file)

        try {
            store.restore()
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            assertNotNull(expected.message)
        }
    }

    @Test
    fun save_whenFolderCannotBeCreated_throwsIOException() {
        val blocker = folder.newFile("blocker")
        val store = CalibrationResultStore(File(blocker, "result.properties"))

        try {
            store.save(result)
            fail("expected IOException")
        } catch (expected: IOException) {
            // expected
        }
    }

    @Test
    fun clear_removesSavedResult() {
        val store = CalibrationResultStore(File(folder.root, "result.properties"))
        store.save(result)

        store.clear()

        assertFalse(store.exists)
    }
}
