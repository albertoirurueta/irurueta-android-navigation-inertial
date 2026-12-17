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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.io.IOException

class SensorRecordingFilesTest {

    @get:Rule
    val folder = TemporaryFolder()

    @Test
    fun resolve_appendsExtensionAndCreatesDirectory() {
        val dir = File(folder.root, "recordings")

        val file = SensorRecordingFiles.resolve(dir, " run1 ", "fallback.csv")

        assertTrue(dir.isDirectory)
        assertEquals(File(dir, "run1.csv"), file)
        assertEquals(
            File(dir, "run2.csv"), SensorRecordingFiles.resolve(dir, "run2.csv", "fallback.csv")
        )
    }

    @Test
    fun resolve_withSuffix_addsItBeforeTheExtensionOnce() {
        val suffix = SensorRecordingFiles.FUSED_SUFFIX

        assertEquals(
            File(folder.root, "run1_fused.csv"),
            SensorRecordingFiles.resolve(folder.root, "run1", "fallback", suffix)
        )
        assertEquals(
            File(folder.root, "run2_fused.csv"),
            SensorRecordingFiles.resolve(folder.root, "run2_fused.csv", "fallback", suffix)
        )
        assertEquals(
            File(folder.root, "fallback_fused.csv"),
            SensorRecordingFiles.resolve(folder.root, " ", "fallback", suffix)
        )
    }

    @Test
    fun resolve_withInvalidSuffix_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            SensorRecordingFiles.resolve(folder.root, "run1", "fallback", "/x")
        }
    }

    @Test
    fun resolve_withSuffix_whenFileExists_throwsIOException() {
        folder.newFile("run1_fused.csv")

        assertThrows(IOException::class.java) {
            SensorRecordingFiles.resolve(folder.root, "run1", "fallback", "_fused")
        }
    }

    @Test
    fun resolve_whenBlank_usesFallback() {
        assertEquals(
            File(folder.root, "fallback.csv"),
            SensorRecordingFiles.resolve(folder.root, "  ", "fallback.csv")
        )
    }

    @Test
    fun resolve_whenNameIsAPath_throwsIllegalArgumentException() {
        for (name in listOf("run/1", "..", "../x", "a\\b", ".", ".csv", "a\nb")) {
            assertThrows(name, IllegalArgumentException::class.java) {
                SensorRecordingFiles.resolve(folder.root, name, "fallback.csv")
            }
        }
    }

    @Test
    fun resolve_whenFileExists_throwsIOExceptionAndKeepsIt() {
        val existing = folder.newFile("run1.csv").apply { writeText("data") }

        assertThrows(IOException::class.java) {
            SensorRecordingFiles.resolve(folder.root, "run1", "fallback.csv")
        }
        assertEquals("data", existing.readText())
    }

    @Test
    fun resolve_whenDirectoryIsNullOrCannotBeCreated_throwsIOException() {
        assertThrows(IOException::class.java) {
            SensorRecordingFiles.resolve(null, "run1", "fallback.csv")
        }
        val blocker = folder.newFile("blocker")
        assertThrows(IOException::class.java) {
            SensorRecordingFiles.resolve(File(blocker, "recordings"), "run1", "fallback.csv")
        }
    }
}
