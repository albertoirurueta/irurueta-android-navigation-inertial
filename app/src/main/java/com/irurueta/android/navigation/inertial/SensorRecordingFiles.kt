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

import java.io.File
import java.io.IOException

/**
 * Resolves and validates the output file of a sensor recording.
 *
 * Kept free of Android classes so the rules can be unit tested: the name typed by the user is
 * never used as a path, and an existing recording is never overwritten.
 */
object SensorRecordingFiles {

    /**
     * Extension of recording files.
     */
    const val EXTENSION = ".csv"

    /**
     * Resolves the file a recording is written to.
     *
     * @param directory folder holding the recordings, or null when external storage is not
     * available. It is created when missing.
     * @param fileName name typed by the user; the `.csv` extension is appended when missing.
     * @param fallbackName name used when [fileName] is blank.
     * @return a file inside [directory] that does not exist yet.
     * @throws IllegalArgumentException if the name contains a path separator, is `.` or `..`, or
     * contains control characters.
     * @throws IOException if the folder is not available or cannot be created, or the file
     * already exists.
     */
    @Throws(IOException::class)
    fun resolve(directory: File?, fileName: String, fallbackName: String): File {
        val trimmed = fileName.trim().ifEmpty { fallbackName }
        val base = trimmed.removeSuffix(EXTENSION)
        require(base.isNotEmpty() && base != "." && base != "..") { "Invalid file name" }
        require(base.none { it == '/' || it == '\\' || it.isISOControl() }) {
            "File name must not contain path separators"
        }
        if (directory == null) {
            throw IOException("Storage is not available")
        }
        if (!directory.isDirectory && !directory.mkdirs()) {
            throw IOException("Cannot create ${directory.path}")
        }
        val file = File(directory, base + EXTENSION)
        if (file.exists()) {
            throw IOException("${file.name} already exists")
        }
        return file
    }
}
