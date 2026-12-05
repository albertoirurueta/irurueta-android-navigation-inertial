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

import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import java.io.File
import java.io.IOException

/**
 * Saves and restores one [CalibrationResult] in a file of the app storage.
 *
 * The file is written to a temporary sibling first and then renamed, so a failure never leaves a
 * truncated result behind.
 *
 * @property file file where the result is stored.
 */
class CalibrationResultStore(val file: File) {

    /**
     * True when a result file exists.
     */
    val exists: Boolean
        get() = file.isFile

    /**
     * Saves a result, replacing the previous one.
     *
     * @param result result to save.
     * @throws IOException if the file cannot be written.
     */
    @Throws(IOException::class)
    fun save(result: CalibrationResult) {
        file.parentFile?.mkdirs()
        val temporary = File(file.parentFile, file.name + ".tmp")
        temporary.outputStream().use { result.save(it) }
        if (!temporary.renameTo(file)) {
            temporary.delete()
            throw IOException("Cannot replace ${file.name}")
        }
    }

    /**
     * Restores the saved result.
     *
     * @return the saved result, or null when nothing has been saved.
     * @throws IOException if the file cannot be read.
     * @throws IllegalArgumentException if the file content is not a valid result.
     */
    @Throws(IOException::class, IllegalArgumentException::class)
    fun restore(): CalibrationResult? {
        if (!file.isFile) {
            return null
        }
        return file.inputStream().use { CalibrationResult.load(it) }
    }

    /**
     * Deletes the saved result, if any.
     */
    fun clear() {
        file.delete()
    }
}
