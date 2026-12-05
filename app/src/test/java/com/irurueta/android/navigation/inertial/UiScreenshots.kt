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

import android.graphics.Bitmap
import android.graphics.Canvas
import android.view.View
import java.io.File

/**
 * Writes UI test captures under `.ui-screenshots/<kind>/<Id>/<state>--<direction>--<theme>.png` in
 * the repository root (override with the `UI_SCREENSHOTS_DIR` environment variable).
 */
object UiScreenshots {

    private fun root(): File {
        val env = System.getenv("UI_SCREENSHOTS_DIR")
        if (!env.isNullOrBlank()) return File(env)
        // unit tests run with the module directory as working directory
        return File(File(System.getProperty("user.dir")).parentFile, ".ui-screenshots")
    }

    /**
     * Captures a node as a PNG.
     *
     * @param view view to capture (usually the activity decor view).
     * @param kind `component`, `screen` or `flow`.
     * @param id component or screen type name.
     * @param state kebab-case visual state.
     * @param direction `ltr` or `rtl`.
     * @param theme `light` or `dark`.
     * @param extra optional kebab-case suffix segments appended after the theme.
     * @return written file.
     */
    fun capture(
        view: View,
        kind: String,
        id: String,
        state: String,
        direction: String,
        theme: String,
        vararg extra: String
    ): File {
        val dir = File(root(), "$kind/$id").apply { mkdirs() }
        val name = (listOf(state, direction, theme) + extra).joinToString("--")
        val file = File(dir, "$name.png")
        // Robolectric native graphics: draw the view hierarchy into a bitmap
        val width = view.width.coerceAtLeast(1)
        val height = view.height.coerceAtLeast(1)
        val bitmap = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888)
        view.draw(Canvas(bitmap))
        file.outputStream().use { bitmap.compress(Bitmap.CompressFormat.PNG, 100, it) }
        return file
    }
}
