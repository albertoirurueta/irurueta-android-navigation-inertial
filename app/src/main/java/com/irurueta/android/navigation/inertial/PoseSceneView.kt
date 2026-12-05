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

import android.content.Context
import android.opengl.GLSurfaceView
import android.util.AttributeSet
import com.irurueta.android.navigation.inertial.app.R

/**
 * View that draws the world-fixed scene of the 6DoF screen (a floor grid and cubes) with
 * OpenGL ES 2.0.
 *
 * It is a [GLSurfaceView] with a [PoseSceneRenderer]: the view owns the surface and the GL thread,
 * the renderer draws. The scene is defined in the start frame of the pose estimator and is seen
 * through the view matrix of the current device pose (see [PoseSceneState] and
 * [PoseSceneRenderer] for the frames and the `MVP = P · V · M` chain), so it appears fixed in the
 * world while the device moves.
 *
 * **Rendering** is continuous ([GLSurfaceView.RENDERMODE_CONTINUOUSLY]): every display frame draws
 * the latest snapshot published with [setState], so the pose rate and the frame rate are
 * decoupled and no render request is needed per pose.
 *
 * **Threading.** [setState] may be called from any thread; the snapshot reaches the GL thread as
 * a single atomic reference swap, so no frame mixes two poses.
 *
 * **Lifecycle.** As any [GLSurfaceView], the host must forward `onPause()` and `onResume()` so the
 * GL thread stops while the screen is not visible.
 *
 * **Accessibility.** The view is a picture without text, so it carries a content description
 * (`R.string.pose_scene_description`).
 *
 * @param context context of the view.
 * @param attrs attributes set in the XML layout, or `null` when the view is created from code.
 */
internal class PoseSceneView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : GLSurfaceView(context, attrs) {

    /**
     * Renderer that draws the scene on the GL thread of this view.
     */
    private val sceneRenderer = PoseSceneRenderer()

    init {
        setEGLContextClientVersion(GL_ES_VERSION)
        setRenderer(sceneRenderer)
        renderMode = RENDERMODE_CONTINUOUSLY
        contentDescription = context.getString(R.string.pose_scene_description)
    }

    /**
     * Publishes the snapshot to be drawn from the next frame on. May be called from any thread.
     *
     * @param state snapshot of the view matrix, cube centres and floor height, which must not be
     * modified afterwards, or `null` to draw an empty scene.
     */
    fun setState(state: PoseSceneState?) {
        sceneRenderer.setState(state)
    }

    private companion object {

        /**
         * Major version of OpenGL ES requested for the context of this view.
         */
        const val GL_ES_VERSION = 2
    }
}
