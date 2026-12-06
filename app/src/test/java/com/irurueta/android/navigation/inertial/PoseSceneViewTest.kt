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

import android.view.View
import com.irurueta.android.glutils.GLTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.geometry.EuclideanTransformation3D
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment

/**
 * Tests of the configuration of [PoseSceneView]. The view is never attached to a window, so no
 * surface is created and no OpenGL call is made; what it draws cannot be captured under
 * Robolectric, hence there is no screenshot of it.
 */
@RunWith(RobolectricTestRunner::class)
class PoseSceneViewTest {

    @Test
    fun constructor_fromCode_rendersContinuouslyAndIsDescribed() {
        val context = RuntimeEnvironment.getApplication()

        val view = PoseSceneView(context)

        assertEquals(GLTextureView.RENDER_MODE_CONTINUOUSLY, view.renderMode)
        assertEquals(
            context.getString(R.string.pose_scene_description),
            view.contentDescription
        )
        assertEquals(View.VISIBLE, view.visibility)
    }

    @Test
    fun setState_stateAndNull_isAccepted() {
        val view = PoseSceneView(RuntimeEnvironment.getApplication(), null)

        val camera = PoseCamera.createCamera(EuclideanTransformation3D(), 0.0, 1080, 1920)
        view.setState(PoseSceneState(camera, FloatArray(3), -1.2f))
        view.setState(null)

        assertEquals(GLTextureView.RENDER_MODE_CONTINUOUSLY, view.renderMode)
    }
}
