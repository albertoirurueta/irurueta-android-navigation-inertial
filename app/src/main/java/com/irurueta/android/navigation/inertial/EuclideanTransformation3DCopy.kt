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

import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion

/**
 * Creates an independent copy of this transformation.
 *
 * Estimator listeners run on the collector thread and receive instances that are reused by the
 * estimator, so they must be copied before being handed over to the UI thread.
 *
 * TODO: remove this extension function once the irurueta-geometry library provides deep copy
 *  functionality in its entities (e.g. `copyTo` / `copyFrom` methods in
 *  [EuclideanTransformation3D]), and use the library methods at the call sites instead.
 */
internal fun EuclideanTransformation3D.deepCopy(): EuclideanTransformation3D {
    val rotationCopy = Quaternion()
    rotation.toQuaternion(rotationCopy)
    return EuclideanTransformation3D(rotationCopy, translation.copyOf())
}
