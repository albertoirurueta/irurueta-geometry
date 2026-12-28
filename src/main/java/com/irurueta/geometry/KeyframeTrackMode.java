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
package com.irurueta.geometry;

/**
 * Mode of a {@link KeyframeTrack}, which determines how values are obtained between keyframes.
 */
public enum KeyframeTrackMode {

    /**
     * Each value is held until the next keyframe.
     */
    STEP,

    /**
     * Components are interpolated linearly between keyframes, and rotations spherically (slerp) through the shortest
     * path.
     */
    LINEAR,

    /**
     * Cubic Hermite: components follow the cubic spline given by the values and tangents of the keyframes.
     */
    HERMITE,

    /**
     * Cubic B&eacute;zier: components follow the B&eacute;zier curve given by the values of the keyframes and two
     * control points per segment.
     */
    BEZIER
}
