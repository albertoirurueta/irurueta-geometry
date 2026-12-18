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
package com.irurueta.geometry.distortion.estimators;

/**
 * Defines types of lens distortion estimators depending on their implementation.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
public enum DistortionEstimatorType {
    /**
     * Distortion estimator using LMSE (the Least Mean Square Error) solutions, where all the points have the same
     * weight.
     */
    LMSE_DISTORTION_ESTIMATOR,

    /**
     * Distortion estimator using weighted samples.
     */
    WEIGHTED_DISTORTION_ESTIMATOR
}
