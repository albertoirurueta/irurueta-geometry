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

import com.irurueta.geometry.distortion.DistortionKind;

/**
 * Finds the parameters of a lens distortion model that best map undistorted points to distorted ones, both
 * expressed in normalised coordinates. It only works with arrays, so that each model adds only its own equations
 * and the estimators do not need to create points while fitting subsets of samples.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
abstract class DistortionFitter {

    /**
     * Constructor.
     */
    DistortionFitter() {
    }

    /**
     * Gets the kind of distortion that is fitted.
     *
     * @return kind of distortion.
     */
    abstract DistortionKind getKind();

    /**
     * Gets the minimum number of points required to fit the model.
     *
     * @return minimum number of points.
     */
    abstract int getMinNumberOfPoints();

    /**
     * Finds the parameters that fit the first {@code n} points. Residuals are multiplied by the weights.
     *
     * @param ux      x coordinates of the undistorted points.
     * @param uy      y coordinates of the undistorted points.
     * @param dx      x coordinates of the distorted points.
     * @param dy      y coordinates of the distorted points.
     * @param weights weights of the points, or null when all of them are 1.
     * @param n       number of points to use.
     * @return parameters of the model.
     * @throws DistortionEstimatorException if there are not enough points, the system is degenerate or a
     *                                      parameter is not finite.
     */
    abstract double[] fit(double[] ux, double[] uy, double[] dx, double[] dy,
                          double[] weights, int n) throws DistortionEstimatorException;
}
