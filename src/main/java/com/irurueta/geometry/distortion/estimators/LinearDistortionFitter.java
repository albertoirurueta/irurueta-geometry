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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.distortion.DistortionKind;

/**
 * Fitter of the models whose distortion is linear in their parameters. Each point gives two rows (one per
 * coordinate), which each model builds in {@link #fillRows(double, double, double, double, double[], double[])}.
 * Rows and right hand sides are multiplied by the weight of the point, and the system is solved with
 * {@link DistortionLinearSolver}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-linear.html">Distortion estimators: linear fits</a>.
 */
abstract class LinearDistortionFitter extends DistortionFitter {

    /**
     * Kind of distortion.
     */
    private final DistortionKind kind;

    /**
     * Minimum number of points.
     */
    private final int minNumberOfPoints;

    /**
     * Constructor.
     *
     * @param kind              kind of distortion.
     * @param minNumberOfPoints minimum number of points.
     */
    LinearDistortionFitter(final DistortionKind kind, final int minNumberOfPoints) {
        this.kind = kind;
        this.minNumberOfPoints = minNumberOfPoints;
    }

    @Override
    DistortionKind getKind() {
        return kind;
    }

    @Override
    int getMinNumberOfPoints() {
        return minNumberOfPoints;
    }

    @Override
    double[] fit(final double[] ux, final double[] uy, final double[] dx, final double[] dy, final double[] weights,
                 final int n) throws DistortionEstimatorException {
        if (n < minNumberOfPoints) {
            throw new DistortionEstimatorException("At least " + minNumberOfPoints + " points are required");
        }

        final var numParams = kind.getNumParameters();
        final var rows = new double[2 * numParams];
        final var target = new double[2];
        final var b = new double[2 * n];
        try {
            final var a = new Matrix(2 * n, numParams);
            for (var i = 0; i < n; i++) {
                final var weight = weights != null ? weights[i] : 1.0;
                if (weight == 0.0) {
                    // points with zero weight give rows of zeros
                    continue;
                }

                fillRows(ux[i], uy[i], dx[i], dy[i], rows, target);
                for (var j = 0; j < numParams; j++) {
                    a.setElementAt(2 * i, j, weight * rows[j]);
                    a.setElementAt(2 * i + 1, j, weight * rows[numParams + j]);
                }
                b[2 * i] = weight * target[0];
                b[2 * i + 1] = weight * target[1];
            }

            return DistortionLinearSolver.solve(a, b);
        } catch (final AlgebraException e) {
            throw new DistortionEstimatorException(e);
        }
    }

    /**
     * Builds the two rows of a point, and their right hand sides, without weights.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param dx     x coordinate of the distorted point.
     * @param dy     y coordinate of the distorted point.
     * @param rows   array where the row of the x coordinate is stored at the first positions, followed by the row of
     *               the y coordinate. Its length is twice the number of parameters.
     * @param target array of 2 elements where the right hand sides of both rows are stored.
     */
    abstract void fillRows(double x, double y, double dx, double dy, double[] rows,
                           double[] target);
}
