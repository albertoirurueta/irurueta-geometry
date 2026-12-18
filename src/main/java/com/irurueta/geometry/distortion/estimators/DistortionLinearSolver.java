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
import com.irurueta.algebra.EconomyQRDecomposer;
import com.irurueta.algebra.Matrix;

/**
 * Solves the linear systems of the distortion estimators in the least squares sense. It is shared by
 * {@link RadialDistortionEstimator} and by the linear fitters of the other distortion models.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
final class DistortionLinearSolver {

    /**
     * Tolerance to determine whether the linear system is rank deficient. It is relative, because the columns of the
     * system are scaled to have unit norm.
     */
    private static final double RANK_TOLERANCE = 1e-12;

    /**
     * Constructor to prevent instantiation.
     */
    private DistortionLinearSolver() {
    }

    /**
     * Solves a linear system in the least squares sense. Columns are divided by their Euclidean norm to improve
     * conditioning (powers of {@code r^2} can differ by many orders of magnitude, for instance with points expressed
     * in pixels) and coefficients are scaled back afterwards. Scaling columns does not change the solution, whereas
     * scaling rows would change the weight of each point and so the solution.
     *
     * @param aMatrix matrix of the linear system. It is modified by this method.
     * @param b       right hand side of the linear system.
     * @return solution of the system.
     * @throws AlgebraException             if the system cannot be solved, or if it is rank deficient.
     * @throws DistortionEstimatorException if a column has a zero or non-finite norm (e.g. all the points are at the
     *                                      distortion center or all the weights are zero) or a coefficient is not
     *                                      finite.
     */
    static double[] solve(final Matrix aMatrix, final double[] b) throws AlgebraException,
            DistortionEstimatorException {
        final var rows = aMatrix.getRows();
        final var columns = aMatrix.getColumns();
        final var norms = new double[columns];
        for (var j = 0; j < columns; j++) {
            var sum = 0.0;
            for (var i = 0; i < rows; i++) {
                final var value = aMatrix.getElementAt(i, j);
                sum += value * value;
            }
            final var norm = Math.sqrt(sum);
            if (!Double.isFinite(norm) || norm <= 0.0) {
                throw new DistortionEstimatorException("Degenerate system: column " + j
                        + " has a zero or non-finite norm");
            }
            norms[j] = norm;
        }

        for (var j = 0; j < columns; j++) {
            for (var i = 0; i < rows; i++) {
                aMatrix.setElementAt(i, j, aMatrix.getElementAt(i, j) / norms[j]);
            }
        }

        // Utils.solve is not used because it has no tolerance to detect rank deficient systems
        final var decomposer = new EconomyQRDecomposer(aMatrix);
        decomposer.decompose();
        final var params = decomposer.solve(Matrix.newFromArray(b, true), RANK_TOLERANCE).toArray(true);
        for (var j = 0; j < columns; j++) {
            params[j] /= norms[j];
            if (!Double.isFinite(params[j])) {
                throw new DistortionEstimatorException("Non finite coefficient " + j);
            }
        }
        return params;
    }
}
