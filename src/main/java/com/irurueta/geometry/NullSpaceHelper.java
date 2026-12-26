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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NoConvergenceException;
import com.irurueta.algebra.SingularValueDecomposer;

/**
 * Package-private helper to compute the null vector of a matrix with one column more than rows, such as the
 * homogeneous line passing through two points, or the homogeneous plane passing through three points.
 * <p>
 * The null vector is the last column of V in the Singular Value Decomposition of the matrix. The accuracy of that
 * vector is limited by the convergence tolerance of the decomposition: with the default one
 * ({@link SingularValueDecomposer#EPS}, 1e-12), the residual of the null vector can exceed 1e-12, so that for
 * instance a line built from two points might not contain them when checked with the default locus threshold. Hence,
 * a tolerance close to machine precision is used.
 * <p>
 * The tolerance of {@link SingularValueDecomposer} also scales the threshold that it uses to determine the rank of
 * a matrix. So that tightening the tolerance does not change which inputs are considered degenerate (e.g.
 * coincident or colinear points), the rank threshold is computed here using the default tolerance.
 */
final class NullSpaceHelper {

    /**
     * Factor to be multiplied by machine precision to obtain the tight convergence tolerance.
     */
    private static final double EPS_FACTOR = 4.0;

    /**
     * Tight convergence tolerance of the decomposition.
     */
    private static final double TIGHT_EPS = EPS_FACTOR * Math.ulp(1.0);

    /**
     * Factor of the threshold below which a singular value is considered to be zero.
     */
    private static final double RANK_THRESHOLD_FACTOR = 0.5;

    /**
     * Constructor.
     */
    private NullSpaceHelper() {
    }

    /**
     * Computes the unit null vector of a matrix of size rows x (rows + 1).
     * The result is always filled with the last column of V, even if the matrix does not have full row rank, in
     * which case it is just one of the infinitely many unit vectors of the null space.
     *
     * @param m      matrix of size rows x (rows + 1). It is not modified.
     * @param result array of length rows + 1 where the unit null vector will be stored.
     * @return true if the matrix has full row rank, so that the null vector is unique up to its sign, false
     * otherwise.
     * @throws AlgebraException if the matrix cannot be decomposed.
     */
    static boolean nullVector(final Matrix m, final double[] result) throws AlgebraException {
        return nullVector(new SingularValueDecomposer(m), result);
    }

    /**
     * Computes the unit null vector of the input matrix of the provided decomposer, of size rows x (rows + 1).
     * The result is always filled with the last column of V, even if the matrix does not have full row rank.
     *
     * @param decomposer decomposer having the input matrix to be decomposed already set.
     * @param result     array of length rows + 1 where the unit null vector will be stored.
     * @return true if the matrix has full row rank, false otherwise.
     * @throws AlgebraException if the matrix cannot be decomposed.
     */
    static boolean nullVector(final SingularValueDecomposer decomposer, final double[] result)
            throws AlgebraException {
        final var m = decomposer.getInputMatrix();
        final var rows = m.getRows();
        final var cols = m.getColumns();

        decompose(decomposer);

        final var v = decomposer.getV();
        for (var i = 0; i < cols; i++) {
            result[i] = v.getElementAt(i, cols - 1);
        }

        final var maxSingularValue = decomposer.getSingularValues()[0];
        final var threshold = RANK_THRESHOLD_FACTOR * Math.sqrt(rows + cols + 1.0) * maxSingularValue
                * SingularValueDecomposer.EPS;

        // the rank cannot be greater than the number of rows, but when the default tolerance had to be used, the
        // singular value that should be zero can be slightly above the threshold, and such a matrix has full row
        // rank too
        return decomposer.getRank(threshold) >= rows;
    }

    /**
     * Decomposes the input matrix of the provided decomposer with a tight convergence tolerance. If the
     * decomposition does not converge within the maximum number of iterations with that tolerance, it is retried
     * once with the default tolerance ({@link SingularValueDecomposer#EPS}), so that it never fails where it would
     * succeed with the default one.
     *
     * @param decomposer decomposer having the input matrix to be decomposed already set.
     * @throws AlgebraException if the decomposition fails even with the default tolerance.
     */
    static void decompose(final SingularValueDecomposer decomposer) throws AlgebraException {
        decomposer.setEps(TIGHT_EPS);
        try {
            decomposer.decompose();
        } catch (final NoConvergenceException e) {
            decomposer.setEps(SingularValueDecomposer.EPS);
            decomposer.decompose();
        }
    }
}
