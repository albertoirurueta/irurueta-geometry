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
import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.LockedException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NoConvergenceException;
import com.irurueta.algebra.NotReadyException;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link NullSpaceHelper}.
 */
class NullSpaceHelperTest {

    /**
     * Maximum residual allowed for a null vector of a matrix having rows of unit norm.
     */
    private static final double MAX_RESIDUAL = 1e-14;

    /**
     * Allowed error on the norm of a unit vector.
     */
    private static final double NORM_ERROR = 1e-14;

    /**
     * Tight tolerance expected to be used by the decomposition.
     */
    private static final double TIGHT_EPS = 4.0 * Math.ulp(1.0);

    /**
     * Seed of the random matrices.
     */
    private static final long SEED = 159L;

    /**
     * Number of random matrices of each size.
     */
    private static final int TIMES = 10000;

    /**
     * Maximum absolute value of the elements of random matrices.
     */
    private static final double MAX_VALUE = 100.0;

    /**
     * Difference between two almost coincident rows.
     */
    private static final double SMALL_DIFFERENCE = 1e-8;

    /**
     * Rows of a 2x3 matrix whose null vector is inaccurate with the default tolerance.
     */
    private static final double[][] INACCURATE_2X3 = {
            {-70.94727598365513, 95.44508293227034, 72.25263791929243},
            {8.981737674628064, -86.50508930865341, -33.88102749379031}
    };

    /**
     * Rows of a 3x4 matrix whose null vector is inaccurate with the default tolerance.
     */
    private static final double[][] INACCURATE_3X4 = {
            {1.1735467392993257, -14.783502068869751, 89.08350332062477, -23.895201790605626},
            {-51.44406720780572, -65.2788009605445, -91.09332164464658, 23.265212821652767},
            {81.24355264044942, 77.25833247153696, -71.13248404836688, 69.63436316001506}
    };

    /**
     * Rows of a 2x3 matrix of rank 2 whose smallest singular value, which should be zero, is slightly above the
     * rank threshold when it is decomposed with the default tolerance.
     */
    private static final double[][] RANK_3_WITH_DEFAULT_TOLERANCE_2X3 = {
            {-48.888786498382665, -22.289635549553637, 95.14345203272771},
            {3.7062853012972, 28.827075234233945, 67.5855609382786}
    };

    /**
     * A 2x3 matrix with inaccurate results for the default tolerance has a small residual.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenTwoRowsAreInaccurateWithDefaultTolerance_returnsAccurateVector() throws AlgebraException {
        final var m = createMatrix(INACCURATE_2X3);
        final var result = new double[m.getColumns()];

        assertTrue(NullSpaceHelper.nullVector(m, result));

        assertNullVector(m, result);
    }

    /**
     * A 3x4 matrix with inaccurate results for the default tolerance has a small residual.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenThreeRowsAreInaccurateWithDefaultTolerance_returnsAccurateVector() throws AlgebraException {
        final var m = createMatrix(INACCURATE_3X4);
        final var result = new double[m.getColumns()];

        assertTrue(NullSpaceHelper.nullVector(m, result));

        assertNullVector(m, result);
    }

    /**
     * Random 2x3 and 3x4 matrices have small residuals.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenMatricesAreRandom_returnsAccurateVectors() throws AlgebraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            for (var rows = 2; rows <= 3; rows++) {
                final var values = new double[rows][rows + 1];
                for (final var row : values) {
                    for (var j = 0; j < row.length; j++) {
                        row[j] = randomizer.nextDouble(-MAX_VALUE, MAX_VALUE);
                    }
                }
                final var m = createMatrix(values);
                final var result = new double[m.getColumns()];

                assertTrue(NullSpaceHelper.nullVector(m, result));

                assertNullVector(m, result);
            }
        }
    }

    /**
     * A 2x3 matrix with proportional rows is rank deficient, and a unit null vector is still returned.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenRowsAreProportional_returnsFalseAndFillsResult() throws AlgebraException {
        final var m = createMatrix(new double[][]{{1.0, 2.0, 3.0}, {2.0, 4.0, 6.0}});
        final var result = new double[m.getColumns()];

        assertFalse(NullSpaceHelper.nullVector(m, result));

        assertNullVector(m, result);
    }

    /**
     * A 3x4 matrix with a row being a combination of the others is rank deficient, and a unit null vector is still
     * returned.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenRowIsCombinationOfTheOthers_returnsFalseAndFillsResult() throws AlgebraException {
        final var m = createMatrix(new double[][]{
                {1.0, 2.0, 3.0, 4.0}, {-5.0, 1.0, 7.0, 2.0}, {-4.0, 3.0, 10.0, 6.0}});
        final var result = new double[m.getColumns()];

        assertFalse(NullSpaceHelper.nullVector(m, result));

        assertNullVector(m, result);
    }

    /**
     * A matrix with rows that are close, but not coincident, has full row rank.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenRowsAreAlmostCoincident_returnsTrue() throws AlgebraException {
        final var m = createMatrix(new double[][]{{1.0, 2.0, 3.0}, {1.0, 2.0, 3.0 + SMALL_DIFFERENCE}});
        final var result = new double[m.getColumns()];

        assertTrue(NullSpaceHelper.nullVector(m, result));

        assertNullVector(m, result);
    }

    /**
     * A matrix of full row rank is not considered rank deficient when the default tolerance has to be used and
     * leaves the singular value that should be zero above the rank threshold.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void nullVector_whenDefaultToleranceGivesRankGreaterThanRows_returnsTrue() throws AlgebraException {
        final var m = createMatrix(RANK_3_WITH_DEFAULT_TOLERANCE_2X3);
        final var decomposer = new TightToleranceFailingDecomposer(m, false);
        final var result = new double[m.getColumns()];

        assertTrue(NullSpaceHelper.nullVector(decomposer, result));

        // the default tolerance was used, and all three singular values are above the threshold
        assertEquals(SingularValueDecomposer.EPS, decomposer.getEps(), 0.0);
        assertEquals(3, decomposer.getRank());
        assertEquals(1.0, norm(result), NORM_ERROR);
    }

    /**
     * The decomposition uses the tight tolerance when it converges.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void decompose_whenTightToleranceConverges_usesTightTolerance() throws AlgebraException {
        final var decomposer = new SingularValueDecomposer(createMatrix(INACCURATE_2X3));

        NullSpaceHelper.decompose(decomposer);

        assertEquals(TIGHT_EPS, decomposer.getEps(), 0.0);
        assertTrue(decomposer.isDecompositionAvailable());
    }

    /**
     * The decomposition is retried with the default tolerance when the tight one does not converge.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void decompose_whenTightToleranceDoesNotConverge_retriesWithDefaultTolerance() throws AlgebraException {
        final var decomposer = new TightToleranceFailingDecomposer(createMatrix(INACCURATE_2X3), false);

        NullSpaceHelper.decompose(decomposer);

        assertEquals(SingularValueDecomposer.EPS, decomposer.getEps(), 0.0);
        assertEquals(2, decomposer.attempts);
        assertTrue(decomposer.isDecompositionAvailable());
    }

    /**
     * The failure is propagated when the default tolerance does not converge either.
     *
     * @throws AlgebraException if the matrix cannot be created or decomposed.
     */
    @Test
    void decompose_whenDefaultToleranceDoesNotConvergeEither_throwsNoConvergenceException() throws AlgebraException {
        final var decomposer = new TightToleranceFailingDecomposer(createMatrix(INACCURATE_2X3), true);

        assertThrows(NoConvergenceException.class, () -> NullSpaceHelper.decompose(decomposer));
        assertEquals(2, decomposer.attempts);
    }

    /**
     * Creates a matrix from its rows, normalizing each of them to have unit norm.
     *
     * @param values rows of the matrix.
     * @return a new matrix.
     * @throws AlgebraException if the matrix cannot be created.
     */
    private static Matrix createMatrix(final double[][] values) throws AlgebraException {
        final var m = new Matrix(values.length, values[0].length);
        for (var i = 0; i < m.getRows(); i++) {
            final var norm = norm(values[i]);
            for (var j = 0; j < m.getColumns(); j++) {
                m.setElementAt(i, j, values[i][j] / norm);
            }
        }
        return m;
    }

    /**
     * Checks that a vector has unit norm and belongs to the null space of a matrix.
     *
     * @param m      matrix.
     * @param vector vector to be checked.
     */
    private static void assertNullVector(final Matrix m, final double[] vector) {
        assertEquals(1.0, norm(vector), NORM_ERROR);
        for (var i = 0; i < m.getRows(); i++) {
            var residual = 0.0;
            for (var j = 0; j < m.getColumns(); j++) {
                residual += m.getElementAt(i, j) * vector[j];
            }
            assertEquals(0.0, residual, MAX_RESIDUAL);
        }
    }

    /**
     * Computes the Euclidean norm of a vector.
     *
     * @param vector a vector.
     * @return its norm.
     */
    private static double norm(final double[] vector) {
        var sum = 0.0;
        for (final var value : vector) {
            sum += value * value;
        }
        return Math.sqrt(sum);
    }

    /**
     * Decomposer that fails to converge whenever its tolerance is tighter than the default one (or always, when
     * configured so), to exercise the retry of {@link NullSpaceHelper#decompose}.
     */
    private static final class TightToleranceFailingDecomposer extends SingularValueDecomposer {

        /**
         * Indicates whether the decomposition fails with any tolerance.
         */
        private final boolean alwaysFail;

        /**
         * Number of attempted decompositions.
         */
        private int attempts;

        /**
         * Constructor.
         *
         * @param inputMatrix matrix to be decomposed.
         * @param alwaysFail  true to fail with any tolerance.
         */
        private TightToleranceFailingDecomposer(final Matrix inputMatrix, final boolean alwaysFail) {
            super(inputMatrix);
            this.alwaysFail = alwaysFail;
        }

        /**
         * Fails or decomposes the input matrix depending on the configured tolerance.
         *
         * @throws NotReadyException   if the decomposer is not ready.
         * @throws LockedException     if the decomposer is locked.
         * @throws DecomposerException if the decomposition fails.
         */
        @Override
        public void decompose() throws NotReadyException, LockedException, DecomposerException {
            attempts++;
            if (alwaysFail || getEps() < SingularValueDecomposer.EPS) {
                throw new NoConvergenceException();
            }
            super.decompose();
        }
    }
}
