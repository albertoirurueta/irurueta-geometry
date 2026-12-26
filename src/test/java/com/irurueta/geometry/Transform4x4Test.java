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
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.statistics.UniformRandomizer;
import com.sun.management.ThreadMXBean;
import org.junit.jupiter.api.Test;

import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.Executors;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Tests {@link Transform4x4}.
 */
class Transform4x4Test {

    /**
     * Tolerance for {@code double} results.
     */
    private static final double ERROR = 1e-12;

    /**
     * Tolerance for {@code float} results.
     */
    private static final double FLOAT_ERROR = 1e-5;

    /**
     * Number of random cases per test.
     */
    private static final int TIMES = 50;

    /**
     * Offset of operands within arrays.
     */
    private static final int OFFSET = 3;

    /**
     * Offset of results within arrays.
     */
    private static final int RESULT_OFFSET = 5;

    /**
     * Length of arrays holding matrices.
     */
    private static final int LENGTH = 32;

    /**
     * Value used to check that values are not modified.
     */
    private static final double UNTOUCHED = 1234.5;

    /**
     * Number of points used on arrays of points.
     */
    private static final int POINTS = 7;

    /**
     * Number of calls done before measuring allocations.
     */
    private static final int WARM_UP_CALLS = 20000;

    /**
     * Number of calls measured when checking allocated memory.
     */
    private static final int MEASURED_CALLS = 100000;

    /**
     * Number of threads of the concurrency test.
     */
    private static final int THREADS = 4;

    /**
     * Composing gives the same matrix as multiplying translation, rotation and scale matrices.
     */
    @Test
    void compose_whenRandomValues_matchesMatrixProduct() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var translation = embed(randomVector(randomizer, -5.0, 5.0));
            final var rotation = embed(randomQuaternion(randomizer));
            final var scale = embed(randomVector(randomizer, -2.0, 2.0));
            final var result = untouched();

            Transform4x4.compose(translation, OFFSET, rotation, OFFSET, scale, OFFSET, result, RESULT_OFFSET);

            final var expected = composeWithMatrices(Arrays.copyOfRange(translation, OFFSET, OFFSET + 3),
                    Arrays.copyOfRange(rotation, OFFSET, OFFSET + 4), Arrays.copyOfRange(scale, OFFSET, OFFSET + 3));
            assertMatrix(expected, result, RESULT_OFFSET, ERROR);
            assertOutsideUntouched(result, RESULT_OFFSET, 16);

            final var floatResult = untouchedFloat();
            Transform4x4.compose(toFloat(translation), OFFSET, toFloat(rotation), OFFSET, toFloat(scale), OFFSET,
                    floatResult, RESULT_OFFSET);

            assertMatrix(expected, floatResult, RESULT_OFFSET, FLOAT_ERROR);
        }
    }

    /**
     * A non-unit quaternion gives the same matrix as its unit one, and it is not modified.
     */
    @Test
    void compose_whenQuaternionIsNotNormalized_givesSameMatrixAsUnitQuaternion() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var translation = randomVector(randomizer, -5.0, 5.0);
            final var rotation = randomQuaternion(randomizer);
            final var scaled = new double[4];
            final var factor = randomizer.nextDouble(0.1, 10.0);
            for (var j = 0; j < 4; j++) {
                scaled[j] = factor * rotation[j];
            }
            final var copy = scaled.clone();
            final var scale = randomVector(randomizer, 0.5, 2.0);
            final var expected = new double[16];
            final var result = new double[16];

            Transform4x4.compose(translation, 0, rotation, 0, scale, 0, expected, 0);
            Transform4x4.compose(translation, 0, scaled, 0, scale, 0, result, 0);

            assertArrayEquals(expected, result, ERROR);
            assertArrayEquals(copy, scaled);
        }
    }

    /**
     * The result of composing can overlap the operands.
     */
    @Test
    void compose_whenResultOverlapsOperands_givesSameValues() {
        final var randomizer = new UniformRandomizer();
        final var values = new double[16];
        for (var i = 0; i < values.length; i++) {
            values[i] = randomizer.nextDouble(0.5, 2.0);
        }
        final var expected = new double[16];
        Transform4x4.compose(values, 0, values, 3, values, 7, expected, 0);

        Transform4x4.compose(values, 0, values, 3, values, 7, values, 0);

        assertArrayEquals(expected, values);
    }

    /**
     * Invalid offsets are rejected without writing anything.
     */
    @Test
    void compose_whenInvalidOffsets_throwsIllegalArgumentException() {
        final var v = new double[4];
        final var f = new float[4];
        final var result = untouched();
        final var floatResult = untouchedFloat();

        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.compose(v, -1, v, 0, v, 0, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.compose(v, 0, v, 1, v, 0, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.compose(v, 0, v, 0, v, 2, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.compose(v, 0, v, 0, v, 0, result, LENGTH - 15));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.compose(f, 0, f, 0, f, 0, floatResult, Integer.MAX_VALUE));

        assertOutsideUntouched(result, 0, 0);
        assertArrayEquals(untouchedFloat(), floatResult);
    }

    /**
     * Multiplying any matrices gives the same result as {@link Matrix}.
     */
    @Test
    void multiply_whenRandomMatrices_matchesMatrixProduct() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var a = embed(randomValues(randomizer, 16));
            final var b = embed(randomValues(randomizer, 16));
            final var result = untouched();

            Transform4x4.multiply(a, OFFSET, b, OFFSET, result, RESULT_OFFSET);

            final var expected = toMatrix(a, OFFSET).multiplyAndReturnNew(toMatrix(b, OFFSET));
            assertMatrix(expected, result, RESULT_OFFSET, ERROR);
            assertOutsideUntouched(result, RESULT_OFFSET, 16);

            final var floatA = toFloat(a);
            final var floatB = toFloat(b);
            final var floatResult = untouchedFloat();
            Transform4x4.multiply(floatA, OFFSET, floatB, OFFSET, floatResult, RESULT_OFFSET);

            final var floatExpected = toMatrix(toDouble(floatA), OFFSET)
                    .multiplyAndReturnNew(toMatrix(toDouble(floatB), OFFSET));
            assertMatrix(floatExpected, floatResult, RESULT_OFFSET, FLOAT_ERROR);
        }
    }

    /**
     * The result of multiplying can be one or both operands, or an overlapping range.
     */
    @Test
    void multiply_whenResultOverlapsOperands_givesSameValues() {
        final var randomizer = new UniformRandomizer();
        final var values = randomValues(randomizer, LENGTH);
        final var expected = new double[16];
        final var square = new double[16];
        Transform4x4.multiply(values, 0, values, 16, expected, 0);
        Transform4x4.multiply(values, 0, values, 0, square, 0);

        for (final var resultOffset : new int[]{0, 16, 7}) {
            final var copy = values.clone();
            Transform4x4.multiply(copy, 0, copy, 16, copy, resultOffset);
            assertArrayEquals(expected, Arrays.copyOfRange(copy, resultOffset, resultOffset + 16));
        }

        final var copy = values.clone();
        Transform4x4.multiply(copy, 0, copy, 0, copy, 0);
        assertArrayEquals(square, Arrays.copyOf(copy, 16));
    }

    /**
     * Invalid offsets are rejected without writing anything.
     */
    @Test
    void multiply_whenInvalidOffsets_throwsIllegalArgumentException() {
        final var m = new double[16];
        final var result = untouched();

        assertThrows(IllegalArgumentException.class, () -> Transform4x4.multiply(m, 1, m, 0, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.multiply(m, 0, m, -1, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.multiply(m, 0, m, 0, result, -1));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * The inverse matches the one computed by irurueta-algebra and its product with the matrix is the identity.
     */
    @Test
    void invert_whenRandomAffineMatrix_matchesAlgebraInverse() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = embed(randomAffine(randomizer));
            final var result = untouched();

            assertTrue(Transform4x4.invert(matrix, OFFSET, result, RESULT_OFFSET));

            assertMatrix(Utils.inverse(toMatrix(matrix, OFFSET)), result, RESULT_OFFSET, ERROR);
            assertOutsideUntouched(result, RESULT_OFFSET, 16);
            assertExactAffineLastRow(result, RESULT_OFFSET);
            final var product = new double[16];
            Transform4x4.multiply(matrix, OFFSET, result, RESULT_OFFSET, product, 0);
            assertArrayEquals(identity(), product, ERROR);

            assertTrue(Transform4x4.invert(matrix, OFFSET, matrix, OFFSET));
            assertArrayEquals(Arrays.copyOfRange(result, RESULT_OFFSET, RESULT_OFFSET + 16),
                    Arrays.copyOfRange(matrix, OFFSET, OFFSET + 16));

            final var floatMatrix = toFloat(embed(randomAffine(randomizer)));
            final var floatResult = untouchedFloat();
            assertTrue(Transform4x4.invert(floatMatrix, OFFSET, floatResult, RESULT_OFFSET));
            assertMatrix(Utils.inverse(toMatrix(toDouble(floatMatrix), OFFSET)), floatResult, RESULT_OFFSET,
                    FLOAT_ERROR);
        }
    }

    /**
     * Tiny and very different scales are inverted.
     */
    @Test
    void invert_whenTinyOrVeryDifferentScales_returnsTrue() {
        final var randomizer = new UniformRandomizer();
        final var scales = new double[][]{{1e-6, 1e-6, 1e-6}, {1e-6, 1.0, 1e6}, {1e-120, 1e-120, 1e-120}};
        for (final var scale : scales) {
            final var rotation = randomQuaternion(randomizer);
            final var matrix = new double[16];
            Transform4x4.compose(new double[3], 0, rotation, 0, scale, 0, matrix, 0);
            final var result = new double[16];

            assertTrue(Transform4x4.invert(matrix, 0, result, 0));

            // the inverse of R * S is S^-1 * R', whose rows are compared relative to their size
            final var rotationMatrix = new double[16];
            Transform4x4.compose(new double[3], 0, rotation, 0, new double[]{1.0, 1.0, 1.0}, 0, rotationMatrix, 0);
            for (var row = 0; row < 3; row++) {
                for (var column = 0; column < 3; column++) {
                    assertEquals(rotationMatrix[4 * row + column] / scale[row], result[4 * column + row],
                            ERROR / scale[row]);
                }
            }
        }

        final var floatMatrix = new float[16];
        Transform4x4.compose(new float[3], 0, toFloat(randomQuaternion(randomizer)), 0,
                new float[]{1e-6f, 1e-6f, 1e-6f}, 0, floatMatrix, 0);
        assertTrue(Transform4x4.invert(floatMatrix, 0, new float[16], 0));
    }

    /**
     * Singular, non-finite and non-affine matrices are reported without writing the result.
     */
    @Test
    void invert_whenMatrixCannotBeInverted_returnsFalse() {
        for (final var matrix : nonInvertibleMatrices()) {
            final var result = untouched();
            final var floatResult = untouchedFloat();

            assertFalse(Transform4x4.invert(matrix, 0, result, 0));
            assertFalse(Transform4x4.invert(toFloat(matrix), 0, floatResult, 0));

            assertOutsideUntouched(result, 0, 0);
            assertArrayEquals(untouchedFloat(), floatResult);
        }
    }

    /**
     * Matrices that are not singular, but whose inverse does not fit in the type of the result, are reported without
     * writing the result.
     */
    @Test
    void invert_whenInverseOverflows_returnsFalse() {
        // subnormal scales, whose inverses are infinite
        final var tiny = identity();
        tiny[0] = tiny[5] = tiny[10] = 1e-310;
        final var result = untouched();
        assertFalse(Transform4x4.invert(tiny, 0, result, 0));
        assertOutsideUntouched(result, 0, 0);

        final var floatTiny = toFloat(identity());
        floatTiny[0] = floatTiny[5] = floatTiny[10] = 1e-40f;
        final var floatResult = untouchedFloat();
        assertFalse(Transform4x4.invert(floatTiny, 0, floatResult, 0));
        assertArrayEquals(untouchedFloat(), floatResult);

        // the linear part can be inverted, but the translation of the inverse overflows
        final var floatFar = toFloat(identity());
        floatFar[0] = floatFar[5] = floatFar[10] = 1e-30f;
        floatFar[12] = 1e30f;
        assertFalse(Transform4x4.invert(floatFar, 0, floatResult, 0));
        assertArrayEquals(untouchedFloat(), floatResult);

        // the same scale is inverted when the result fits
        floatFar[12] = 1.0f;
        assertTrue(Transform4x4.invert(floatFar, 0, floatResult, 0));
        assertEquals(1e30f, floatResult[0], 1e24f);
    }

    /**
     * Invalid offsets are rejected without writing anything.
     */
    @Test
    void invert_whenInvalidOffsets_throwsIllegalArgumentException() {
        final var m = identity();
        final var result = untouched();

        assertThrows(IllegalArgumentException.class, () -> Transform4x4.invert(m, 1, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.invert(m, 0, result, LENGTH - 15));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Normals stay perpendicular to a surface transformed with a non-uniform scale.
     */
    @Test
    void normalMatrix_whenNonUniformScale_keepsNormalsPerpendicular() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = randomAffine(randomizer);
            final var tangents = randomValues(randomizer, 6);
            final var normal = new double[]{
                    tangents[1] * tangents[5] - tangents[2] * tangents[4],
                    tangents[2] * tangents[3] - tangents[0] * tangents[5],
                    tangents[0] * tangents[4] - tangents[1] * tangents[3]};
            final var normalMatrix = untouched();

            assertTrue(Transform4x4.normalMatrix(matrix, 0, normalMatrix, RESULT_OFFSET));

            final var transformedTangents = new double[6];
            Transform4x4.transformVectors(matrix, 0, tangents, 0, 3, transformedTangents, 0, 3, 2);
            final var transformedNormal = new double[3];
            for (var row = 0; row < 3; row++) {
                for (var column = 0; column < 3; column++) {
                    transformedNormal[row] += normalMatrix[RESULT_OFFSET + 3 * column + row] * normal[column];
                }
            }
            for (var t = 0; t < 2; t++) {
                var dot = 0.0;
                for (var j = 0; j < 3; j++) {
                    dot += transformedNormal[j] * transformedTangents[3 * t + j];
                }
                assertEquals(0.0, dot, ERROR);
            }
            assertOutsideUntouched(normalMatrix, RESULT_OFFSET, 9);
        }
    }

    /**
     * The normal matrix is the transposed inverse of the upper 3x3 part.
     */
    @Test
    void normalMatrix_whenRandomMatrix_matchesTransposedInverse() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = embed(randomAffine(randomizer));
            final var expected = Utils.inverse(toMatrix(matrix, OFFSET).getSubmatrix(0, 0, 2, 2))
                    .transposeAndReturnNew();
            final var result = untouched();
            final var floatMatrix = toFloat(matrix);
            final var floatResult = untouchedFloat();

            assertTrue(Transform4x4.normalMatrix(matrix, OFFSET, result, RESULT_OFFSET));
            assertTrue(Transform4x4.normalMatrix(floatMatrix, OFFSET, floatResult, RESULT_OFFSET));

            for (var j = 0; j < 9; j++) {
                assertEquals(expected.getElementAtIndex(j), result[RESULT_OFFSET + j], ERROR);
                assertEquals(expected.getElementAtIndex(j), floatResult[RESULT_OFFSET + j], FLOAT_ERROR);
            }

            assertTrue(Transform4x4.normalMatrix(matrix, OFFSET, matrix, OFFSET));
            assertArrayEquals(Arrays.copyOfRange(result, RESULT_OFFSET, RESULT_OFFSET + 9),
                    Arrays.copyOfRange(matrix, OFFSET, OFFSET + 9));
        }
    }

    /**
     * Singular or non-finite upper 3x3 parts are reported without writing the result.
     */
    @Test
    void normalMatrix_whenSingular_returnsFalse() {
        final var zeroScale = identity();
        zeroScale[5] = 0.0;
        final var dependent = identity();
        dependent[4] = 2.0;
        dependent[5] = 0.0;
        final var nan = identity();
        nan[2] = Double.NaN;
        for (final var matrix : new double[][]{zeroScale, dependent, nan}) {
            final var result = untouched();
            final var floatResult = untouchedFloat();

            assertFalse(Transform4x4.normalMatrix(matrix, 0, result, 0));
            assertFalse(Transform4x4.normalMatrix(toFloat(matrix), 0, floatResult, 0));

            assertOutsideUntouched(result, 0, 0);
            assertArrayEquals(untouchedFloat(), floatResult);
        }
    }

    /**
     * Upper 3x3 parts that are not singular, but whose inverse does not fit in the type of the result, are reported
     * without writing the result.
     */
    @Test
    void normalMatrix_whenResultOverflows_returnsFalse() {
        final var tiny = identity();
        tiny[0] = tiny[5] = tiny[10] = 1e-310;
        final var result = untouched();
        assertFalse(Transform4x4.normalMatrix(tiny, 0, result, 0));
        assertOutsideUntouched(result, 0, 0);

        final var floatTiny = toFloat(identity());
        floatTiny[0] = floatTiny[5] = floatTiny[10] = 1e-40f;
        final var floatResult = untouchedFloat();
        assertFalse(Transform4x4.normalMatrix(floatTiny, 0, floatResult, 0));
        assertArrayEquals(untouchedFloat(), floatResult);
    }

    /**
     * Invalid offsets are rejected without writing anything.
     */
    @Test
    void normalMatrix_whenInvalidOffsets_throwsIllegalArgumentException() {
        final var m = identity();
        final var result = untouched();

        assertThrows(IllegalArgumentException.class, () -> Transform4x4.normalMatrix(m, -1, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.normalMatrix(m, 0, result, LENGTH - 8));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Decomposing a composed matrix gives the original values for positive scales and a negative X scale.
     */
    @Test
    void decompose_whenPositiveOrNegativeXScale_returnsOriginalValues() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var translation = randomVector(randomizer, -5.0, 5.0);
            final var rotation = randomQuaternion(randomizer);
            final var scale = randomVector(randomizer, 0.5, 2.0);
            if (i % 2 == 0) {
                scale[0] = -scale[0];
            }
            final var matrix = new double[LENGTH];
            Transform4x4.compose(translation, 0, rotation, 0, scale, 0, matrix, OFFSET);
            final var resultTranslation = untouched();
            final var resultRotation = untouched();
            final var resultScale = untouched();

            assertTrue(Transform4x4.decompose(matrix, OFFSET, resultTranslation, 1, resultRotation, 2,
                    resultScale, 4));

            assertArrayEquals(translation, Arrays.copyOfRange(resultTranslation, 1, 4), ERROR);
            assertQuaternion(rotation, Arrays.copyOfRange(resultRotation, 2, 6), ERROR);
            assertArrayEquals(scale, Arrays.copyOfRange(resultScale, 4, 7), ERROR);
            assertOutsideUntouched(resultTranslation, 1, 3);
            assertOutsideUntouched(resultRotation, 2, 4);
            assertOutsideUntouched(resultScale, 4, 3);

            final var floatTranslation = new float[3];
            final var floatRotation = new float[4];
            final var floatScale = new float[3];
            assertTrue(Transform4x4.decompose(toFloat(matrix), OFFSET, floatTranslation, 0, floatRotation, 0,
                    floatScale, 0));
            assertArrayEquals(translation, toDouble(floatTranslation), FLOAT_ERROR);
            assertQuaternion(rotation, toDouble(floatRotation), FLOAT_ERROR);
            assertArrayEquals(scale, toDouble(floatScale), FLOAT_ERROR);
        }
    }

    /**
     * For every combination of scale signs, composing the decomposed values gives the same matrix.
     */
    @Test
    void decompose_whenAnyScaleSigns_composesSameMatrix() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            for (var signs = 0; signs < 8; signs++) {
                final var scale = randomVector(randomizer, 0.5, 2.0);
                for (var axis = 0; axis < 3; axis++) {
                    if ((signs & 1 << axis) != 0) {
                        scale[axis] = -scale[axis];
                    }
                }
                final var matrix = new double[16];
                Transform4x4.compose(randomVector(randomizer, -5.0, 5.0), 0, randomQuaternion(randomizer), 0,
                        scale, 0, matrix, 0);

                assertRecomposes(matrix);
            }
        }
    }

    /**
     * Rotations of 180 degrees, or close to them, keep their precision, whatever component is the largest.
     */
    @Test
    void decompose_whenRotationCloseTo180Degrees_keepsPrecision() {
        final var axes = new double[][]{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {0.6, 0.64, 0.48}};
        final var angles = new double[]{Math.PI, Math.PI - 1e-8, Math.PI + 1e-8, Math.PI - 1e-3, 0.0, 0.1};
        for (final var axis : axes) {
            for (final var angle : angles) {
                final var half = 0.5 * angle;
                final var rotation = new double[]{Math.cos(half), Math.sin(half) * axis[0],
                        Math.sin(half) * axis[1], Math.sin(half) * axis[2]};
                final var matrix = new double[16];
                Transform4x4.compose(new double[3], 0, rotation, 0, new double[]{1.0, 2.0, 3.0}, 0, matrix, 0);
                final var result = new double[4];

                assertTrue(Transform4x4.decompose(matrix, 0, new double[3], 0, result, 0, new double[3], 0));

                assertQuaternion(rotation, result, ERROR);
            }
        }
    }

    /**
     * Sheared, degenerate, non-finite and non-affine matrices are reported without writing any result.
     */
    @Test
    void decompose_whenMatrixCannotBeDecomposed_returnsFalse() {
        for (final var matrix : nonDecomposableMatrices()) {
            final var translation = untouched();
            final var rotation = untouched();
            final var scale = untouched();
            final var floatValues = untouchedFloat();

            assertFalse(Transform4x4.decompose(matrix, 0, translation, 0, rotation, 0, scale, 0));
            assertFalse(Transform4x4.decompose(toFloat(matrix), 0, floatValues, 0, floatValues, 3,
                    floatValues, 7));

            assertOutsideUntouched(translation, 0, 0);
            assertOutsideUntouched(rotation, 0, 0);
            assertOutsideUntouched(scale, 0, 0);
            assertArrayEquals(untouchedFloat(), floatValues);
        }
    }

    /**
     * Rounding errors of composed {@code float} matrices are never reported as shear.
     */
    @Test
    void decompose_whenComposedFloatMatrix_neverReportsShear() {
        final var randomizer = new UniformRandomizer();
        final var matrix = new float[16];
        for (var i = 0; i < 100 * TIMES; i++) {
            Transform4x4.compose(toFloat(randomVector(randomizer, -1000.0, 1000.0)), 0,
                    toFloat(randomQuaternion(randomizer)), 0, toFloat(randomVector(randomizer, 1e-3, 1e3)), 0,
                    matrix, 0);

            assertTrue(Transform4x4.decompose(matrix, 0, new float[3], 0, new float[4], 0, new float[3], 0));
        }
    }

    /**
     * Invalid offsets are rejected without writing anything.
     */
    @Test
    void decompose_whenInvalidOffsets_throwsIllegalArgumentException() {
        final var m = identity();
        final var result = untouched();

        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.decompose(m, 1, result, 0, result, 3, result, 7));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.decompose(m, 0, result, -1, result, 3, result, 7));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.decompose(m, 0, result, 0, result, LENGTH - 3, result, 7));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.decompose(m, 0, result, 0, result, 3, result, LENGTH - 2));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Transformed points match the ones of {@link ProjectiveTransformation3D}, for affine and projective matrices.
     */
    @Test
    void transformPoints_whenRandomMatrix_matchesProjectiveTransformation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = embed(i % 2 == 0 ? randomAffine(randomizer) : randomProjective(randomizer));
            final var transformation = new ProjectiveTransformation3D(toMatrix(matrix, OFFSET));
            final var points = randomValues(randomizer, 3 * POINTS);
            final var result = untouched(4 * POINTS + 2);
            final var floatResult = toFloat(result);

            Transform4x4.transformPoints(matrix, OFFSET, points, 0, 3, result, 2, 4, POINTS);
            Transform4x4.transformPoints(toFloat(matrix), OFFSET, toFloat(points), 0, 3, floatResult, 2, 4, POINTS);

            for (var p = 0; p < POINTS; p++) {
                final var output = new InhomogeneousPoint3D();
                transformation.transform(new InhomogeneousPoint3D(points[3 * p], points[3 * p + 1],
                        points[3 * p + 2]), output);
                final var expected = new double[]{output.getInhomX(), output.getInhomY(), output.getInhomZ()};
                for (var j = 0; j < 3; j++) {
                    assertEquals(expected[j], result[2 + 4 * p + j], ERROR);
                    // float inputs are rounded, hence errors are relative to the magnitude of the values
                    assertEquals(expected[j], floatResult[2 + 4 * p + j],
                            FLOAT_ERROR * Math.max(1.0, Math.abs(expected[j])));
                }
                assertEquals(UNTOUCHED, result[2 + 4 * p + 3]);
            }
            assertEquals(UNTOUCHED, result[0]);
            assertEquals(UNTOUCHED, result[1]);
        }
    }

    /**
     * Vectors are transformed as the difference of two transformed points.
     */
    @Test
    void transformVectors_whenAffineMatrix_matchesDifferenceOfTransformedPoints() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = randomAffine(randomizer);
            final var points = randomValues(randomizer, 6);
            final var vector = new double[]{points[3] - points[0], points[4] - points[1], points[5] - points[2]};
            final var transformed = new double[6];
            final var result = new double[3];
            final var floatResult = new float[3];

            Transform4x4.transformPoints(matrix, 0, points, 0, 3, transformed, 0, 3, 2);
            Transform4x4.transformVectors(matrix, 0, vector, 0, 3, result, 0, 3, 1);
            Transform4x4.transformVectors(toFloat(matrix), 0, toFloat(vector), 0, 3, floatResult, 0, 3, 1);

            for (var j = 0; j < 3; j++) {
                assertEquals(transformed[3 + j] - transformed[j], result[j], ERROR);
                assertEquals(result[j], floatResult[j], FLOAT_ERROR);
            }
        }
    }

    /**
     * Points can be transformed in place.
     */
    @Test
    void transformPoints_whenInPlace_givesSameValues() {
        final var randomizer = new UniformRandomizer();
        final var matrix = randomProjective(randomizer);
        final var points = randomValues(randomizer, 5 * POINTS);
        final var result = points.clone();
        final var inPlace = points.clone();

        Transform4x4.transformPoints(matrix, 0, points, 1, 5, result, 1, 5, POINTS);
        Transform4x4.transformPoints(matrix, 0, inPlace, 1, 5, inPlace, 1, 5, POINTS);

        assertArrayEquals(result, inPlace);
    }

    /**
     * A count of zero does nothing.
     */
    @Test
    void transformPoints_whenCountIsZero_writesNothing() {
        final var m = identity();
        final var result = untouched();

        Transform4x4.transformPoints(m, 0, new double[0], 0, 3, result, LENGTH, 3, 0);
        Transform4x4.transformVectors(m, 0, new double[0], 0, 3, result, 0, 3, 0);

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Invalid counts, strides, offsets and ranges are rejected without writing anything.
     */
    @Test
    void transformPoints_whenInvalidArguments_throwsIllegalArgumentException() {
        final var m = identity();
        final var p = new double[9];
        final var r = untouched();

        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 0, 3, r, 0, 3, -1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 0, 2, r, 0, 3, 1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 0, 3, r, 0, 2, 1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 1, p, 0, 3, r, 0, 3, 1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 1, 3, r, 0, 3, 3));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, -1, 3, r, 0, 3, 1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 0, 3, r, LENGTH - 2, 3, 1));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformVectors(m, 0, p, 0, Integer.MAX_VALUE, r, 0, 3, Integer.MAX_VALUE));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.transformPoints(m, 0, p, 0, 3, r, -1, 3, 0));

        assertOutsideUntouched(r, 0, 0);
    }

    /**
     * Perspective matrices have the values defined by glTF 2.0.
     */
    @Test
    void perspective_whenRandomParameters_matchesGltfFormulas() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var fov = randomizer.nextDouble(0.1, 3.0);
            final var aspect = randomizer.nextDouble(0.5, 2.0);
            final var near = randomizer.nextDouble(0.1, 1.0);
            final var far = randomizer.nextDouble(10.0, 100.0);
            final var tan = Math.tan(0.5 * fov);
            final var expected = new double[]{
                    1.0 / (aspect * tan), 0.0, 0.0, 0.0,
                    0.0, 1.0 / tan, 0.0, 0.0,
                    0.0, 0.0, (far + near) / (near - far), -1.0,
                    0.0, 0.0, 2.0 * far * near / (near - far), 0.0};
            final var result = untouched();
            final var floatResult = untouchedFloat();

            Transform4x4.perspective(fov, aspect, near, far, result, RESULT_OFFSET);
            Transform4x4.perspective(fov, aspect, near, far, floatResult, RESULT_OFFSET);

            for (var j = 0; j < 16; j++) {
                assertEquals(expected[j], result[RESULT_OFFSET + j], ERROR * Math.max(1.0, Math.abs(expected[j])));
                assertEquals((float) result[RESULT_OFFSET + j], floatResult[RESULT_OFFSET + j]);
            }
            assertOutsideUntouched(result, RESULT_OFFSET, 16);
        }
    }

    /**
     * Borders of the view volume of a perspective matrix are mapped to -1 and 1.
     */
    @Test
    void perspective_whenPointsOnBorders_givesNormalizedCoordinatesOfOne() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var fov = randomizer.nextDouble(0.1, 2.0);
            final var aspect = randomizer.nextDouble(0.5, 2.0);
            final var near = randomizer.nextDouble(0.1, 1.0);
            final var far = randomizer.nextDouble(10.0, 100.0);
            final var matrix = new double[16];
            Transform4x4.perspective(fov, aspect, near, far, matrix, 0);
            final var tan = Math.tan(0.5 * fov);
            final var points = new double[]{
                    near * aspect * tan, near * tan, -near,
                    -far * aspect * tan, -far * tan, -far};
            final var result = new double[6];

            Transform4x4.transformPoints(matrix, 0, points, 0, 3, result, 0, 3, 2);

            assertArrayEquals(new double[]{1.0, 1.0, -1.0, -1.0, -1.0, 1.0}, result, 1e-10);
        }
    }

    /**
     * An infinite far plane gives the limit of the finite projection.
     */
    @Test
    void perspective_whenFarIsInfinite_givesLimitOfFiniteProjection() {
        final var infinite = new double[16];
        final var huge = new double[16];
        final var max = new double[16];

        Transform4x4.perspective(1.0, 1.5, 0.75, Double.POSITIVE_INFINITY, infinite, 0);
        Transform4x4.perspective(1.0, 1.5, 0.75, 1e15, huge, 0);
        Transform4x4.perspective(1.0, 1.5, 0.75, Double.MAX_VALUE, max, 0);

        assertEquals(-1.0, infinite[10]);
        assertEquals(-1.5, infinite[14]);
        assertArrayEquals(infinite, huge, ERROR);
        assertArrayEquals(infinite, max, ERROR);
        final var result = new double[3];
        Transform4x4.transformPoints(infinite, 0, new double[]{0.0, 0.0, -1e12}, 0, 3, result, 0, 3, 1);
        assertEquals(1.0, result[2], 1e-9);
    }

    /**
     * Invalid perspective parameters are rejected without writing anything.
     */
    @Test
    void perspective_whenInvalidParameters_throwsIllegalArgumentException() {
        final var nan = Double.NaN;
        final var inf = Double.POSITIVE_INFINITY;
        final var invalid = new double[][]{
                {0.0, 1.0, 1.0, 2.0}, {Math.PI, 1.0, 1.0, 2.0}, {nan, 1.0, 1.0, 2.0},
                {1.0, 0.0, 1.0, 2.0}, {1.0, inf, 1.0, 2.0}, {1.0, nan, 1.0, 2.0},
                {1.0, 1.0, 0.0, 2.0}, {1.0, 1.0, nan, 2.0}, {1.0, 1.0, inf, inf},
                {1.0, 1.0, 1.0, 1.0}, {1.0, 1.0, 1.0, nan}};
        final var result = untouched();

        for (final var p : invalid) {
            assertThrows(IllegalArgumentException.class,
                    () -> Transform4x4.perspective(p[0], p[1], p[2], p[3], result, 0));
        }
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.perspective(1.0, 1.0, 1.0, 2.0, result, LENGTH - 15));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Orthographic matrices have the values defined by glTF 2.0 and map the borders to -1 and 1.
     */
    @Test
    void orthographic_whenRandomParameters_matchesGltfFormulas() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var x = randomizer.nextDouble(0.5, 10.0);
            final var y = randomizer.nextDouble(0.5, 10.0);
            final var near = randomizer.nextDouble(0.0, 1.0);
            final var far = randomizer.nextDouble(10.0, 100.0);
            final var expected = new double[]{
                    1.0 / x, 0.0, 0.0, 0.0,
                    0.0, 1.0 / y, 0.0, 0.0,
                    0.0, 0.0, 2.0 / (near - far), 0.0,
                    0.0, 0.0, (far + near) / (near - far), 1.0};
            final var result = untouched();
            final var floatResult = untouchedFloat();

            Transform4x4.orthographic(x, y, near, far, result, RESULT_OFFSET);
            Transform4x4.orthographic(x, y, near, far, floatResult, RESULT_OFFSET);

            assertArrayEquals(expected, Arrays.copyOfRange(result, RESULT_OFFSET, RESULT_OFFSET + 16), ERROR);
            for (var j = 0; j < 16; j++) {
                assertEquals((float) result[RESULT_OFFSET + j], floatResult[RESULT_OFFSET + j]);
            }
            assertOutsideUntouched(result, RESULT_OFFSET, 16);

            final var transformed = new double[6];
            Transform4x4.transformPoints(result, RESULT_OFFSET, new double[]{x, y, -near, -x, -y, -far}, 0, 3,
                    transformed, 0, 3, 2);
            assertArrayEquals(new double[]{1.0, 1.0, -1.0, -1.0, -1.0, 1.0}, transformed, ERROR);
        }
    }

    /**
     * Invalid orthographic parameters are rejected without writing anything.
     */
    @Test
    void orthographic_whenInvalidParameters_throwsIllegalArgumentException() {
        final var nan = Double.NaN;
        final var inf = Double.POSITIVE_INFINITY;
        final var invalid = new double[][]{
                {0.0, 1.0, 1.0, 2.0}, {inf, 1.0, 1.0, 2.0}, {nan, 1.0, 1.0, 2.0},
                {1.0, -1.0, 1.0, 2.0}, {1.0, nan, 1.0, 2.0}, {1.0, 1.0, -inf, 2.0},
                {1.0, 1.0, nan, 2.0}, {1.0, 1.0, 1.0, inf}, {1.0, 1.0, 1.0, nan}, {1.0, 1.0, 2.0, 1.0}};
        final var result = untouched();

        for (final var p : invalid) {
            assertThrows(IllegalArgumentException.class,
                    () -> Transform4x4.orthographic(p[0], p[1], p[2], p[3], result, 0));
        }
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.orthographic(1.0, 1.0, 1.0, 2.0, result, -1));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * A matrix is copied into an array and back.
     */
    @Test
    void fromMatrix_whenRandomMatrix_roundTripsWithToMatrix() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = toMatrix(randomValues(randomizer, 16), 0);
            final var result = untouched();
            final var floatResult = untouchedFloat();

            Transform4x4.fromMatrix(matrix, result, RESULT_OFFSET);
            Transform4x4.fromMatrix(matrix, floatResult, RESULT_OFFSET);

            assertMatrix(matrix, result, RESULT_OFFSET, 0.0);
            assertMatrix(matrix, floatResult, RESULT_OFFSET, FLOAT_ERROR);
            assertOutsideUntouched(result, RESULT_OFFSET, 16);

            final var back = new Matrix(4, 4);
            Transform4x4.toMatrix(result, RESULT_OFFSET, back);
            assertEquals(matrix, back);
            Transform4x4.toMatrix(floatResult, RESULT_OFFSET, back);
            assertTrue(matrix.equals(back, FLOAT_ERROR));
        }
    }

    /**
     * Matrices of wrong size and invalid offsets are rejected without writing anything.
     */
    @Test
    void toMatrix_whenWrongSizeOrOffset_throwsIllegalArgumentException() throws WrongSizeException {
        final var m = identity();
        final var result = untouched();
        final var matrix = new Matrix(4, 4);
        final var rows = new Matrix(3, 4);
        final var columns = new Matrix(4, 3);

        assertThrows(IllegalArgumentException.class, () -> Transform4x4.toMatrix(m, 0, rows));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.toMatrix(m, 0, columns));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.toMatrix(m, 1, matrix));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.fromMatrix(rows, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.fromMatrix(columns, result, 0));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.fromMatrix(matrix, result, -1));

        assertOutsideUntouched(result, 0, 0);
        assertEquals(new Matrix(4, 4), matrix);
    }

    /**
     * Affine transformations give the values of {@code asMatrix()}.
     */
    @Test
    void fromTransformation_whenAffine_matchesAsMatrix() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var transformation = randomAffineTransformation(randomizer);

            assertSameAsMatrix(transformation);
        }
    }

    /**
     * Euclidean and metric transformations give the values of {@code asMatrix()} for every class of rotation,
     * without modifying them.
     */
    @Test
    void fromTransformation_whenEuclideanOrMetric_matchesAsMatrix() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            for (final var rotation : randomRotations(randomizer)) {
                final var translation = randomVector(randomizer, -5.0, 5.0);
                final var scale = (i % 2 == 0 ? 1.0 : -1.0) * randomizer.nextDouble(0.5, 2.0);

                assertSameAsMatrix(new EuclideanTransformation3D(rotation, translation));
                assertSameAsMatrix(new MetricTransformation3D(rotation, translation, scale));
            }
        }

        // an axis that is not normalized, or too small to be normalized, is read without being modified
        for (final var length : new double[]{3.0, 1e-13}) {
            final var rotation = new AxisRotation3D(new double[]{0.0, 0.0, length}, 0.5);
            final var result = new double[16];
            Transform4x4.fromTransformation(new EuclideanTransformation3D(rotation), result, 0);
            assertEquals(length, rotation.getAxisZ());

            final var expected = new EuclideanTransformation3D(
                    new AxisRotation3D(new double[]{0.0, 0.0, length}, 0.5)).asMatrix();
            assertMatrix(expected, result, 0, ERROR);
        }
    }

    /**
     * Affine projective transformations are divided by their last element, even after being normalized.
     */
    @Test
    void fromTransformation_whenAffineProjective_dividesByLastElement() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var affine = randomAffine(randomizer);
            final var t = toMatrix(affine, 0);
            t.multiplyByScalar((i % 2 == 0 ? 1.0 : -1.0) * randomizer.nextDouble(0.1, 10.0));
            // the constructor would normalize the matrix
            final var transformation = new ProjectiveTransformation3D();
            transformation.setT(t);
            if (i % 4 == 0) {
                transformation.normalize();
            }
            final var copy = new Matrix(transformation.getT());
            final var result = untouched();
            final var floatResult = untouchedFloat();

            Transform4x4.fromTransformation(transformation, result, RESULT_OFFSET);
            Transform4x4.fromTransformation(transformation, floatResult, RESULT_OFFSET);

            assertArrayEquals(affine, Arrays.copyOfRange(result, RESULT_OFFSET, RESULT_OFFSET + 16), ERROR);
            assertExactAffineLastRow(result, RESULT_OFFSET);
            assertArrayEquals(toFloat(affine),
                    Arrays.copyOfRange(floatResult, RESULT_OFFSET, RESULT_OFFSET + 16), (float) FLOAT_ERROR);
            assertEquals(copy, transformation.getT());
        }
    }

    /**
     * Projective transformations without affine form are copied as stored.
     */
    @Test
    void fromTransformation_whenNotAffineProjective_copiesStoredValues() {
        final var randomizer = new UniformRandomizer();
        final var zeroLast = randomAffine(randomizer);
        zeroLast[15] = 0.0;
        final var matrices = new ArrayList<double[]>();
        matrices.add(randomProjective(randomizer));
        matrices.add(zeroLast);
        for (final var index : new int[]{3, 7, 11}) {
            final var matrix = randomAffine(randomizer);
            matrix[index] = -0.1;
            matrix[15] = -2.0;
            matrices.add(matrix);
        }

        // projective terms that are small compared with the linear part are kept
        final var largeLinear = new double[]{1e10, 0.0, 0.0, 0.0, 0.0, 1e10, 0.0, 0.0, 0.0, 0.0, 1e10, -10.0,
                0.0, 0.0, 0.0, 30.0};
        matrices.add(largeLinear);
        final var tinyTerm = randomAffine(randomizer);
        tinyTerm[7] = 1e-15;
        matrices.add(tinyTerm);

        for (final var matrix : matrices) {
            final var result = new double[16];

            final var transformation = new ProjectiveTransformation3D();
            transformation.setT(toMatrix(matrix, 0));

            Transform4x4.fromTransformation(transformation, result, 0);

            assertArrayEquals(matrix, result);
        }
    }

    /**
     * The converted projective transformation transforms points like the array.
     */
    @Test
    void toTransformation_whenProjective_transformsSamePoints() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = embed(randomProjective(randomizer));
            final var transformation = new ProjectiveTransformation3D();
            transformation.normalize();
            final var t = transformation.getT();

            Transform4x4.toTransformation(matrix, OFFSET, transformation);

            assertSame(t, transformation.getT());
            assertEquals(toMatrix(matrix, OFFSET), transformation.getT());
            assertSameTransformedPoints(randomizer, matrix, OFFSET, transformation);
            // the transformation can be normalized again
            transformation.normalize();
            assertEquals(1.0, Utils.normF(transformation.getT()), ERROR);

            final var floatMatrix = toFloat(matrix);
            Transform4x4.toTransformation(floatMatrix, OFFSET, transformation);
            assertEquals(toMatrix(toDouble(floatMatrix), OFFSET), transformation.getT());
        }
    }

    /**
     * A perspective matrix converted to projective and back is the same up to a positive scale.
     */
    @Test
    void toTransformation_whenPerspectiveMatrix_roundTripsUpToPositiveScale() {
        final var matrix = new double[16];
        Transform4x4.perspective(1.0, 1.5, 0.5, 100.0, matrix, 0);
        final var transformation = new ProjectiveTransformation3D();

        Transform4x4.toTransformation(matrix, 0, transformation);
        transformation.normalize();
        final var result = new double[16];
        Transform4x4.fromTransformation(transformation, result, 0);

        final var scale = result[0] / matrix[0];
        assertTrue(scale > 0.0);
        for (var i = 0; i < 16; i++) {
            assertEquals(scale * matrix[i], result[i], ERROR);
        }
    }

    /**
     * The converted affine transformation transforms points like the array.
     */
    @Test
    void toTransformation_whenAffine_transformsSamePoints() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var matrix = embed(randomAffine(randomizer));
            final var transformation = new AffineTransformation3D();

            assertTrue(Transform4x4.toTransformation(matrix, OFFSET, transformation));

            assertEquals(toMatrix(matrix, OFFSET), transformation.asMatrix());
            assertSameTransformedPoints(randomizer, matrix, OFFSET, transformation);

            final var floatMatrix = toFloat(matrix);
            assertTrue(Transform4x4.toTransformation(floatMatrix, OFFSET, transformation));
            assertEquals(toMatrix(toDouble(floatMatrix), OFFSET), transformation.asMatrix());
        }
    }

    /**
     * A non-affine matrix does not modify an affine transformation.
     */
    @Test
    void toTransformation_whenNotAffine_returnsFalse() {
        final var transformation = new AffineTransformation3D();
        for (final var index : new int[]{3, 7, 11, 15}) {
            final var matrix = identity();
            matrix[0] = 2.0;
            matrix[index] = 0.5;

            assertFalse(Transform4x4.toTransformation(matrix, 0, transformation));
            assertFalse(Transform4x4.toTransformation(toFloat(matrix), 0, transformation));
        }

        assertEquals(new AffineTransformation3D().asMatrix(), transformation.asMatrix());
    }

    /**
     * Invalid offsets do not modify the transformations.
     */
    @Test
    void toTransformation_whenInvalidOffset_throwsIllegalArgumentException() {
        final var m = identity();
        final var projective = new ProjectiveTransformation3D();
        final var affine = new AffineTransformation3D();

        assertThrows(IllegalArgumentException.class, () -> Transform4x4.toTransformation(m, 1, projective));
        assertThrows(IllegalArgumentException.class, () -> Transform4x4.toTransformation(m, -1, affine));

        assertEquals(new ProjectiveTransformation3D().asMatrix(), projective.asMatrix());
        assertEquals(new AffineTransformation3D().asMatrix(), affine.asMatrix());
    }

    /**
     * A missing transformation, which matches no supported class, and invalid offsets are rejected without writing
     * anything.
     */
    @Test
    void fromTransformation_whenNoTransformationOrInvalidOffset_throwsIllegalArgumentException() {
        final var transformation = new AffineTransformation3D();
        final var result = untouched();

        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.fromTransformation(null, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Transform4x4.fromTransformation(transformation, result, LENGTH - 15));

        assertOutsideUntouched(result, 0, 0);
    }

    /**
     * Composing, multiplying, inverting and computing normal matrices allocate no memory.
     */
    @Test
    void compose_whenCalledRepeatedly_allocatesNoMemory() {
        final var randomizer = new UniformRandomizer();
        final var matrix = randomAffine(randomizer);
        final var singular = new double[16];
        final var rotation = randomQuaternion(randomizer);
        final var vector = randomVector(randomizer, 0.5, 2.0);
        final var result = new double[16];
        final var floatMatrix = toFloat(matrix);
        final var floatSingular = toFloat(singular);
        final var floatRotation = toFloat(rotation);
        final var floatVector = toFloat(vector);
        final var floatResult = new float[16];

        assertNoAllocations(() -> {
            Transform4x4.compose(vector, 0, rotation, 0, vector, 0, result, 0);
            Transform4x4.compose(floatVector, 0, floatRotation, 0, floatVector, 0, floatResult, 0);
            Transform4x4.multiply(matrix, 0, matrix, 0, result, 0);
            Transform4x4.multiply(floatMatrix, 0, floatMatrix, 0, floatResult, 0);
            Transform4x4.invert(matrix, 0, result, 0);
            Transform4x4.invert(floatMatrix, 0, floatResult, 0);
            Transform4x4.invert(singular, 0, result, 0);
            Transform4x4.invert(floatSingular, 0, floatResult, 0);
            Transform4x4.normalMatrix(matrix, 0, result, 0);
            Transform4x4.normalMatrix(floatMatrix, 0, floatResult, 0);
            Transform4x4.normalMatrix(singular, 0, result, 0);
            Transform4x4.normalMatrix(floatSingular, 0, floatResult, 0);
        });
    }

    /**
     * Decomposing allocates no memory.
     */
    @Test
    void decompose_whenCalledRepeatedly_allocatesNoMemory() {
        final var randomizer = new UniformRandomizer();
        final var matrix = randomAffine(randomizer);
        final var singular = new double[16];
        final var values = new double[16];
        final var floatMatrix = toFloat(matrix);
        final var floatSingular = toFloat(singular);
        final var floatValues = new float[16];

        assertNoAllocations(() -> {
            Transform4x4.decompose(matrix, 0, values, 0, values, 3, values, 7);
            Transform4x4.decompose(floatMatrix, 0, floatValues, 0, floatValues, 3, floatValues, 7);
            Transform4x4.decompose(singular, 0, values, 0, values, 3, values, 7);
            Transform4x4.decompose(floatSingular, 0, floatValues, 0, floatValues, 3, floatValues, 7);
        });
    }

    /**
     * Transforming points and vectors and building projections allocate no memory.
     */
    @Test
    void transformPoints_whenCalledRepeatedly_allocatesNoMemory() {
        final var randomizer = new UniformRandomizer();
        final var matrix = randomProjective(randomizer);
        final var points = randomValues(randomizer, 3 * POINTS);
        final var result = new double[3 * POINTS];
        final var projection = new double[16];
        final var floatMatrix = toFloat(matrix);
        final var floatPoints = toFloat(points);
        final var floatResult = new float[3 * POINTS];
        final var floatProjection = new float[16];

        assertNoAllocations(() -> {
            Transform4x4.transformPoints(matrix, 0, points, 0, 3, result, 0, 3, POINTS);
            Transform4x4.transformPoints(floatMatrix, 0, floatPoints, 0, 3, floatResult, 0, 3, POINTS);
            Transform4x4.transformVectors(matrix, 0, points, 0, 3, result, 0, 3, POINTS);
            Transform4x4.transformVectors(floatMatrix, 0, floatPoints, 0, 3, floatResult, 0, 3, POINTS);
            Transform4x4.perspective(1.0, 1.5, 0.5, 100.0, projection, 0);
            Transform4x4.perspective(1.0, 1.5, 0.5, Double.POSITIVE_INFINITY, floatProjection, 0);
            Transform4x4.orthographic(1.0, 1.5, 0.5, 100.0, projection, 0);
            Transform4x4.orthographic(1.0, 1.5, 0.5, 100.0, floatProjection, 0);
        });
    }

    /**
     * Conversions allocate no memory, for every class of transformation and rotation.
     */
    @Test
    void fromTransformation_whenCalledRepeatedly_allocatesNoMemory() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var matrix = randomAffine(randomizer);
        final var notAffine = randomProjective(randomizer);
        final var floatMatrix = toFloat(matrix);
        final var floatNotAffine = toFloat(notAffine);
        final var result = new double[16];
        final var floatResult = new float[16];
        final var algebraMatrix = new Matrix(4, 4);
        final var projective = new ProjectiveTransformation3D(toMatrix(matrix, 0));
        final var affine = randomAffineTransformation(randomizer);
        final var transformations = new ArrayList<Transformation3D>();
        transformations.add(projective);
        transformations.add(new ProjectiveTransformation3D(toMatrix(notAffine, 0)));
        transformations.add(affine);
        for (final var rotation : randomRotations(randomizer)) {
            final var translation = randomVector(randomizer, -5.0, 5.0);
            transformations.add(new EuclideanTransformation3D(rotation, translation));
            transformations.add(new MetricTransformation3D(rotation, translation, 2.0));
        }
        final var array = transformations.toArray(new Transformation3D[0]);

        assertNoAllocations(() -> {
            for (var i = 0; i < array.length; i++) {
                Transform4x4.fromTransformation(array[i], result, 0);
                Transform4x4.fromTransformation(array[i], floatResult, 0);
            }
            Transform4x4.fromMatrix(algebraMatrix, result, 0);
            Transform4x4.fromMatrix(algebraMatrix, floatResult, 0);
            Transform4x4.toMatrix(matrix, 0, algebraMatrix);
            Transform4x4.toMatrix(floatMatrix, 0, algebraMatrix);
            Transform4x4.toTransformation(matrix, 0, projective);
            Transform4x4.toTransformation(floatMatrix, 0, projective);
            Transform4x4.toTransformation(matrix, 0, affine);
            Transform4x4.toTransformation(floatMatrix, 0, affine);
            Transform4x4.toTransformation(notAffine, 0, affine);
            Transform4x4.toTransformation(floatNotAffine, 0, affine);
        });
    }

    /**
     * Several threads working on different arrays get the same results as a single thread.
     */
    @Test
    void multiply_whenCalledFromSeveralThreads_givesSameResults() throws InterruptedException, ExecutionException {
        final var randomizer = new UniformRandomizer();
        final var inputs = new ArrayList<double[]>();
        final var expected = new ArrayList<double[]>();
        for (var i = 0; i < THREADS; i++) {
            final var input = randomAffine(randomizer);
            inputs.add(input);
            expected.add(runAll(input));
        }

        try (final var executor = Executors.newFixedThreadPool(THREADS)) {
            final var tasks = new ArrayList<Callable<Boolean>>();
            for (var i = 0; i < THREADS; i++) {
                final var input = inputs.get(i);
                final var output = expected.get(i);
                tasks.add(() -> {
                    var same = true;
                    for (var j = 0; j < 1000; j++) {
                        same &= Arrays.equals(output, runAll(input));
                    }
                    return same;
                });
            }

            for (final var future : executor.invokeAll(tasks)) {
                assertTrue(future.get());
            }
        }
    }

    /**
     * Chains several operations on a matrix.
     *
     * @param matrix an affine matrix.
     * @return results of the operations.
     */
    private static double[] runAll(final double[] matrix) {
        final var result = new double[16 + 16 + 9 + 10 + 3];
        Transform4x4.multiply(matrix, 0, matrix, 0, result, 0);
        Transform4x4.invert(result, 0, result, 16);
        Transform4x4.normalMatrix(result, 0, result, 32);
        Transform4x4.decompose(matrix, 0, result, 41, result, 44, result, 48);
        Transform4x4.transformPoints(matrix, 0, matrix, 0, 3, result, 51, 3, 1);
        return result;
    }

    /**
     * Asserts that an action does not allocate memory when it is run repeatedly.
     *
     * @param action action to be run.
     */
    private static void assertNoAllocations(final Runnable action) {
        final var bean = allocationBean();
        for (var i = 0; i < WARM_UP_CALLS; i++) {
            action.run();
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            action.run();
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
    }

    /**
     * Gets the bean measuring allocated memory, skipping the test if it is not supported.
     *
     * @return the bean.
     */
    private static ThreadMXBean allocationBean() {
        final var bean = ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof ThreadMXBean);
        final var result = (ThreadMXBean) bean;
        assumeTrue(result.isThreadAllocatedMemorySupported() && result.isThreadAllocatedMemoryEnabled());
        return result;
    }

    /**
     * Composes a matrix using {@link Matrix} instances.
     *
     * @param translation translation.
     * @param rotation    unit quaternion.
     * @param scale       scale.
     * @return the matrix T * R * S.
     * @throws AlgebraException if algebra fails.
     */
    private static Matrix composeWithMatrices(
            final double[] translation, final double[] rotation, final double[] scale) throws AlgebraException {
        final var t = Matrix.identity(4, 4);
        t.setSubmatrix(0, 3, 2, 3, translation);
        final var r = Matrix.identity(4, 4);
        r.setSubmatrix(0, 0, 2, 2,
                new Quaternion(rotation[0], rotation[1], rotation[2], rotation[3]).asInhomogeneousMatrix());
        final var s = Matrix.diagonal(new double[]{scale[0], scale[1], scale[2], 1.0});
        return t.multiplyAndReturnNew(r).multiplyAndReturnNew(s);
    }

    /**
     * Builds a 4x4 matrix from column-major values.
     *
     * @param values values.
     * @param offset position of the matrix.
     * @return the matrix.
     */
    private static Matrix toMatrix(final double[] values, final int offset) {
        try {
            final var result = new Matrix(4, 4);
            for (var i = 0; i < 16; i++) {
                result.setElementAt(i % 4, i / 4, values[offset + i]);
            }
            return result;
        } catch (final WrongSizeException e) {
            throw new AssertionError(e);
        }
    }

    /**
     * Gets the identity matrix.
     *
     * @return column-major values.
     */
    private static double[] identity() {
        final var result = new double[16];
        result[0] = 1.0;
        result[5] = 1.0;
        result[10] = 1.0;
        result[15] = 1.0;
        return result;
    }

    /**
     * Gets random values between -1 and 1.
     *
     * @param randomizer randomizer.
     * @param length     number of values.
     * @return the values.
     */
    private static double[] randomValues(final UniformRandomizer randomizer, final int length) {
        final var result = new double[length];
        for (var i = 0; i < length; i++) {
            result[i] = randomizer.nextDouble(-1.0, 1.0);
        }
        return result;
    }

    /**
     * Gets a random vector. When the range includes negative values, values close to zero are moved away from it.
     *
     * @param randomizer randomizer.
     * @param min        minimum value.
     * @param max        maximum value.
     * @return the vector.
     */
    private static double[] randomVector(final UniformRandomizer randomizer, final double min, final double max) {
        final var result = new double[3];
        for (var i = 0; i < result.length; i++) {
            result[i] = randomizer.nextDouble(min, max);
            if (min < 0.0 && Math.abs(result[i]) < 0.5) {
                result[i] += Math.copySign(0.5, result[i]);
            }
        }
        return result;
    }

    /**
     * Gets a random unit quaternion.
     *
     * @param randomizer randomizer.
     * @return the quaternion values.
     */
    private static double[] randomQuaternion(final UniformRandomizer randomizer) {
        final var result = randomValues(randomizer, 4);
        final var norm = Math.sqrt(result[0] * result[0] + result[1] * result[1] + result[2] * result[2]
                + result[3] * result[3]);
        for (var i = 0; i < result.length; i++) {
            result[i] /= norm;
        }
        return result;
    }

    /**
     * Gets a random affine matrix with non-uniform scale and moderate values.
     *
     * @param randomizer randomizer.
     * @return column-major values.
     */
    private static double[] randomAffine(final UniformRandomizer randomizer) {
        final var result = new double[16];
        Transform4x4.compose(randomVector(randomizer, -5.0, 5.0), 0, randomQuaternion(randomizer), 0,
                randomVector(randomizer, 0.5, 2.0), 0, result, 0);
        return result;
    }

    /**
     * Gets a random matrix with projective terms that keeps {@code w} away from zero for points in [-1, 1].
     *
     * @param randomizer randomizer.
     * @return column-major values.
     */
    private static double[] randomProjective(final UniformRandomizer randomizer) {
        final var result = randomAffine(randomizer);
        result[3] = randomizer.nextDouble(-0.2, 0.2);
        result[7] = randomizer.nextDouble(-0.2, 0.2);
        result[11] = randomizer.nextDouble(-0.2, 0.2);
        result[15] = randomizer.nextDouble(1.0, 2.0);
        return result;
    }

    /**
     * Gets a random affine transformation.
     *
     * @param randomizer randomizer.
     * @return the transformation.
     * @throws WrongSizeException never.
     */
    private static AffineTransformation3D randomAffineTransformation(final UniformRandomizer randomizer)
            throws WrongSizeException {
        final var a = new Matrix(3, 3);
        for (var i = 0; i < 9; i++) {
            a.setElementAtIndex(i, randomizer.nextDouble(-1.0, 1.0));
        }
        return new AffineTransformation3D(a, randomVector(randomizer, -5.0, 5.0));
    }

    /**
     * Gets the same random rotation as each of the supported classes.
     *
     * @param randomizer randomizer.
     * @return quaternion (not normalized), matrix and axis rotations.
     */
    private static Rotation3D[] randomRotations(final UniformRandomizer randomizer) {
        final var values = randomQuaternion(randomizer);
        final var quaternion = new Quaternion(1.5 * values[0], 1.5 * values[1], 1.5 * values[2], 1.5 * values[3]);
        final var unit = new Quaternion(values[0], values[1], values[2], values[3]);
        final var axis = new AxisRotation3D(randomVector(randomizer, -1.0, 1.0),
                randomizer.nextDouble(-3.0, 3.0));
        return new Rotation3D[]{quaternion, unit.toMatrixRotation(), axis};
    }

    /**
     * Gets matrices that cannot be inverted.
     *
     * @return the matrices.
     */
    private static double[][] nonInvertibleMatrices() {
        final var zeroScale = identity();
        zeroScale[10] = 0.0;
        final var dependent = new double[]{
                1.0, 2.0, 3.0, 0.0,
                4.0, 5.0, 6.0, 0.0,
                5.0, 7.0, 9.0, 0.0,
                0.0, 0.0, 0.0, 1.0};
        final var parallel = identity();
        parallel[4] = 2.0;
        parallel[5] = 0.0;
        final var nan = identity();
        nan[1] = Double.NaN;
        final var infiniteTranslation = identity();
        infiniteTranslation[12] = Double.POSITIVE_INFINITY;
        final var nonAffine = identity();
        nonAffine[3] = 0.1;
        final var scaled = identity();
        scaled[15] = 2.0;
        return new double[][]{zeroScale, dependent, parallel, nan, infiniteTranslation, nonAffine, scaled};
    }

    /**
     * Gets matrices that cannot be decomposed.
     *
     * @return the matrices.
     */
    private static double[][] nonDecomposableMatrices() {
        final var shearXy = identity();
        shearXy[4] = 0.1;
        final var shearXz = identity();
        shearXz[8] = 0.1;
        final var shearYz = identity();
        shearYz[9] = 0.1;
        final var zeroScale = identity();
        zeroScale[0] = 0.0;
        final var nan = identity();
        nan[6] = Double.NaN;
        final var nanTranslation = identity();
        nanTranslation[13] = Double.NaN;
        final var nonAffine = identity();
        nonAffine[7] = 0.1;
        return new double[][]{shearXy, shearXz, shearYz, zeroScale, nan, nanTranslation, nonAffine};
    }

    /**
     * Copies a matrix into a larger array at {@link #OFFSET}.
     *
     * @param values values.
     * @return larger array.
     */
    private static double[] embed(final double[] values) {
        final var result = new double[OFFSET + values.length + 2];
        System.arraycopy(values, 0, result, OFFSET, values.length);
        return result;
    }

    /**
     * Gets an array filled with a sentinel value.
     *
     * @return the array.
     */
    private static double[] untouched() {
        return untouched(LENGTH);
    }

    /**
     * Gets an array of given length filled with a sentinel value.
     *
     * @param length length.
     * @return the array.
     */
    private static double[] untouched(final int length) {
        final var result = new double[length];
        Arrays.fill(result, UNTOUCHED);
        return result;
    }

    /**
     * Gets a {@code float} array filled with a sentinel value.
     *
     * @return the array.
     */
    private static float[] untouchedFloat() {
        return toFloat(untouched());
    }

    /**
     * Converts values to {@code float}.
     *
     * @param values values.
     * @return converted values.
     */
    private static float[] toFloat(final double[] values) {
        final var result = new float[values.length];
        for (var i = 0; i < values.length; i++) {
            result[i] = (float) values[i];
        }
        return result;
    }

    /**
     * Converts values to {@code double}.
     *
     * @param values values.
     * @return converted values.
     */
    private static double[] toDouble(final float[] values) {
        final var result = new double[values.length];
        for (var i = 0; i < values.length; i++) {
            result[i] = values[i];
        }
        return result;
    }

    /**
     * Asserts that values outside a range keep the sentinel value.
     *
     * @param values array.
     * @param offset position of the range.
     * @param count  length of the range.
     */
    private static void assertOutsideUntouched(final double[] values, final int offset, final int count) {
        for (var i = 0; i < values.length; i++) {
            if (i < offset || i >= offset + count) {
                assertEquals(UNTOUCHED, values[i]);
            }
        }
    }

    /**
     * Asserts that the last row of a matrix is exactly 0 0 0 1.
     *
     * @param values array.
     * @param offset position of the matrix.
     */
    private static void assertExactAffineLastRow(final double[] values, final int offset) {
        assertEquals(0.0, Math.abs(values[offset + 3]));
        assertEquals(0.0, Math.abs(values[offset + 7]));
        assertEquals(0.0, Math.abs(values[offset + 11]));
        assertEquals(1.0, values[offset + 15]);
    }

    /**
     * Asserts that an array contains a matrix.
     *
     * @param expected expected matrix.
     * @param values   array.
     * @param offset   position of the matrix.
     * @param error    tolerance.
     */
    private static void assertMatrix(
            final Matrix expected, final double[] values, final int offset, final double error) {
        for (var i = 0; i < 16; i++) {
            assertEquals(expected.getElementAt(i % 4, i / 4), values[offset + i], error);
        }
    }

    /**
     * Asserts that a {@code float} array contains a matrix.
     *
     * @param expected expected matrix.
     * @param values   array.
     * @param offset   position of the matrix.
     * @param error    tolerance.
     */
    private static void assertMatrix(
            final Matrix expected, final float[] values, final int offset, final double error) {
        assertMatrix(expected, toDouble(values), offset, error);
    }

    /**
     * Asserts that two quaternions are the same rotation, that is, equal up to their sign.
     *
     * @param expected expected quaternion.
     * @param actual   actual quaternion.
     * @param error    tolerance.
     */
    private static void assertQuaternion(final double[] expected, final double[] actual, final double error) {
        var dot = 0.0;
        for (var i = 0; i < 4; i++) {
            dot += expected[i] * actual[i];
        }
        final var sign = Math.signum(dot);
        for (var i = 0; i < 4; i++) {
            assertEquals(sign * expected[i], actual[i], error);
        }
    }

    /**
     * Asserts that composing the decomposed values of a matrix gives the same matrix.
     *
     * @param matrix matrix.
     */
    private static void assertRecomposes(final double[] matrix) {
        final var values = new double[10];
        assertTrue(Transform4x4.decompose(matrix, 0, values, 0, values, 3, values, 7));
        final var result = new double[16];
        Transform4x4.compose(values, 0, values, 3, values, 7, result, 0);
        assertArrayEquals(matrix, result, ERROR);
    }

    /**
     * Asserts that a transformation gives the same values as its {@code asMatrix()} method.
     *
     * @param transformation transformation.
     */
    private static void assertSameAsMatrix(final Transformation3D transformation) {
        final var result = untouched();
        final var floatResult = untouchedFloat();

        Transform4x4.fromTransformation(transformation, result, RESULT_OFFSET);
        Transform4x4.fromTransformation(transformation, floatResult, RESULT_OFFSET);

        final var expected = asMatrix(transformation);
        assertMatrix(expected, result, RESULT_OFFSET, ERROR);
        assertMatrix(expected, floatResult, RESULT_OFFSET, FLOAT_ERROR);
        assertOutsideUntouched(result, RESULT_OFFSET, 16);
    }

    /**
     * Gets the matrix of an affine, metric or Euclidean transformation.
     *
     * @param transformation transformation.
     * @return its matrix.
     */
    private static Matrix asMatrix(final Transformation3D transformation) {
        return transformation instanceof AffineTransformation3D affine
                ? affine.asMatrix() : ((EuclideanTransformation3D) transformation).asMatrix();
    }

    /**
     * Asserts that a transformation transforms points like an array.
     *
     * @param randomizer     randomizer.
     * @param matrix         array.
     * @param offset         position of the matrix.
     * @param transformation transformation.
     * @throws AlgebraException if transformation fails.
     */
    private static void assertSameTransformedPoints(
            final UniformRandomizer randomizer, final double[] matrix, final int offset,
            final Transformation3D transformation) throws AlgebraException {
        final var point = randomValues(randomizer, 3);
        final var expected = new double[3];
        Transform4x4.transformPoints(matrix, offset, point, 0, 3, expected, 0, 3, 1);

        final var input = new InhomogeneousPoint3D(point[0], point[1], point[2]);
        final var output = new InhomogeneousPoint3D();
        if (transformation instanceof ProjectiveTransformation3D projective) {
            projective.transform(input, output);
        } else {
            ((AffineTransformation3D) transformation).transform(input, output);
        }

        assertEquals(expected[0], output.getInhomX(), ERROR);
        assertEquals(expected[1], output.getInhomY(), ERROR);
        assertEquals(expected[2], output.getInhomZ(), ERROR);
    }
}
