/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TransformationMatrixHelperTest {

    private static final double THRESHOLD = 1e-9;
    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void hasAffineForm_whenAffine2D_returnsTrue() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 2, 3}, {4, 5, 6}, {0, 0, 1}});
        assertTrue(TransformationMatrixHelper.hasAffineForm(t, 2, THRESHOLD));
    }

    @Test
    void hasAffineForm_whenAffine3DWithNegativeLastElement_returnsTrue() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 2, 3, 4}, {5, 6, 7, 8}, {9, 1, 2, 3}, {0, 0, 0, -2}});
        assertTrue(TransformationMatrixHelper.hasAffineForm(t, 3, THRESHOLD));
    }

    @Test
    void hasAffineForm_whenLastRowIsNotAffine_returnsFalse() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 2, 3}, {4, 5, 6}, {0.1, 0, 1}});
        assertFalse(TransformationMatrixHelper.hasAffineForm(t, 2, THRESHOLD));
    }

    @Test
    void hasAffineForm_whenLastElementIsZero_returnsFalse() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 2, 3}, {4, 5, 6}, {0, 0, 0}});
        assertFalse(TransformationMatrixHelper.hasAffineForm(t, 2, THRESHOLD));
    }

    @Test
    void similarityScale_whenRotation2D_returnsOne() throws AlgebraException {
        final var a = matrix(new double[][]{{Math.cos(0.3), -Math.sin(0.3)}, {Math.sin(0.3), Math.cos(0.3)}});
        assertEquals(1.0, TransformationMatrixHelper.similarityScale(a, 2, THRESHOLD), ABSOLUTE_ERROR);
    }

    @Test
    void similarityScale_whenScaledRotation2D_returnsScale() throws AlgebraException {
        final var a = matrix(new double[][]{{Math.cos(0.3), -Math.sin(0.3)}, {Math.sin(0.3), Math.cos(0.3)}});
        a.multiplyByScalar(2.5);
        assertEquals(2.5, TransformationMatrixHelper.similarityScale(a, 2, THRESHOLD), ABSOLUTE_ERROR);
    }

    @Test
    void similarityScale_whenReflection2D_returnsNaN() throws AlgebraException {
        final var a = matrix(new double[][]{{1, 0}, {0, -1}});
        assertTrue(Double.isNaN(TransformationMatrixHelper.similarityScale(a, 2, THRESHOLD)));
    }

    @Test
    void similarityScale_whenSingular_returnsNaN() throws AlgebraException {
        final var a = matrix(new double[][]{{1, 0}, {0, 0}});
        assertTrue(Double.isNaN(TransformationMatrixHelper.similarityScale(a, 2, THRESHOLD)));
    }

    @Test
    void similarityScale_whenZeroMatrix_returnsNaN() throws AlgebraException {
        final var a = new Matrix(3, 3);
        assertTrue(Double.isNaN(TransformationMatrixHelper.similarityScale(a, 3, THRESHOLD)));
    }

    @Test
    void similarityScale_whenNonUniformScale_returnsNaN() throws AlgebraException {
        final var a = matrix(new double[][]{{1, 0, 0}, {0, 2, 0}, {0, 0, 3}});
        assertTrue(Double.isNaN(TransformationMatrixHelper.similarityScale(a, 3, THRESHOLD)));
    }

    @Test
    void similarityScale_whenScaledRotation3D_returnsScale() throws AlgebraException {
        final var a = rotation3D();
        a.multiplyByScalar(3.0);
        assertEquals(3.0, TransformationMatrixHelper.similarityScale(a, 3, THRESHOLD), ABSOLUTE_ERROR);
    }

    @Test
    void similarityScale_whenNegativeScaleRotation3D_returnsNegativeScale() throws AlgebraException {
        final var a = rotation3D();
        a.multiplyByScalar(-3.0);
        assertEquals(-3.0, TransformationMatrixHelper.similarityScale(a, 3, THRESHOLD), ABSOLUTE_ERROR);
    }

    @Test
    void closestRotation_whenScaledRotation3D_returnsRotation() throws AlgebraException {
        final var r = rotation3D();
        final var a = r.multiplyByScalarAndReturnNew(2.0);
        final var result = TransformationMatrixHelper.closestRotation(a, 2.0);
        assertTrue(r.equals(result, ABSOLUTE_ERROR));
    }

    @Test
    void closestRotation_whenNegativeScale_returnsProperRotation() throws AlgebraException {
        final var r = rotation3D();
        final var a = r.multiplyByScalarAndReturnNew(-2.0);
        final var result = TransformationMatrixHelper.closestRotation(a, -2.0);
        assertTrue(r.equals(result, ABSOLUTE_ERROR));
        assertEquals(1.0, Utils.det(result), ABSOLUTE_ERROR);
    }

    @Test
    void closestRotation_whenSlightlyPerturbed_returnsOrthonormalMatrix() throws AlgebraException {
        final var a = matrix(new double[][]{{Math.cos(0.4) + 1e-4, -Math.sin(0.4)},
                {Math.sin(0.4), Math.cos(0.4)}});
        final var result = TransformationMatrixHelper.closestRotation(a, 1.0);
        final var identity = result.multiplyAndReturnNew(result.transposeAndReturnNew());
        assertTrue(Matrix.identity(2, 2).equals(identity, ABSOLUTE_ERROR));
    }

    @Test
    void normalizeByLastElement_whenPositiveLastElement_returnsNewNormalizedMatrix() throws AlgebraException {
        final var t = matrix(new double[][]{{2, 4, 6}, {8, 10, 12}, {0, 0, 2}});
        final var result = TransformationMatrixHelper.normalizeByLastElement(t);
        assertNotSame(t, result);
        assertEquals(2.0, t.getElementAt(2, 2), 0.0);
        assertEquals(1.0, result.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(5.0, result.getElementAt(1, 1), ABSOLUTE_ERROR);
    }

    @Test
    void normalizeByLastElement_whenNegativeLastElement_returnsPositiveLastElement() throws AlgebraException {
        final var t = matrix(new double[][]{{2, 4, 6}, {8, 10, 12}, {0, 0, -2}});
        final var result = TransformationMatrixHelper.normalizeByLastElement(t);
        assertEquals(1.0, result.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(-5.0, result.getElementAt(1, 1), ABSOLUTE_ERROR);
    }

    @Test
    void hasAffineForm_whenTranslationIsLargeAndProjectiveTermIsSignificant_returnsFalse() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 0, 1e7}, {0, 1, 0}, {1e-3, 0, 1}});
        assertFalse(TransformationMatrixHelper.hasAffineForm(t, 2, THRESHOLD));
    }

    @Test
    void hasAffineForm_whenTranslationIsLargeAndAffine_returnsTrue() throws AlgebraException {
        final var t = matrix(new double[][]{{1, 0, 1e7}, {0, 1, -1e7}, {0, 0, 1}});
        assertTrue(TransformationMatrixHelper.hasAffineForm(t, 2, THRESHOLD));
    }

    private static Matrix rotation3D() {
        return new MatrixRotation3D(0.3, -0.2, 0.5).getInternalMatrix();
    }

    private static Matrix matrix(final double[][] values) throws AlgebraException {
        final var result = new Matrix(values.length, values[0].length);
        for (var i = 0; i < values.length; i++) {
            for (var j = 0; j < values[i].length; j++) {
                result.setElementAt(i, j, values[i][j]);
            }
        }
        return result;
    }
}
