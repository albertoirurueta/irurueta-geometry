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
package com.irurueta.geometry.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.Plane;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PlaneEstimationHelper}.
 */
class PlaneEstimationHelperTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(3, PlaneEstimationHelper.NORMAL_LENGTH);
        assertArrayEquals(new double[]{1.0, -1.0}, PlaneEstimationHelper.SIGNS, 0.0);
    }

    @Test
    void normalizePlanes_whenValidPlanes_returnsUnitNormalsAndDistances() throws Exception {
        final var plane = new Plane(2.0, 0.0, 0.0, 6.0);
        final var normals = new Matrix(2, 3);
        final var distances = new double[2];

        PlaneEstimationHelper.normalizePlanes(List.of(plane, new Plane(0.0, 3.0, 4.0, 5.0)), normals, distances);

        assertEquals(1.0, normals.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(3.0, distances[0], ABSOLUTE_ERROR);
        assertEquals(0.6, normals.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(0.8, normals.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(1.0, distances[1], ABSOLUTE_ERROR);
        assertEquals(2.0, plane.getA(), 0.0);
        assertEquals(6.0, plane.getD(), 0.0);
    }

    @Test
    void normalizePlanes_whenPlaneAtInfinity_throwsCoincidentPlanesException() throws AlgebraException {
        final var planes = List.of(new Plane(0.0, 0.0, 0.0, 1.0));
        final var normals = new Matrix(1, 3);
        final var distances = new double[1];

        assertThrows(CoincidentPlanesException.class,
                () -> PlaneEstimationHelper.normalizePlanes(planes, normals, distances));
    }

    @Test
    void findLeastParallelNormal_whenSeveralNormals_returnsMostPerpendicularToFirst() throws AlgebraException {
        final var normals = rowMajor(3, 3, new double[]{1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0});

        assertEquals(2, PlaneEstimationHelper.findLeastParallelNormal(normals));
    }

    @Test
    void addOuterProduct_whenCalled_accumulatesSignedOuterProduct() throws AlgebraException {
        final var inNormals = rowMajor(1, 3, new double[]{1.0, 2.0, 3.0});
        final var outNormals = rowMajor(1, 3, new double[]{4.0, 5.0, 6.0});
        final var m = new Matrix(3, 3);

        PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, 0, -1.0, m);
        PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, 0, 1.0, m);
        assertEquals(0.0, Utils.normF(m), 0.0);

        PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, 0, 1.0, m);
        assertEquals(1.0 * 4.0, m.getElementAt(0, 0), 0.0);
        assertEquals(3.0 * 6.0, m.getElementAt(2, 2), 0.0);
        assertEquals(2.0 * 6.0, m.getElementAt(1, 2), 0.0);
    }

    @Test
    void computeRotation_whenCorrelationOfRotatedNormals_returnsRotation() throws AlgebraException {
        // rotation by 90 degrees around z axis
        final var rot = rowMajor(3, 3, new double[]{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        final var inNormals = Matrix.identity(3, 3);
        final var outNormals = inNormals.multiplyAndReturnNew(rot.transposeAndReturnNew());
        final var m = new Matrix(3, 3);
        for (var k = 0; k < 3; k++) {
            PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, k, 1.0, m);
        }

        final var result = PlaneEstimationHelper.computeRotation(m);

        assertEquals(0.0, Utils.normF(result.subtractAndReturnNew(rot)), ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.det(result), ABSOLUTE_ERROR);
    }

    @Test
    void computeRotation_whenCorrelationIsReflection_returnsProperRotation() throws AlgebraException {
        // only two non-degenerate normals: optimal rotation must still have det +1
        final var m = Matrix.diagonal(new double[]{1.0, 1.0, 0.0});
        m.setElementAt(2, 2, 0.0);

        final var result = PlaneEstimationHelper.computeRotation(m);

        assertEquals(1.0, Utils.det(result), ABSOLUTE_ERROR);
    }

    @Test
    void rotateAndDotProduct_whenCalled_computeExpectedValues() throws AlgebraException {
        final var rot = rowMajor(3, 3, new double[]{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        final var normals = rowMajor(1, 3, new double[]{1.0, 0.0, 0.0});
        final var result = new double[3];

        PlaneEstimationHelper.rotate(rot, normals, 0, result);

        assertArrayEquals(new double[]{0.0, 1.0, 0.0}, result, ABSOLUTE_ERROR);
        assertEquals(1.0, PlaneEstimationHelper.dotProduct(normals, 0, new double[]{1.0, 5.0, 7.0}),
                ABSOLUTE_ERROR);
    }

    @Test
    void orientationHypothesis_whenSignedOutputNormals_recoversRotationAndSigns() throws AlgebraException {
        final var rot = rowMajor(3, 3, new double[]{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        final var inNormals = rowMajor(4, 3, new double[]{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.6, 0.0, 0.8});
        final var outNormals = inNormals.multiplyAndReturnNew(rot.transposeAndReturnNew());
        final var flips = new double[]{1.0, -1.0, 1.0, -1.0};
        for (var k = 0; k < 4; k++) {
            for (var j = 0; j < 3; j++) {
                outNormals.setElementAt(k, j, flips[k] * outNormals.getElementAt(k, j));
            }
        }
        final var reference = PlaneEstimationHelper.findLeastParallelNormal(inNormals);
        final var signs = new double[4];

        // hypothesis with the true signs of the two reference planes
        final var result = PlaneEstimationHelper.orientationHypothesis(inNormals, outNormals, reference,
                flips[0], flips[reference], signs, new double[3], new Matrix(3, 3), new Matrix(3, 3));

        assertEquals(0.0, Utils.normF(result.subtractAndReturnNew(rot)), ABSOLUTE_ERROR);
        assertArrayEquals(flips, signs, 0.0);
    }

    private static Matrix rowMajor(final int rows, final int columns, final double[] values)
            throws AlgebraException {
        final var result = new Matrix(rows, columns);
        for (var i = 0; i < rows; i++) {
            for (var j = 0; j < columns; j++) {
                result.setElementAt(i, j, values[i * columns + j]);
            }
        }
        return result;
    }
}
