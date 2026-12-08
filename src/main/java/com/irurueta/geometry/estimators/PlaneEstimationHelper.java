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
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.Plane;

import java.util.List;

/**
 * Package-private helper containing code shared by estimators based on 3D plane correspondences.
 */
final class PlaneEstimationHelper {

    /**
     * Number of components of a plane normal vector.
     */
    static final int NORMAL_LENGTH = 3;

    /**
     * Possible signs of the output planes used to compute the initial rotation hypotheses.
     */
    static final double[] SIGNS = {1.0, -1.0};

    /**
     * Minimum ratio between the norm of the normal vector of a plane and the
     * norm of all its parameters. Planes below this value are (close to) the
     * plane at infinity and cannot be used.
     */
    private static final double MIN_RELATIVE_NORMAL_NORM = 1e-12;

    /**
     * Utility class, not meant to be instantiated.
     */
    private PlaneEstimationHelper() {
    }

    /**
     * Copies the parameters of provided planes into a matrix of unit normals
     * (one per row) and an array of offsets, so that for each plane
     * {@code n·x + d = 0} with {@code |n| = 1}.
     * Provided planes are not modified.
     *
     * @param planes    planes to be read.
     * @param normals   matrix where unit normals will be stored, one per row.
     * @param distances array where offsets will be stored.
     * @throws CoincidentPlanesException if any plane has a null (or negligible)
     *                                   normal vector (i.e. it is the plane at infinity).
     */
    static void normalizePlanes(final List<Plane> planes, final Matrix normals, final double[] distances)
            throws CoincidentPlanesException {
        var k = 0;
        for (final var plane : planes) {
            final var a = plane.getA();
            final var b = plane.getB();
            final var c = plane.getC();
            final var d = plane.getD();

            final var normalNorm = Math.sqrt(a * a + b * b + c * c);
            final var norm = Math.sqrt(a * a + b * b + c * c + d * d);
            if (normalNorm <= MIN_RELATIVE_NORMAL_NORM * norm) {
                throw new CoincidentPlanesException();
            }

            normals.setElementAt(k, 0, a / normalNorm);
            normals.setElementAt(k, 1, b / normalNorm);
            normals.setElementAt(k, 2, c / normalNorm);
            distances[k] = d / normalNorm;
            k++;
        }
    }

    /**
     * Finds the row of provided matrix of unit normals whose normal is the
     * least parallel to the normal at the first row (i.e. the one having the
     * largest cross product norm with it).
     *
     * @param normals matrix of unit normals, one per row.
     * @return position of the least parallel normal.
     */
    static int findLeastParallelNormal(final Matrix normals) {
        final var x0 = normals.getElementAt(0, 0);
        final var y0 = normals.getElementAt(0, 1);
        final var z0 = normals.getElementAt(0, 2);

        var best = 1;
        var bestNorm = -1.0;
        for (var k = 1; k < normals.getRows(); k++) {
            final var x = normals.getElementAt(k, 0);
            final var y = normals.getElementAt(k, 1);
            final var z = normals.getElementAt(k, 2);

            final var cx = y0 * z - z0 * y;
            final var cy = z0 * x - x0 * z;
            final var cz = x0 * y - y0 * x;
            final var sqrNorm = cx * cx + cy * cy + cz * cz;
            if (sqrNorm > bestNorm) {
                bestNorm = sqrNorm;
                best = k;
            }
        }
        return best;
    }

    /**
     * Adds {@code sign * inputNormal * outputNormal^T} to provided 3x3 matrix.
     *
     * @param inNormals  matrix of input unit normals, one per row.
     * @param outNormals matrix of output unit normals, one per row.
     * @param row        row of the normals to be used.
     * @param sign       sign of the output normal.
     * @param m          matrix where outer product will be accumulated.
     */
    static void addOuterProduct(final Matrix inNormals, final Matrix outNormals, final int row,
                                final double sign, final Matrix m) {
        for (var i = 0; i < NORMAL_LENGTH; i++) {
            final var in = sign * inNormals.getElementAt(row, i);
            for (var j = 0; j < NORMAL_LENGTH; j++) {
                m.setElementAt(i, j, m.getElementAt(i, j) + in * outNormals.getElementAt(row, j));
            }
        }
    }

    /**
     * Computes the rotation R maximizing {@code trace(R * M)}, where
     * {@code M = sum(input * output^T)}, using SVD (Kabsch algorithm).
     * If the resulting matrix is a reflection, the sign of the singular vector
     * associated to the smallest singular value is changed.
     *
     * @param m accumulated 3x3 correlation matrix between input and output
     *          normals.
     * @return estimated rotation matrix.
     * @throws AlgebraException if SVD fails.
     */
    static Matrix computeRotation(final Matrix m) throws AlgebraException {
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var u = decomposer.getU();
        final var v = decomposer.getV();
        final var ut = u.transposeAndReturnNew();

        // rotation R = V*U^T
        final var r = v.multiplyAndReturnNew(ut);
        if (Utils.det(r) < 0.0) {
            // rotation is V*diag(1, 1, -1)*U^T
            for (var i = 0; i < NORMAL_LENGTH; i++) {
                v.setElementAt(i, 2, -v.getElementAt(i, 2));
            }
            v.multiply(ut, r);
        }
        return r;
    }

    /**
     * Rotates the normal at provided row.
     *
     * @param rotation rotation matrix.
     * @param normals  matrix of unit normals, one per row.
     * @param row      row of the normal to be rotated.
     * @param result   array where rotated normal will be stored.
     */
    static void rotate(final Matrix rotation, final Matrix normals, final int row, final double[] result) {
        for (var i = 0; i < NORMAL_LENGTH; i++) {
            var value = 0.0;
            for (var j = 0; j < NORMAL_LENGTH; j++) {
                value += rotation.getElementAt(i, j) * normals.getElementAt(row, j);
            }
            result[i] = value;
        }
    }

    /**
     * Computes the dot product between the normal at provided row and provided
     * vector.
     *
     * @param normals matrix of unit normals, one per row.
     * @param row     row of the normal.
     * @param vector  3D vector.
     * @return dot product.
     */
    static double dotProduct(final Matrix normals, final int row, final double[] vector) {
        var result = 0.0;
        for (var i = 0; i < NORMAL_LENGTH; i++) {
            result += normals.getElementAt(row, i) * vector[i];
        }
        return result;
    }

    /**
     * Computes one orientation hypothesis: an initial rotation is obtained from the input planes at rows 0 and
     * {@code reference} using provided signs for their output planes, the remaining output planes are oriented
     * with respect to that initial rotation and the optimal rotation for all oriented normals is returned.
     *
     * @param inNormals  matrix of input unit normals, one per row.
     * @param outNormals matrix of output unit normals, one per row.
     * @param reference  row of the input normal least parallel to the one at row 0.
     * @param sign0      sign of the output plane at row 0.
     * @param signRef    sign of the output plane at row {@code reference}.
     * @param signs      array (one element per plane) where the resulting sign of each output plane is stored.
     * @param rotated    3 element work array.
     * @param pairM      3x3 work matrix.
     * @param m          3x3 work matrix.
     * @return optimal rotation for the oriented normals.
     * @throws AlgebraException if SVD fails.
     */
    static Matrix orientationHypothesis(
            final Matrix inNormals, final Matrix outNormals, final int reference, final double sign0,
            final double signRef, final double[] signs, final double[] rotated, final Matrix pairM,
            final Matrix m) throws AlgebraException {
        pairM.initialize(0.0);
        addOuterProduct(inNormals, outNormals, 0, sign0, pairM);
        addOuterProduct(inNormals, outNormals, reference, signRef, pairM);
        final var pairRotation = computeRotation(pairM);

        m.initialize(0.0);
        for (var k = 0; k < signs.length; k++) {
            rotate(pairRotation, inNormals, k, rotated);
            signs[k] = dotProduct(outNormals, k, rotated) >= 0.0 ? 1.0 : -1.0;
            addOuterProduct(inNormals, outNormals, k, signs[k], m);
        }
        return computeRotation(m);
    }
}
