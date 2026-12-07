/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.RQDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;

/**
 * Package-private helper containing matrix computations shared by 2D and 3D
 * transformation classes (affine, euclidean and projective), which only differ
 * in the dimension of the matrices being used.
 * <p>
 * The transformation of points, planes and quadrics by a homogeneous matrix H follows the rules x' = H x, pi'
 * = H^-T pi and Q' = H^-T Q H^-1, see Hartley and Zisserman, Multiple View Geometry in Computer Vision, 2nd
 * ed., Cambridge University Press, 2003, sections 3.2.1 and 3.2.3. The mathematical details are explained in
 * the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html">Transformations</a>.
 */
final class TransformationMatrixHelper {

    /**
     * Constructor.
     */
    private TransformationMatrixHelper() {
    }

    /**
     * Computes the matrix of a transformed conic or quadric as
     * normalized(invT' * c * invT).
     *
     * @param c    conic or quadric matrix.
     * @param invT inverse transformation matrix (it is normalized in place).
     * @return matrix of transformed conic or quadric.
     */
    static Matrix transformQuadricMatrix(final Matrix c, final Matrix invT) {
        // normalize transformation matrix invT to increase accuracy
        var norm = Utils.normF(invT);
        invT.multiplyByScalar(1.0 / norm);

        final var m = invT.transposeAndReturnNew();
        try {
            m.multiply(c);
            m.multiply(invT);
        } catch (final WrongSizeException ignore) {
            // never happens
        }

        // normalize resulting m matrix to increase accuracy so that it can be
        // considered symmetric
        norm = Utils.normF(m);
        m.multiplyByScalar(1.0 / norm);
        return m;
    }

    /**
     * Computes the matrix of a transformed dual conic or dual quadric as
     * normalized(t * dual * t').
     *
     * @param t               transformation matrix (not modified).
     * @param dual            dual conic or dual quadric matrix.
     * @param normalizeMatrix true to normalize transformation matrix before use.
     * @return matrix of transformed dual conic or dual quadric.
     */
    static Matrix transformDualQuadricMatrix(final Matrix t, final Matrix dual, final boolean normalizeMatrix) {
        final var m = new Matrix(t);
        if (normalizeMatrix) {
            // normalize transformation matrix T to increase accuracy
            final var norm = Utils.normF(m);
            m.multiplyByScalar(1.0 / norm);
        }

        final var transT = m.transposeAndReturnNew();
        try {
            m.multiply(dual);
            m.multiply(transT);
        } catch (final WrongSizeException ignore) {
            // never happens
        }

        // normalize resulting m matrix to increase accuracy so that it can be
        // considered symmetric
        final var norm = Utils.normF(m);
        m.multiplyByScalar(1.0 / norm);
        return m;
    }

    /**
     * Computes parameters of a transformed line or plane as invT' * params.
     *
     * @param invT            inverse transformation matrix (modified in place).
     * @param params          parameters of line or plane.
     * @param normalizeMatrix true to normalize inverse matrix before use.
     * @return parameters of transformed line or plane.
     */
    static double[] transformHyperplane(
            final Matrix invT, final double[] params, final boolean normalizeMatrix) {
        final var l = Matrix.newFromArray(params);

        if (normalizeMatrix) {
            // normalize transformation matrix T to increase accuracy
            final var norm = Utils.normF(invT);
            invT.multiplyByScalar(1.0 / norm);
        }

        invT.transpose();
        try {
            invT.multiply(l);
        } catch (final WrongSizeException ignore) {
            // never happens
        }
        return invT.toArray();
    }

    /**
     * Gets rotation matrix (Q of the RQ decomposition) of the inhomogeneous
     * upper-left block of provided homogeneous matrix.
     *
     * @param t       homogeneous transformation matrix.
     * @param inhomSz size of the inhomogeneous block.
     * @return rotation matrix.
     * @throws AlgebraException if decomposition fails.
     */
    static Matrix rotationMatrix(final Matrix t, final int inhomSz) throws AlgebraException {
        final var decomposer = new RQDecomposer(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        decomposer.decompose();
        return decomposer.getQ();
    }

    /**
     * Replaces rotation of the inhomogeneous upper-left block of provided
     * homogeneous matrix.
     *
     * @param t         homogeneous transformation matrix (modified).
     * @param rotMatrix new rotation matrix.
     * @param inhomSz   size of the inhomogeneous block.
     * @throws AlgebraException if decomposition fails.
     */
    static void setRotationMatrix(final Matrix t, final Matrix rotMatrix, final int inhomSz)
            throws AlgebraException {
        // Use QR decomposition to retrieve parameters matrix
        final var decomposer = new RQDecomposer(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        decomposer.decompose();
        // retrieves params matrix
        final var localA = decomposer.getR();
        localA.multiply(rotMatrix);
        t.setSubmatrix(0, 0, inhomSz - 1, inhomSz - 1, localA);
    }

    /**
     * Sets scale of the (already normalized) homogeneous matrix.
     *
     * @param t       homogeneous transformation matrix (modified).
     * @param scale   scale to be set.
     * @param inhomSz size of the inhomogeneous block.
     * @throws AlgebraException if decomposition fails.
     */
    static void setScaleMatrix(final Matrix t, final double scale, final int inhomSz) throws AlgebraException {
        final var value = t.getElementAt(inhomSz, inhomSz);
        final var decomposer = new RQDecomposer(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        decomposer.decompose();
        // params
        final var localA = decomposer.getR();
        for (var i = 0; i < inhomSz; i++) {
            localA.setElementAt(i, i, scale * value);
        }
        localA.multiply(decomposer.getQ());
        t.setSubmatrix(0, 0, inhomSz - 1, inhomSz - 1, localA);
    }

    /**
     * Gets matrix of affine parameters of the (already normalized) homogeneous
     * matrix.
     *
     * @param t       homogeneous transformation matrix.
     * @param inhomSz size of the inhomogeneous block.
     * @return matrix of affine parameters.
     * @throws AlgebraException if decomposition fails.
     */
    static Matrix affineParametersMatrix(final Matrix t, final int inhomSz) throws AlgebraException {
        final var value = t.getElementAt(inhomSz, inhomSz);
        final var decomposer = new RQDecomposer(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        decomposer.decompose();
        final var r = decomposer.getR();
        r.multiplyByScalar(1.0 / value);
        return r;
    }

    /**
     * Sets affine parameters of the (already normalized) homogeneous matrix.
     *
     * @param t       homogeneous transformation matrix (modified).
     * @param params  matrix of affine parameters.
     * @param inhomSz size of the inhomogeneous block.
     * @throws AlgebraException if decomposition fails.
     */
    static void setAffineParametersMatrix(final Matrix t, final Matrix params, final int inhomSz)
            throws AlgebraException {
        final var value = t.getElementAt(inhomSz, inhomSz);
        final var decomposer = new RQDecomposer(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        decomposer.decompose();
        final var rotation = decomposer.getQ();

        // params is equivalent to A because it
        // has been multiplied by rotation
        params.multiply(rotation);
        // normalize
        params.multiplyByScalar(value);
        t.setSubmatrix(0, 0, inhomSz - 1, inhomSz - 1, params);
    }
}
