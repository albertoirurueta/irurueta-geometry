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
import com.irurueta.algebra.SingularValueDecomposer;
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
     * Indicates whether provided homogeneous matrix has the form of an affine transformation, that is, its last
     * element is not zero and its last row is [0 ... 0 t(n,n)], where n is the size of the inhomogeneous block.
     * The last element is compared against the Frobenius norm of the whole matrix, while the remaining elements of
     * the last row are compared against |t(n,n)| plus the Frobenius norm of the linear (upper-left n x n) block.
     * The translation is deliberately left out of the second tolerance: otherwise a large translation would let
     * significant projective terms pass as zero. Both tolerances scale with the matrix, so the check is
     * independent of the arbitrary scale of the homogeneous matrix.
     *
     * @param t       homogeneous transformation matrix (size (n + 1) x (n + 1)).
     * @param inhomSz size of the inhomogeneous block (n).
     * @param threshold relative threshold below which a value is considered zero.
     * @return true if the matrix has affine form, false otherwise.
     */
    static boolean hasAffineForm(final Matrix t, final int inhomSz, final double threshold) {
        final var last = Math.abs(t.getElementAt(inhomSz, inhomSz));
        if (last <= threshold * Utils.normF(t)) {
            return false;
        }
        final var linearNorm = Utils.normF(t.getSubmatrix(0, 0, inhomSz - 1, inhomSz - 1));
        final var limit = threshold * (last + linearNorm);
        for (var j = 0; j < inhomSz; j++) {
            if (Math.abs(t.getElementAt(inhomSz, j)) > limit) {
                return false;
            }
        }
        return true;
    }

    /**
     * Gets the scale s of an inhomogeneous block A that is a similarity, that is, A = s * R where R is orthonormal,
     * which is equivalent to A * A' = s^2 * I with s^2 = trace(A * A') / n.
     * <p>
     * The sign of the scale is taken from the determinant of A in 3D (negative determinant gives a negative scale,
     * so that R is a proper rotation). In 2D a negative scale cannot be told apart from a 180 degrees rotation, so
     * the scale is always positive and a negative determinant (a reflection) is considered invalid.
     * <p>
     * RQDecomposer is deliberately not used here: the factors of an RQ decomposition are only defined up to the
     * signs of the diagonal of R (and the matching rows of Q), so neither the sign of the scale nor a proper
     * rotation can be recovered from them without further, ambiguous, sign normalization.
     *
     * @param a         inhomogeneous block (n x n).
     * @param inhomSz   size of the inhomogeneous block (n), either 2 or 3.
     * @param threshold relative threshold used to compare A * A' with s^2 * I.
     * @return scale, or {@link Double#NaN} if A is not a similarity (including singular matrices and 2D
     * reflections).
     */
    static double similarityScale(final Matrix a, final int inhomSz, final double threshold) {
        try {
            final var m = a.multiplyAndReturnNew(a.transposeAndReturnNew());
            var trace = 0.0;
            for (var i = 0; i < inhomSz; i++) {
                trace += m.getElementAt(i, i);
            }
            final var s2 = trace / inhomSz;
            if (!Double.isFinite(s2) || s2 <= 0.0) {
                return Double.NaN;
            }

            final var limit = threshold * s2;
            for (var i = 0; i < inhomSz; i++) {
                for (var j = 0; j < inhomSz; j++) {
                    final var expected = i == j ? s2 : 0.0;
                    if (Math.abs(m.getElementAt(i, j) - expected) > limit) {
                        return Double.NaN;
                    }
                }
            }

            final var scale = Math.sqrt(s2);
            final var det = Utils.det(a);
            if (det < 0.0) {
                return inhomSz == 2 ? Double.NaN : -scale;
            }
            return scale;
        } catch (final AlgebraException | RuntimeException ignore) {
            return Double.NaN;
        }
    }

    /**
     * Gets the closest orthonormal matrix to A / scale, computed as U * V' where A / scale = U * W * V' is its
     * singular value decomposition. The result is ready to be used by {@code Rotation*.fromMatrix}.
     * <p>
     * RQDecomposer is not used because its factors have a sign ambiguity (the diagonal of R can be negative with
     * the corresponding rows of Q flipped), which would yield a rotation that is not the one actually contained
     * in the matrix. The SVD based polar factor is unique for non-singular matrices.
     *
     * @param a     inhomogeneous block (n x n).
     * @param scale scale of the block (non-zero).
     * @return closest orthonormal matrix.
     * @throws AlgebraException if decomposition fails.
     */
    static Matrix closestRotation(final Matrix a, final double scale) throws AlgebraException {
        final var r = a.multiplyByScalarAndReturnNew(1.0 / scale);
        final var decomposer = new SingularValueDecomposer(r);
        decomposer.decompose();
        return decomposer.getU().multiplyAndReturnNew(decomposer.getV().transposeAndReturnNew());
    }

    /**
     * Gets a copy of provided homogeneous matrix divided by its last element t(n,n), so that the resulting last
     * element is one. The sign of the last element is preserved by the division (negative elements are not
     * discarded).
     *
     * @param t homogeneous transformation matrix.
     * @return new normalized matrix.
     */
    static Matrix normalizeByLastElement(final Matrix t) {
        final var result = new Matrix(t);
        result.multiplyByScalar(1.0 / t.getElementAt(t.getRows() - 1, t.getColumns() - 1));
        return result;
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
