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
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.Plane;

import java.util.List;

/**
 * Estimator of a 3D metric (similarity) transformation based on plane
 * correspondences.
 * A metric transformation maps points as {@code x' = s*R*x + t}, where s is a
 * positive scale, R a 3D rotation and t a translation.
 * Hence, a plane with unit normal n and offset d (i.e. {@code n·x + d = 0})
 * is mapped to a plane having normal {@code n' = ±R*n} and offset
 * {@code d' = ±(s*d - (R*n)·t)}, where the sign is unknown for each
 * correspondence because planes are expressed in homogeneous coordinates.
 * A minimum of 4 matched 3D input/output planes is required for estimation.
 * Their normals must span the whole 3D space and the planes must not all pass
 * through the same point.
 * Three planes are never enough: they always meet at a single point (or along
 * a line, or not at all if some of them are parallel), so the scale of the
 * transformation cannot be observed. For that reason, unlike point-based
 * metric estimators, this estimator has no weak minimum size.
 * If more planes are provided an LMSE (Least Mean Squared Error) solution will
 * be found.
 * The estimation is done in closed form and decoupled: first the unknown sign
 * of each output plane is resolved and the rotation is estimated from the
 * oriented plane normals by solving an orthogonal Procrustes (Kabsch) problem
 * using SVD, and then scale and translation are found by solving a linear
 * least-squares system.
 * To resolve the unknown signs, the two input planes having the least parallel
 * normals are used to compute an initial rotation for each of the 4 possible
 * sign combinations of their output planes, the remaining output planes are
 * oriented with respect to each initial rotation, and the hypothesis having
 * the smallest residual (and a positive scale) is kept. This is used instead of
 * an affine plane DLT ({@code AffineTransformation3D#setTransformationFromPlanes})
 * because such DLT only accepts exactly 4 planes and is degenerate for valid
 * metric configurations (e.g. when two of the planes are parallel).
 * Symmetric configurations admitting a non-identity rotation that maps every
 * input plane onto itself (e.g. planes x = 0, x = 1, y = 0 and z = 0) are
 * ambiguous, and any of the valid solutions is returned.
 * Provided planes are never modified.
 * Instances of this class are not thread-safe: they are meant to be configured
 * and executed from a single thread for performance reasons.
 */
public class PlaneCorrespondenceMetricTransformation3DEstimator {

    /**
     * Minimum required number of matched planes.
     */
    public static final int MINIMUM_SIZE = 4;

    /**
     * Number of components of a plane normal vector.
     */
    private static final int NORMAL_LENGTH = 3;

    /**
     * Number of unknowns of the linear system used to estimate scale and
     * translation (scale and the 3 translation coordinates).
     */
    private static final int NUMBER_OF_LINEAR_UNKNOWNS = 4;

    /**
     * Minimum reciprocal condition number of the (column-normalized) linear
     * system used to estimate scale and translation. Configurations below this
     * value (normals not spanning 3D space or all planes passing through the
     * same point) are considered degenerate. Columns of such system have unit
     * root-mean-square magnitude, so this value only depends on the geometry of
     * the planes and not on the units of the data.
     */
    private static final double MIN_RECIPROCAL_CONDITION_NUMBER = 1e-10;

    /**
     * Minimum ratio between the norm of the normal vector of a plane and the
     * norm of all its parameters. Planes below this value are (close to) the
     * plane at infinity and cannot be used.
     */
    private static final double MIN_RELATIVE_NORMAL_NORM = 1e-12;

    /**
     * Possible signs of the output planes used to compute the initial rotation
     * hypotheses.
     */
    private static final double[] SIGNS = {1.0, -1.0};

    /**
     * 3D input planes.
     */
    private List<Plane> inputPlanes;

    /**
     * 3D output planes.
     */
    private List<Plane> outputPlanes;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    private PlaneCorrespondenceMetricTransformation3DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being
     * computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public PlaneCorrespondenceMetricTransformation3DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceMetricTransformation3DEstimator(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts or ends.
     */
    public PlaneCorrespondenceMetricTransformation3DEstimator(
            final PlaneCorrespondenceMetricTransformation3DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts or ends.
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceMetricTransformation3DEstimator(
            final PlaneCorrespondenceMetricTransformation3DEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this.listener = listener;
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns list of input planes to be used to estimate a metric 3D
     * transformation.
     * Each plane in the list of input planes must be matched with the
     * corresponding plane in the list of output planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of input planes to be used to estimate a metric 3D
     * transformation.
     */
    public List<Plane> getInputPlanes() {
        return inputPlanes;
    }

    /**
     * Returns list of output planes to be used to estimate a metric 3D
     * transformation.
     * Each plane in the list of output planes must be matched with the
     * corresponding plane in the list of input planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of output planes to be used to estimate a metric 3D
     * transformation.
     */
    public List<Plane> getOutputPlanes() {
        return outputPlanes;
    }

    /**
     * Sets lists of planes to be used to estimate a metric 3D transformation.
     * Planes in the lists located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @param inputPlanes  list of input planes to be used to estimate a metric
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a metric
     *                     3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public void setPlanes(final List<Plane> inputPlanes, final List<Plane> outputPlanes) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public PlaneCorrespondenceMetricTransformation3DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or
     * ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final PlaneCorrespondenceMetricTransformation3DEstimatorListener listener)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for
     * retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being
     * computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates if estimator is ready to start the metric 3D transformation
     * estimation.
     * This is true when input data (i.e. lists of matched planes) are provided
     * and a minimum of {@link #MINIMUM_SIZE} planes are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPlanes != null && outputPlanes != null && inputPlanes.size() == outputPlanes.size()
                && inputPlanes.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a metric 3D transformation using the list of matched input
     * and output 3D planes.
     * A minimum of 4 matched planes is required. If more planes are provided
     * an LMSE (Least Mean Squared Error) solution will be found.
     *
     * @return estimated metric 3D transformation.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if transformation cannot be
     *                                   estimated for some reason (plane configuration degeneracy, such as
     *                                   normals not spanning 3D space or all planes passing through the same
     *                                   point, or numerical instabilities).
     */
    public MetricTransformation3D estimate() throws LockedException, NotReadyException, CoincidentPlanesException {
        final var result = new MetricTransformation3D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a metric 3D transformation using the list of matched input
     * and output 3D planes.
     * A minimum of 4 matched planes is required. If more planes are provided
     * an LMSE (Least Mean Squared Error) solution will be found.
     *
     * @param result instance where result will be stored.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if transformation cannot be
     *                                   estimated for some reason (plane configuration degeneracy, such as
     *                                   normals not spanning 3D space or all planes passing through the same
     *                                   point, or numerical instabilities).
     */
    public void estimate(final MetricTransformation3D result) throws LockedException, NotReadyException,
            CoincidentPlanesException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;

            if (listener != null) {
                listener.onEstimateStart(this);
            }

            internalEstimate(result);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }

        } catch (final AlgebraException | InvalidRotationMatrixException e) {
            throw new CoincidentPlanesException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Estimates the metric transformation from the current lists of planes.
     * Provided planes are not modified: their parameters are read and
     * normalized into local copies.
     *
     * @param result instance where result will be stored.
     * @throws AlgebraException               if a numerical decomposition fails.
     * @throws InvalidRotationMatrixException if estimated rotation is not valid.
     * @throws CoincidentPlanesException      if plane configuration is degenerate.
     */
    private void internalEstimate(final MetricTransformation3D result) throws AlgebraException,
            InvalidRotationMatrixException, CoincidentPlanesException {
        final var n = inputPlanes.size();

        final var inNormals = new Matrix(n, NORMAL_LENGTH);
        final var inDistances = new double[n];
        normalizePlanes(inputPlanes, inNormals, inDistances);

        final var outNormals = new Matrix(n, NORMAL_LENGTH);
        final var outDistances = new double[n];
        normalizePlanes(outputPlanes, outNormals, outDistances);

        // root-mean-square of input offsets, used to normalize the scale column
        // of the linear system so that its conditioning does not depend on
        // data units
        var sqrSum = 0.0;
        for (final var d : inDistances) {
            sqrSum += d * d;
        }
        final var distanceScale = Math.sqrt(sqrSum / n);
        if (distanceScale == 0.0) {
            // all planes pass through the origin
            throw new CoincidentPlanesException();
        }

        // Each oriented correspondence gives sign*d' = s*d - (R*n)·t = s*d - n·(R^T*t).
        // Hence, the system matrix [d / distanceScale, -n] does not depend on
        // the rotation, and its unknowns are y = [s * distanceScale, R^T*t]
        final var a = new Matrix(n, NUMBER_OF_LINEAR_UNKNOWNS);
        for (var k = 0; k < n; k++) {
            a.setElementAt(k, 0, inDistances[k] / distanceScale);
            for (var c = 0; c < NORMAL_LENGTH; c++) {
                a.setElementAt(k, c + 1, -inNormals.getElementAt(k, c));
            }
        }

        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        if (decomposer.getReciprocalConditionNumber() < MIN_RECIPROCAL_CONDITION_NUMBER) {
            // normals do not span 3D space or all planes meet at the same point
            throw new CoincidentPlanesException();
        }

        final var reference = findLeastParallelNormal(inNormals);

        final var signs = new double[n];
        final var b = new double[n];
        final var y = new double[NUMBER_OF_LINEAR_UNKNOWNS];
        final var rotated = new double[NORMAL_LENGTH];
        final var pairM = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);
        final var m = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);

        Matrix bestRotation = null;
        var bestResidual = Double.MAX_VALUE;
        var bestScale = 0.0;
        final var bestY = new double[NUMBER_OF_LINEAR_UNKNOWNS];

        for (final var sign0 : SIGNS) {
            for (final var signRef : SIGNS) {
                // initial rotation from the two least parallel normals
                pairM.initialize(0.0);
                addOuterProduct(inNormals, outNormals, 0, sign0, pairM);
                addOuterProduct(inNormals, outNormals, reference, signRef, pairM);
                final var pairRotation = computeRotation(pairM);

                // orient output planes with respect to initial rotation
                m.initialize(0.0);
                for (var k = 0; k < n; k++) {
                    rotate(pairRotation, inNormals, k, rotated);
                    signs[k] = dotProduct(outNormals, k, rotated) >= 0.0 ? 1.0 : -1.0;
                    addOuterProduct(inNormals, outNormals, k, signs[k], m);
                }

                // optimal rotation for all oriented normals
                final var rotation = computeRotation(m);

                // scale and translation
                for (var k = 0; k < n; k++) {
                    b[k] = signs[k] * outDistances[k];
                }
                decomposer.solve(b, y);

                final var scale = y[0] / distanceScale;
                if (scale <= 0.0) {
                    continue;
                }

                final var residual = computeResidual(rotation, inNormals, outNormals, signs, a, b, y,
                        distanceScale);
                if (residual < bestResidual) {
                    bestResidual = residual;
                    bestRotation = rotation;
                    bestScale = scale;
                    System.arraycopy(y, 0, bestY, 0, NUMBER_OF_LINEAR_UNKNOWNS);
                }
            }
        }

        if (bestRotation == null) {
            throw new CoincidentPlanesException();
        }

        // t = R * (R^T*t)
        final var translation = new double[NORMAL_LENGTH];
        for (var i = 0; i < NORMAL_LENGTH; i++) {
            var value = 0.0;
            for (var j = 0; j < NORMAL_LENGTH; j++) {
                value += bestRotation.getElementAt(i, j) * bestY[j + 1];
            }
            translation[i] = value;
        }

        result.setRotation(new MatrixRotation3D(bestRotation));
        result.setTranslation(translation);
        result.setScale(bestScale);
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
    private static void normalizePlanes(final List<Plane> planes, final Matrix normals, final double[] distances)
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
    private static int findLeastParallelNormal(final Matrix normals) {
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
    private static void addOuterProduct(final Matrix inNormals, final Matrix outNormals, final int row,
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
     * associated to the smallest singular value is changed, as done in
     * {@link MetricTransformation3DEstimator}.
     *
     * @param m accumulated 3x3 correlation matrix between input and output
     *          normals.
     * @return estimated rotation matrix.
     * @throws AlgebraException if SVD fails.
     */
    private static Matrix computeRotation(final Matrix m) throws AlgebraException {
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
    private static void rotate(final Matrix rotation, final Matrix normals, final int row, final double[] result) {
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
    private static double dotProduct(final Matrix normals, final int row, final double[] vector) {
        var result = 0.0;
        for (var i = 0; i < NORMAL_LENGTH; i++) {
            result += normals.getElementAt(row, i) * vector[i];
        }
        return result;
    }

    /**
     * Computes the residual of a hypothesis as the sum of the squared
     * differences between oriented output normals and rotated input normals,
     * plus the sum of squared residuals of the linear system for scale and
     * translation, normalized by the root-mean-square of input offsets so that
     * both terms are unitless.
     *
     * @param rotation      estimated rotation.
     * @param inNormals     matrix of input unit normals, one per row.
     * @param outNormals    matrix of output unit normals, one per row.
     * @param signs         signs of output planes.
     * @param a             matrix of linear system for scale and translation.
     * @param b             oriented output offsets.
     * @param y             solution of linear system.
     * @param distanceScale root-mean-square of input offsets.
     * @return residual of the hypothesis.
     */
    private static double computeResidual(
            final Matrix rotation, final Matrix inNormals, final Matrix outNormals, final double[] signs,
            final Matrix a, final double[] b, final double[] y, final double distanceScale) {
        final var rotated = new double[NORMAL_LENGTH];
        var normalResidual = 0.0;
        var distanceResidual = 0.0;
        for (var k = 0; k < signs.length; k++) {
            rotate(rotation, inNormals, k, rotated);
            for (var i = 0; i < NORMAL_LENGTH; i++) {
                final var diff = signs[k] * outNormals.getElementAt(k, i) - rotated[i];
                normalResidual += diff * diff;
            }

            var value = -b[k];
            for (var j = 0; j < NUMBER_OF_LINEAR_UNKNOWNS; j++) {
                value += a.getElementAt(k, j) * y[j];
            }
            distanceResidual += value * value;
        }
        return normalResidual + distanceResidual / (distanceScale * distanceScale);
    }

    /**
     * Internal method to set lists of planes to be used to estimate a metric
     * 3D transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPlanes  list of input planes to be used to estimate a metric
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a metric
     *                     3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    private void internalSetPlanes(final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        if (inputPlanes.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        if (inputPlanes.size() != outputPlanes.size()) {
            throw new IllegalArgumentException();
        }
        this.inputPlanes = inputPlanes;
        this.outputPlanes = outputPlanes;
    }
}
