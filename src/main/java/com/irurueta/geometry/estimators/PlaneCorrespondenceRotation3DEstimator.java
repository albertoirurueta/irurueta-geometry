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
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Rotation3D;

import java.util.List;

/**
 * Estimator of a 3D rotation about the origin based on plane correspondences.
 * A rotation maps points as {@code x' = R*x}, hence a plane with unit normal n and offset d (i.e.
 * {@code n·x + d = 0}) is mapped to a plane having normal {@code n' = ±R*n} and offset {@code d' = ±d}, where the
 * sign is unknown for each correspondence because planes are expressed in homogeneous coordinates.
 * A minimum of 2 matched 3D input/output planes is required, and their normals must not be all parallel.
 * If more planes are provided an LMSE (Least Mean Squared Error) solution will be found.
 * <p>
 * The sign of each output plane is resolved first. Planes having a non-negligible offset are oriented using the
 * fact that rotations preserve the offset: the sign is {@code sign(d·d')}. If at least two of such oriented planes
 * have non-parallel normals, an initial rotation is computed from them by solving an orthogonal Procrustes (Kabsch)
 * problem using SVD, the remaining output planes are oriented with respect to that rotation, and the final
 * rotation is obtained by solving the Kabsch problem for all the oriented normals. Otherwise (e.g. all planes
 * pass through the origin) the two input planes having the least parallel normals are used to compute an initial
 * rotation for each of the 4 possible sign combinations of their output planes, the remaining output planes are
 * oriented with respect to each initial rotation, and the hypothesis having the smallest residual (sum of squared
 * differences of normals plus sum of squared differences of offsets) is kept.
 * <p>
 * Ambiguity: planes passing through the origin only constrain the direction of their normals, and a normal and
 * its opposite define the same plane. Hence, with exactly 2 planes through the origin there are two valid
 * rotations (both map every input plane onto its output plane), and any of them is returned. With 3 or more
 * planes through the origin having linearly independent normals the rotation is unique. Symmetric
 * configurations admitting a non-identity rotation that maps every input plane onto itself are ambiguous too.
 * Provided planes are never modified.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
public class PlaneCorrespondenceRotation3DEstimator {

    /**
     * Minimum required number of matched planes.
     */
    public static final int MINIMUM_SIZE = 2;

    /**
     * Number of components of a plane normal vector.
     */
    private static final int NORMAL_LENGTH = PlaneEstimationHelper.NORMAL_LENGTH;

    /**
     * Minimum norm of the cross product of two unit normals for them to be considered non-parallel.
     */
    private static final double MIN_CROSS_NORM = 1e-9;

    /**
     * Offsets whose absolute value is below this fraction of the largest absolute offset are considered
     * negligible (planes passing through the origin), so their sign cannot be determined from offsets.
     */
    private static final double RELATIVE_NEGLIGIBLE_OFFSET = 1e-9;

    /**
     * Maximum number of times plane signs are re-derived from normal alignment once an initial rotation is known.
     */
    private static final int MAX_SIGN_ITERATIONS = 5;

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
    private PlaneCorrespondenceRotation3DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public PlaneCorrespondenceRotation3DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceRotation3DEstimator(final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation starts or ends.
     */
    public PlaneCorrespondenceRotation3DEstimator(final PlaneCorrespondenceRotation3DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener     listener to be notified of events such as when estimation starts or ends.
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceRotation3DEstimator(
            final PlaneCorrespondenceRotation3DEstimatorListener listener, final List<Plane> inputPlanes,
            final List<Plane> outputPlanes) {
        this.listener = listener;
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns list of input planes to be used to estimate a 3D rotation.
     * Each plane in the list of input planes must be matched with the corresponding plane in the list of output
     * planes located at the same position. Hence, both lists must have the same size, and their size must be
     * greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of input planes.
     */
    public List<Plane> getInputPlanes() {
        return inputPlanes;
    }

    /**
     * Returns list of output planes to be used to estimate a 3D rotation.
     * Each plane in the list of output planes must be matched with the corresponding plane in the list of input
     * planes located at the same position. Hence, both lists must have the same size, and their size must be
     * greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of output planes.
     */
    public List<Plane> getOutputPlanes() {
        return outputPlanes;
    }

    /**
     * Sets lists of planes to be used to estimate a 3D rotation.
     * Planes in the lists located at the same position are considered to be matched. Hence, both lists must have
     * the same size, and their size must be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @param inputPlanes  list of input planes.
     * @param outputPlanes list of output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is already in progress.
     */
    public void setPlanes(final List<Plane> inputPlanes, final List<Plane> outputPlanes) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns reference to listener to be notified of events such as when estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public PlaneCorrespondenceRotation3DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final PlaneCorrespondenceRotation3DEstimatorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates if estimator is ready to start the 3D rotation estimation.
     * This is true when input data (i.e. lists of matched planes) are provided and a minimum of
     * {@link #MINIMUM_SIZE} planes are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPlanes != null && outputPlanes != null && inputPlanes.size() == outputPlanes.size()
                && inputPlanes.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a 3D rotation using the list of matched input and output 3D planes.
     * A minimum of 2 matched planes is required. If more planes are provided an LMSE (Least Mean Squared Error)
     * solution will be found. With 2 planes passing through the origin there are two valid solutions and any of
     * them is returned.
     *
     * @return estimated 3D rotation.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if rotation cannot be estimated for some reason (plane
     *                                   configuration degeneracy, such as all normals being parallel, or
     *                                   numerical instabilities).
     */
    public MatrixRotation3D estimate() throws LockedException, NotReadyException, CoincidentPlanesException {
        final var result = new MatrixRotation3D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a 3D rotation using the list of matched input and output 3D planes.
     * A minimum of 2 matched planes is required. If more planes are provided an LMSE (Least Mean Squared Error)
     * solution will be found. With 2 planes passing through the origin there are two valid solutions and any of
     * them is returned.
     *
     * @param result instance (of any rotation type) where result will be stored.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if rotation cannot be estimated for some reason (plane
     *                                   configuration degeneracy, such as all normals being parallel, or
     *                                   numerical instabilities).
     */
    public void estimate(final Rotation3D result) throws LockedException, NotReadyException,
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

            result.fromMatrix(internalEstimate());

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
     * Estimates the rotation matrix from the current lists of planes.
     * Provided planes are not modified: their parameters are read and normalized into local copies.
     *
     * @return estimated rotation matrix.
     * @throws AlgebraException          if a numerical decomposition fails.
     * @throws CoincidentPlanesException if plane configuration is degenerate.
     */
    private Matrix internalEstimate() throws AlgebraException, CoincidentPlanesException {
        final var n = inputPlanes.size();

        final var inNormals = new Matrix(n, NORMAL_LENGTH);
        final var inDistances = new double[n];
        PlaneEstimationHelper.normalizePlanes(inputPlanes, inNormals, inDistances);

        final var outNormals = new Matrix(n, NORMAL_LENGTH);
        final var outDistances = new double[n];
        PlaneEstimationHelper.normalizePlanes(outputPlanes, outNormals, outDistances);

        final var reference = PlaneEstimationHelper.findLeastParallelNormal(inNormals);
        if (crossNorm(inNormals, 0, reference) < MIN_CROSS_NORM) {
            // all input normals are parallel, so the rotation about their axis is unobservable
            throw new CoincidentPlanesException();
        }

        // signs deduced from offsets (0.0 when not available)
        final var signs = new double[n];
        var maxDistance = 0.0;
        for (var k = 0; k < n; k++) {
            maxDistance = Math.max(maxDistance, Math.max(Math.abs(inDistances[k]), Math.abs(outDistances[k])));
        }
        final var tolerance = RELATIVE_NEGLIGIBLE_OFFSET * maxDistance;
        var first = -1;
        for (var k = 0; k < n; k++) {
            if (Math.abs(inDistances[k]) > tolerance && Math.abs(outDistances[k]) > tolerance) {
                signs[k] = inDistances[k] * outDistances[k] > 0.0 ? 1.0 : -1.0;
                if (first < 0) {
                    first = k;
                }
            }
        }

        if (first >= 0) {
            // search the oriented plane having the least parallel normal with respect to the first oriented one
            var second = -1;
            var best = MIN_CROSS_NORM;
            for (var k = first + 1; k < n; k++) {
                if (signs[k] != 0.0) {
                    final var norm = crossNorm(inNormals, first, k);
                    if (norm > best) {
                        best = norm;
                        second = k;
                    }
                }
            }
            if (second >= 0) {
                // Offsets close to noise level can yield a wrong sign. The oriented solution re-derives every sign
                // from the alignment of normals, and is kept only when it explains the data at least as well as
                // the best hypothesis obtained without using offset signs at all.
                final var oriented = orientedEstimate(inNormals, outNormals, signs);
                final var orientedResidual = residual(oriented, inNormals, outNormals, inDistances, outDistances);
                final var fallback = fallbackEstimate(inNormals, outNormals, inDistances, outDistances, reference);
                if (fallback == null) {
                    if (!Double.isFinite(orientedResidual)) {
                        // planes containing NaN or infinite values
                        throw new CoincidentPlanesException();
                    }
                    return oriented;
                }
                return orientedResidual <= residual(fallback, inNormals, outNormals, inDistances, outDistances)
                        ? oriented : fallback;
            }
        }

        final var result = fallbackEstimate(inNormals, outNormals, inDistances, outDistances, reference);
        if (result == null) {
            // no hypothesis had a finite residual (e.g. planes containing NaN or infinite values)
            throw new CoincidentPlanesException();
        }
        return result;
    }

    /**
     * Estimates the rotation when the sign of at least two output planes with non-parallel normals is known.
     * Signs deduced from offsets only provide an initial rotation. Afterwards, the sign of every plane is
     * re-derived from the alignment between its output normal and its rotated input normal, and the rotation is
     * recomputed until signs no longer change, so that a sign wrongly deduced from an offset close to noise level
     * does not flip a normal in the final solution.
     *
     * @param inNormals  matrix of input unit normals, one per row.
     * @param outNormals matrix of output unit normals, one per row.
     * @param signs      signs of output planes deduced from offsets, or zero if unknown.
     * @return estimated rotation matrix.
     * @throws AlgebraException if SVD fails.
     */
    private static Matrix orientedEstimate(final Matrix inNormals, final Matrix outNormals, final double[] signs)
            throws AlgebraException {
        final var n = signs.length;
        final var initialM = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);
        for (var k = 0; k < n; k++) {
            if (signs[k] != 0.0) {
                PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, k, signs[k], initialM);
            }
        }
        var rotation = PlaneEstimationHelper.computeRotation(initialM);

        final var currentSigns = signs.clone();
        final var rotated = new double[NORMAL_LENGTH];
        final var m = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);
        for (var iteration = 0; iteration < MAX_SIGN_ITERATIONS; iteration++) {
            var changed = false;
            m.initialize(0.0);
            for (var k = 0; k < n; k++) {
                PlaneEstimationHelper.rotate(rotation, inNormals, k, rotated);
                final var sign = PlaneEstimationHelper.dotProduct(outNormals, k, rotated) >= 0.0 ? 1.0 : -1.0;
                if (sign != currentSigns[k]) {
                    currentSigns[k] = sign;
                    changed = true;
                }
                PlaneEstimationHelper.addOuterProduct(inNormals, outNormals, k, sign, m);
            }
            rotation = PlaneEstimationHelper.computeRotation(m);
            if (!changed) {
                break;
            }
        }
        return rotation;
    }

    /**
     * Estimates the rotation testing the 4 sign hypotheses of the two least parallel planes, and keeping the one
     * having the smallest residual.
     *
     * @param inNormals    matrix of input unit normals, one per row.
     * @param outNormals   matrix of output unit normals, one per row.
     * @param inDistances  input offsets.
     * @param outDistances output offsets.
     * @param reference    row of the input normal least parallel to the one at row 0.
     * @return estimated rotation matrix, or null if no hypothesis has a finite residual.
     * @throws AlgebraException if SVD fails.
     */
    private static Matrix fallbackEstimate(
            final Matrix inNormals, final Matrix outNormals, final double[] inDistances,
            final double[] outDistances, final int reference) throws AlgebraException {
        final var n = inDistances.length;
        final var signs = new double[n];
        final var rotated = new double[NORMAL_LENGTH];
        final var pairM = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);
        final var m = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);

        Matrix bestRotation = null;
        var bestResidual = Double.MAX_VALUE;
        for (final var sign0 : PlaneEstimationHelper.SIGNS) {
            for (final var signRef : PlaneEstimationHelper.SIGNS) {
                final var rotation = PlaneEstimationHelper.orientationHypothesis(inNormals, outNormals, reference,
                        sign0, signRef, signs, rotated, pairM, m);

                final var residual = residual(rotation, inNormals, outNormals, inDistances, outDistances);
                if (residual < bestResidual) {
                    bestResidual = residual;
                    bestRotation = rotation;
                }
            }
        }
        return bestRotation;
    }

    /**
     * Computes the residual of a rotation with respect to the planes. The sign of each output plane is the one
     * that best aligns its normal with the rotated input normal, and both normal and offset differences are
     * accumulated.
     *
     * @param rotation     rotation matrix to evaluate.
     * @param inNormals    matrix of input unit normals, one per row.
     * @param outNormals   matrix of output unit normals, one per row.
     * @param inDistances  input offsets.
     * @param outDistances output offsets.
     * @return sum of squared differences.
     */
    private static double residual(
            final Matrix rotation, final Matrix inNormals, final Matrix outNormals, final double[] inDistances,
            final double[] outDistances) {
        final var rotated = new double[NORMAL_LENGTH];
        var residual = 0.0;
        for (var k = 0; k < inDistances.length; k++) {
            PlaneEstimationHelper.rotate(rotation, inNormals, k, rotated);
            final var sign = PlaneEstimationHelper.dotProduct(outNormals, k, rotated) >= 0.0 ? 1.0 : -1.0;
            for (var i = 0; i < NORMAL_LENGTH; i++) {
                final var diff = sign * outNormals.getElementAt(k, i) - rotated[i];
                residual += diff * diff;
            }
            final var distanceDiff = sign * outDistances[k] - inDistances[k];
            residual += distanceDiff * distanceDiff;
        }
        return residual;
    }

    /**
     * Computes the norm of the cross product of the unit normals at provided rows.
     *
     * @param normals matrix of unit normals, one per row.
     * @param row1    first row.
     * @param row2    second row.
     * @return norm of the cross product.
     */
    private static double crossNorm(final Matrix normals, final int row1, final int row2) {
        final var x1 = normals.getElementAt(row1, 0);
        final var y1 = normals.getElementAt(row1, 1);
        final var z1 = normals.getElementAt(row1, 2);
        final var x2 = normals.getElementAt(row2, 0);
        final var y2 = normals.getElementAt(row2, 1);
        final var z2 = normals.getElementAt(row2, 2);
        final var cx = y1 * z2 - z1 * y2;
        final var cy = z1 * x2 - x1 * z2;
        final var cz = x1 * y2 - y1 * x2;
        return Math.sqrt(cx * cx + cy * cy + cz * cz);
    }

    /**
     * Internal method to set lists of planes to be used to estimate a 3D rotation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPlanes  list of input planes.
     * @param outputPlanes list of output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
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
