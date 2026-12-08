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
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Rotation3D;

import java.util.Arrays;
import java.util.List;

/**
 * Estimator of a 3D rotation about the origin based on point correspondences.
 * The estimated rotation R minimizes the sum of squared distances between R * p(i) and q(i), where p(i) are the
 * input points and q(i) the output points.
 * This estimator uses the Kabsch algorithm without centering the points, because the rotation is about the origin
 * (no translation is estimated). The cross-covariance matrix M = sum(p(i) * q(i)^T) is decomposed using SVD as
 * M = U * S * V^T, and the rotation is R = V * diag(1, 1, det(V * U^T)) * U^T, which guarantees that a proper
 * rotation (determinant +1) is obtained even for planar or noisy data.
 * A minimum of 2 matched input/output points that are not collinear with the origin is required. If more points
 * are provided, an LMSE (Least Mean Squared Error) solution is found.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * Based on: <a href="https://en.wikipedia.org/wiki/Kabsch_algorithm">https://en.wikipedia.org/wiki/Kabsch_algorithm</a>
 */
public class PointCorrespondenceRotation3DEstimator {

    /**
     * Minimum required number of matched points.
     */
    public static final int MINIMUM_SIZE = 2;

    /**
     * Relative threshold of the second singular value respect to the largest one below which points are considered
     * to be collinear with the origin (the rotation is then not unique).
     */
    private static final double RANK_TOLERANCE = 1e-9;

    /**
     * 3D input points.
     */
    private List<Point3D> inputPoints;

    /**
     * 3D output points.
     */
    private List<Point3D> outputPoints;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    private PointCorrespondenceRotation3DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public PointCorrespondenceRotation3DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputPoints  3D input points.
     * @param outputPoints 3D output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than 2.
     */
    public PointCorrespondenceRotation3DEstimator(final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation starts or ends.
     */
    public PointCorrespondenceRotation3DEstimator(final PointCorrespondenceRotation3DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener     listener to be notified of events such as when estimation starts or ends.
     * @param inputPoints  3D input points.
     * @param outputPoints 3D output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than 2.
     */
    public PointCorrespondenceRotation3DEstimator(
            final PointCorrespondenceRotation3DEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        this.listener = listener;
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Returns list of input points to be used to estimate the rotation.
     * Each input point is matched with the output point located at the same position.
     *
     * @return list of input points.
     */
    public List<Point3D> getInputPoints() {
        return inputPoints;
    }

    /**
     * Returns list of output points to be used to estimate the rotation.
     * Each output point is matched with the input point located at the same position.
     *
     * @return list of output points.
     */
    public List<Point3D> getOutputPoints() {
        return outputPoints;
    }

    /**
     * Sets lists of matched points to be used to estimate the rotation.
     *
     * @param inputPoints  list of input points.
     * @param outputPoints list of output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is already in progress.
     */
    public void setPoints(final List<Point3D> inputPoints, final List<Point3D> outputPoints) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Returns listener to be notified of events such as when estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public PointCorrespondenceRotation3DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final PointCorrespondenceRotation3DEstimatorListener listener) throws LockedException {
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
     * Indicates if estimator is ready to start the rotation estimation.
     * This is true when input data (i.e. lists of matched points) are provided and a minimum of
     * {@link #MINIMUM_SIZE} points are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPoints != null && outputPoints != null && inputPoints.size() == outputPoints.size()
                && inputPoints.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a 3D rotation about the origin using the lists of matched input and output points.
     *
     * @return estimated rotation.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPointsException if rotation cannot be estimated because points are degenerate (collinear
     *                                   with the origin) or due to numerical instabilities.
     */
    public MatrixRotation3D estimate() throws LockedException, NotReadyException, CoincidentPointsException {
        final var result = new MatrixRotation3D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a 3D rotation about the origin using the lists of matched input and output points.
     *
     * @param result instance of any rotation type where result will be stored.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPointsException if rotation cannot be estimated because points are degenerate (collinear
     *                                   with the origin) or due to numerical instabilities.
     */
    public void estimate(final Rotation3D result) throws LockedException, NotReadyException,
            CoincidentPointsException {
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

            final var m = new Matrix(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                    Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH);
            final var n = inputPoints.size();
            for (var k = 0; k < n; k++) {
                final var p = inputPoints.get(k);
                final var q = outputPoints.get(k);
                final var px = p.getInhomX();
                final var py = p.getInhomY();
                final var pz = p.getInhomZ();
                final var qx = q.getInhomX();
                final var qy = q.getInhomY();
                final var qz = q.getInhomZ();

                // M += p * q^T
                m.setElementAt(0, 0, m.getElementAt(0, 0) + px * qx);
                m.setElementAt(0, 1, m.getElementAt(0, 1) + px * qy);
                m.setElementAt(0, 2, m.getElementAt(0, 2) + px * qz);
                m.setElementAt(1, 0, m.getElementAt(1, 0) + py * qx);
                m.setElementAt(1, 1, m.getElementAt(1, 1) + py * qy);
                m.setElementAt(1, 2, m.getElementAt(1, 2) + py * qz);
                m.setElementAt(2, 0, m.getElementAt(2, 0) + pz * qx);
                m.setElementAt(2, 1, m.getElementAt(2, 1) + pz * qy);
                m.setElementAt(2, 2, m.getElementAt(2, 2) + pz * qz);
            }

            final var decomposer = new SingularValueDecomposer(m);
            decomposer.decompose();

            // rank must be at least 2 (otherwise rotation is not unique)
            final var singularValues = decomposer.getSingularValues().clone();
            Arrays.sort(singularValues);
            final var largest = singularValues[singularValues.length - 1];
            final var second = singularValues[singularValues.length - 2];
            if (Double.isNaN(largest) || largest <= 0.0 || second <= RANK_TOLERANCE * largest) {
                throw new CoincidentPointsException();
            }

            final var u = decomposer.getU();
            final var v = decomposer.getV();

            // R = V * U^T
            final var ut = u.transposeAndReturnNew();
            final var r = v.multiplyAndReturnNew(ut);

            if (Utils.det(r) < 0.0) {
                // R = V * diag(1, 1, -1) * U^T (flip sign of last column of V)
                for (var i = 0; i < Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH; i++) {
                    v.setElementAt(i, 2, -v.getElementAt(i, 2));
                }
                v.multiply(ut, r);
            }

            result.fromInhomogeneousMatrix(r);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
        } catch (final AlgebraException | InvalidRotationMatrixException | RuntimeException e) {
            throw new CoincidentPointsException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Internal method to set lists of points to be used to estimate the rotation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPoints  list of input points.
     * @param outputPoints list of output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    private void internalSetPoints(final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        if (inputPoints.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        if (inputPoints.size() != outputPoints.size()) {
            throw new IllegalArgumentException();
        }
        this.inputPoints = inputPoints;
        this.outputPoints = outputPoints;
    }
}
