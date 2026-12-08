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

import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;

import java.util.List;

/**
 * Estimator of a 2D rotation around the origin based on point correspondences.
 * The rotation angle is the least squares solution of aligning input points with output points:
 * theta = atan2(sum(p_i x q_i), sum(p_i . q_i)), where p_i and q_i are the inhomogeneous
 * coordinates of the input and output points, respectively.
 * A minimum of 1 matched point (not located at the origin) is required. If all points are located
 * at the origin, the rotation is undefined and a {@link CoincidentPointsException} is raised.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a
 * single thread for performance reasons.
 */
public class PointCorrespondenceRotation2DEstimator {

    /**
     * Minimum required number of matched points.
     */
    public static final int MINIMUM_SIZE = 1;

    /**
     * Relative threshold below which the accumulated cross and dot products are considered zero.
     */
    private static final double RELATIVE_EPS = 1e-12;

    /**
     * 2D input points.
     */
    private List<Point2D> inputPoints;

    /**
     * 2D output points.
     */
    private List<Point2D> outputPoints;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    private PointCorrespondenceRotation2DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public PointCorrespondenceRotation2DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputPoints  2D input points.
     * @param outputPoints 2D output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their
     *                                  size is smaller than {@link #MINIMUM_SIZE}.
     */
    public PointCorrespondenceRotation2DEstimator(
            final List<Point2D> inputPoints, final List<Point2D> outputPoints) {
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation starts or ends.
     */
    public PointCorrespondenceRotation2DEstimator(final PointCorrespondenceRotation2DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener     listener to be notified of events such as when estimation starts or ends.
     * @param inputPoints  2D input points.
     * @param outputPoints 2D output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their
     *                                  size is smaller than {@link #MINIMUM_SIZE}.
     */
    public PointCorrespondenceRotation2DEstimator(
            final PointCorrespondenceRotation2DEstimatorListener listener,
            final List<Point2D> inputPoints, final List<Point2D> outputPoints) {
        this.listener = listener;
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Returns list of input points to be used to estimate the rotation.
     * Each input point is matched with the output point located at the same position.
     *
     * @return list of input points.
     */
    public List<Point2D> getInputPoints() {
        return inputPoints;
    }

    /**
     * Returns list of output points to be used to estimate the rotation.
     * Each output point is matched with the input point located at the same position.
     *
     * @return list of output points.
     */
    public List<Point2D> getOutputPoints() {
        return outputPoints;
    }

    /**
     * Sets lists of matched points to be used to estimate the rotation.
     *
     * @param inputPoints  list of input points.
     * @param outputPoints list of output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their
     *                                  size is smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is already in progress.
     */
    public void setPoints(final List<Point2D> inputPoints, final List<Point2D> outputPoints) throws LockedException {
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
    public PointCorrespondenceRotation2DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final PointCorrespondenceRotation2DEstimatorListener listener) throws LockedException {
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
     * This is true when lists of matched points are provided and at least {@link #MINIMUM_SIZE}
     * points are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPoints != null && outputPoints != null && inputPoints.size() == outputPoints.size()
                && inputPoints.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a 2D rotation using the list of matched input and output 2D points.
     *
     * @return estimated rotation.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if input data has not yet been provided.
     * @throws CoincidentPointsException if all points are located at the origin, so that the
     *                                   rotation is undefined.
     */
    public Rotation2D estimate() throws LockedException, NotReadyException, CoincidentPointsException {
        final var result = new Rotation2D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a 2D rotation using the list of matched input and output 2D points and stores the
     * result into provided instance.
     *
     * @param result instance where estimated rotation will be stored.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if input data has not yet been provided.
     * @throws CoincidentPointsException if all points are located at the origin, so that the
     *                                   rotation is undefined.
     */
    public void estimate(final Rotation2D result) throws LockedException, NotReadyException,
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

            var cross = 0.0;
            var dot = 0.0;
            var scale = 0.0;
            final var n = inputPoints.size();
            for (var i = 0; i < n; i++) {
                final var p = inputPoints.get(i);
                final var q = outputPoints.get(i);
                final var px = p.getInhomX();
                final var py = p.getInhomY();
                final var qx = q.getInhomX();
                final var qy = q.getInhomY();
                cross += px * qy - py * qx;
                dot += px * qx + py * qy;
                scale += Math.hypot(px, py) * Math.hypot(qx, qy);
            }

            final var norm = Math.hypot(cross, dot);
            if (Double.isNaN(norm) || norm <= RELATIVE_EPS * scale || norm == 0.0) {
                throw new CoincidentPointsException();
            }

            result.setTheta(Math.atan2(cross, dot));

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
        } finally {
            locked = false;
        }
    }

    /**
     * Internal method to set lists of points. This method does not check whether estimator is locked.
     *
     * @param inputPoints  list of input points.
     * @param outputPoints list of output points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their
     *                                  size is smaller than {@link #MINIMUM_SIZE}.
     */
    private void internalSetPoints(final List<Point2D> inputPoints, final List<Point2D> outputPoints) {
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
