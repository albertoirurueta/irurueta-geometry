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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.WeightSelection;
import com.irurueta.sorting.SortingException;

import java.util.List;

/**
 * Estimates a lens distortion using weighted points, so that points assumed to have a better quality are more
 * relevant.
 * <p>
 * Weights multiply the residuals (the difference between the measured and the predicted distorted point), so each
 * squared distance is multiplied by the squared weight. If the noise of a measured point has standard deviation
 * {@code sigma}, the optimal weight is {@code 1 / sigma}. Only relative weights matter: scaling all of them does
 * not change the result. Only the {@code maxPoints} points selected by the weights are used (see
 * {@link #getMaxPoints()} and {@link #isSortWeightsEnabled()}).
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
public class WeightedDistortionEstimator extends DistortionEstimator {

    /**
     * Default number of points to be weighted and taken into account.
     */
    public static final int DEFAULT_MAX_POINTS = 50;

    /**
     * Indicates if weights are sorted by default so that largest weighted points are used first.
     */
    public static final boolean DEFAULT_SORT_WEIGHTS = true;

    /**
     * Maximum number of points to be weighted and taken into account.
     */
    private int maxPoints = DEFAULT_MAX_POINTS;

    /**
     * Indicates if weights are sorted so that largest weighted points are used first.
     */
    private boolean sortWeights = DEFAULT_SORT_WEIGHTS;

    /**
     * Weights of each pair of points.
     */
    private double[] weights;

    /**
     * Constructor.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public WeightedDistortionEstimator(final DistortionKind kind) {
        super(kind);
    }

    /**
     * Constructor.
     *
     * @param kind     kind of distortion to be estimated.
     * @param listener listener to be notified of events.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public WeightedDistortionEstimator(final DistortionKind kind, final DistortionEstimatorListener listener) {
        super(kind, listener);
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param weights           weight of each pair of points. The larger, the more relevant.
     * @throws IllegalArgumentException if kind is not valid, or points or weights are null, have different sizes
     *                                  or fewer points than the minimum of the kind.
     */
    public WeightedDistortionEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
                                       final List<Point2D> undistortedPoints, final double[] weights) {
        super(kind);
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param weights           weight of each pair of points. The larger, the more relevant.
     * @param listener          listener to be notified of events.
     * @throws IllegalArgumentException if kind is not valid, or points or weights are null, have different sizes
     *                                  or fewer points than the minimum of the kind.
     */
    public WeightedDistortionEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
                                       final List<Point2D> undistortedPoints, final double[] weights,
                                       final DistortionEstimatorListener listener) {
        super(kind, listener);
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
    }

    /**
     * Sets the points and their weights.
     *
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param weights           weight of each pair of points. The larger, the more relevant.
     * @throws LockedException          if this estimator is locked.
     * @throws IllegalArgumentException if points or weights are null, have different sizes or fewer points than the
     *                                  minimum of the kind.
     */
    public void setPointsAndWeights(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                    final double[] weights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
    }

    /**
     * Indicates whether points and weights are valid.
     *
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param weights           weights.
     * @return true if valid, false otherwise.
     */
    public boolean areValidPointsAndWeights(final List<Point2D> distortedPoints,
                                            final List<Point2D> undistortedPoints, final double[] weights) {
        return weights != null && areValidPoints(distortedPoints, undistortedPoints)
                && weights.length == distortedPoints.size();
    }

    /**
     * Gets the weights.
     *
     * @return weights.
     */
    public double[] getWeights() {
        return weights;
    }

    /**
     * Indicates whether weights are available.
     *
     * @return true if available, false otherwise.
     */
    public boolean areWeightsAvailable() {
        return weights != null;
    }

    /**
     * Gets the maximum number of points to be weighted and taken into account.
     *
     * @return maximum number of points.
     */
    public int getMaxPoints() {
        return maxPoints;
    }

    /**
     * Sets the maximum number of points to be weighted and taken into account.
     *
     * @param maxPoints maximum number of points.
     * @throws LockedException          if this estimator is locked.
     * @throws IllegalArgumentException if the value is smaller than the minimum number of points of the kind.
     */
    public void setMaxPoints(final int maxPoints) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxPoints < getMinNumberOfPoints()) {
            throw new IllegalArgumentException();
        }
        this.maxPoints = maxPoints;
    }

    /**
     * Indicates whether weights are sorted so that largest weighted points are used first.
     *
     * @return true if sorted, false otherwise.
     */
    public boolean isSortWeightsEnabled() {
        return sortWeights;
    }

    /**
     * Specifies whether weights are sorted so that largest weighted points are used first.
     *
     * @param sortWeights true to sort weights.
     * @throws LockedException if this estimator is locked.
     */
    public void setSortWeightsEnabled(final boolean sortWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.sortWeights = sortWeights;
    }

    /**
     * Sets the kind of distortion. Points and weights are kept, and the maximum number of points is increased to
     * the minimum of the new kind when it is smaller.
     *
     * @param kind kind of distortion.
     * @throws LockedException          if this estimator is locked.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    @Override
    public void setKind(final DistortionKind kind) throws LockedException {
        super.setKind(kind);
        maxPoints = Math.max(maxPoints, getMinNumberOfPoints());
    }

    /**
     * Indicates whether this estimator is ready: points valid for the kind and weights of the same size.
     *
     * @return true if ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && areWeightsAvailable() && weights.length == distortedPoints.size();
    }

    /**
     * Estimates the distortion.
     *
     * @return estimated distortion, of the class that corresponds to the kind.
     * @throws LockedException              if this estimator is locked.
     * @throws NotReadyException            if input has not been provided.
     * @throws DistortionEstimatorException if a numerical error occurs (for instance, degenerate points).
     */
    @Override
    public NormalizedDistortion estimate() throws LockedException, NotReadyException, DistortionEstimatorException {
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

            final var selection = WeightSelection.selectWeights(weights, sortWeights, maxPoints);
            final var result = fit(weights, selection.getSelected());

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
            return result;
        } catch (final SortingException e) {
            throw new DistortionEstimatorException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Gets the type of estimator.
     *
     * @return type of estimator.
     */
    @Override
    public DistortionEstimatorType getType() {
        return DistortionEstimatorType.WEIGHTED_DISTORTION_ESTIMATOR;
    }

    /**
     * Sets the points and weights without checking whether this estimator is locked.
     *
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param weights           weights.
     * @throws IllegalArgumentException if they are not valid.
     */
    private void internalSetPointsAndWeights(final List<Point2D> distortedPoints,
                                             final List<Point2D> undistortedPoints, final double[] weights) {
        if (!areValidPointsAndWeights(distortedPoints, undistortedPoints, weights)) {
            throw new IllegalArgumentException();
        }
        this.distortedPoints = distortedPoints;
        this.undistortedPoints = undistortedPoints;
        this.weights = weights;
    }
}
