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
import com.irurueta.geometry.refiners.DistortionRefiner;
import com.irurueta.numerical.robust.MSACRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * Finds the best lens distortion for provided collections of 2D points using
 * MSAC algorithm.
 * <p>
 * By default, the result is refined over the inliers (see
 * {@link DistortionRefiner}), which can be disabled with {@link #setResultRefined(boolean)}.
 * It has been tested with 20% of outliers.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-robust.html">Distortion estimators: robust estimators and refiners</a>.
 */
public class MSACDistortionRobustEstimator extends DistortionRobustEstimator {

    /**
     * Constant defining default threshold to determine whether points are
     * inliers or not.
     * It is expressed in normalised coordinates, where 5e-3 is about 4 pixels
     * with a focal length of 800 (the value of 1.0 of the radial estimators is meant for pixels).
     */
    public static final double DEFAULT_THRESHOLD = 5e-3;

    /**
     * Minimum value that can be set as threshold.
     * Threshold must be strictly greater than 0.0.
     */
    public static final double MIN_THRESHOLD = 0.0;

    /**
     * Threshold to determine whether points are inliers or not when testing
     * possible estimation solutions.
     * The threshold refers to the amount of error (i.e. distance) a possible
     * solution has on a matched pair of points.
     */
    private double threshold;

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    public MSACDistortionRobustEstimator(final DistortionKind kind) {
        super(kind);
        threshold = DEFAULT_THRESHOLD;
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param listener          listener to be notified of events such as when
     *                          estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    public MSACDistortionRobustEstimator(final DistortionKind kind,
            final DistortionRobustEstimatorListener listener) {
        super(kind, listener);
        threshold = DEFAULT_THRESHOLD;
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if provided
     *                                  points or quality scores are not valid.
     */
    public MSACDistortionRobustEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints) {
        super(kind, distortedPoints, undistortedPoints);
        threshold = DEFAULT_THRESHOLD;
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param listener          listener to be notified of events such as when
     *                          estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if provided
     *                                  points or quality scores are not valid.
     */
    public MSACDistortionRobustEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints,
            final DistortionRobustEstimatorListener listener) {
        super(kind, distortedPoints, undistortedPoints, listener);
        threshold = DEFAULT_THRESHOLD;
    }

    /**
     * Returns threshold to determine whether points are inliers or not when
     * testing possible estimation solutions.
     * The threshold refers to the amount of error (i.e. Euclidean distance) a
     * possible solution has on projected 2D points.
     *
     * @return threshold to determine whether points are inliers or not when
     * testing possible estimation solutions.
     */
    public double getThreshold() {
        return threshold;
    }

    /**
     * Sets threshold to determine whether points are inliers or not when
     * testing possible estimation solutions.
     * The threshold refers to the amount of error (i.e. Euclidean distance) a
     * possible solution has on projected 2D points.
     *
     * @param threshold threshold to be set.
     * @throws IllegalArgumentException if provided value is equal or less than
     *                                  zero.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     */
    public void setThreshold(final double threshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (threshold <= MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }
        this.threshold = threshold;
    }

    /**
     * Estimates a lens distortion using a robust estimator and
     * the best set of matched 2D points found using the robust estimator.
     *
     * @return a lens distortion.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws NotReadyException        if provided input data is not enough to start
     *                                  the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    @SuppressWarnings("DuplicatedCode")
    @Override
    public NormalizedDistortion estimate() throws LockedException, NotReadyException, RobustEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }

        if (!isReady()) {
            throw new NotReadyException();
        }

        // the listener captures the current kind and subset size, so it is created on each estimation
        final var innerEstimator = new MSACRobustEstimator<>(new RobustListener() {
            @Override
            public double getThreshold() {
                return threshold;
            }
        });

        try {
            locked = true;
            inliersData = null;
            covariance = null;
            innerEstimator.setConfidence(confidence);
            innerEstimator.setMaxIterations(maxIterations);
            innerEstimator.setProgressDelta(progressDelta);
            innerEstimator.setSeed(seed);

            final var distortion = innerEstimator.estimate();
            inliersData = innerEstimator.getInliersData();
            return attemptRefine(distortion);
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        } catch (final com.irurueta.numerical.NotReadyException e) {
            throw new NotReadyException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    @Override
    public RobustEstimatorMethod getMethod() {
        return RobustEstimatorMethod.MSAC;
    }

    /**
     * Gets standard deviation used for the refinement, which is the threshold.
     *
     * @return standard deviation used for the refinement.
     */
    @Override
    protected double getRefinementStandardDeviation() {
        return threshold;
    }
}
