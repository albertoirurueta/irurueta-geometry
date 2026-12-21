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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.refiners.DistortionRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best lens distortion of a given
 * {@link DistortionKind} for provided collections of matched distorted and undistorted 2D points, expressed in
 * normalised coordinates. Implementations of this class should be able to detect and discard outliers in order to
 * find the best solution.
 * <p>
 * {@link DistortionKind#BROWN_RADIAL_DISTORTION} is not supported: {@link RadialDistortionRobustEstimator} must be
 * used instead. The estimated {@link NormalizedDistortion} can be cast to the class of the kind when typed getters
 * are needed.
 * <p>
 * Each subset of points has {@link #getPreliminarySubsetSize()} points, which by default is the minimum number of
 * points of the kind ({@link DistortionEstimator#getMinNumberOfPoints(DistortionKind)}) plus
 * {@link #DEFAULT_EXTRA_SUBSET_POINTS}. Using a few more points than the minimum makes each preliminary solution much
 * less sensitive to noise, with a similar number of iterations. Once the best model is found, by default the
 * parameters are refined over the inliers (see {@link DistortionRefiner}), which can be disabled with
 * {@link #setResultRefined(boolean)}.
 * <p>
 * Thresholds are expressed in normalised coordinates, and the estimators have been tested with 20% of outliers. The
 * methods based on the median (LMedS and PROMedS) need less than 50% of outliers.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-robust.html">Distortion estimators: robust estimators and refiners</a>.
 */
public abstract class DistortionRobustEstimator {
    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Default amount of progress variation before notifying a change in
     * estimation progress. By default, this is set to 5%.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Minimum allowed value for progress delta.
     */
    public static final float MIN_PROGRESS_DELTA = 0.0f;

    /**
     * Maximum allowed value for progress delta.
     */
    public static final float MAX_PROGRESS_DELTA = 1.0f;

    /**
     * Constant defining default confidence of the estimated result, which is
     * 99%. This means that with a probability of 99% estimation will be
     * accurate because chosen sub-samples will be inliers.
     */
    public static final double DEFAULT_CONFIDENCE = 0.99;

    /**
     * Default maximum allowed number of iterations.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 5000;

    /**
     * Minimum allowed confidence value.
     */
    public static final double MIN_CONFIDENCE = 0.0;

    /**
     * Maximum allowed confidence value.
     */
    public static final double MAX_CONFIDENCE = 1.0;

    /**
     * Minimum allowed number of iterations.
     */
    public static final int MIN_ITERATIONS = 1;

    /**
     * Indicates that result is refined by default using all the found inliers.
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is not kept by default after the refinement.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = false;

    /**
     * Number of points added to the minimum number of points of the kind to obtain the default size of the subsets
     * of points used to estimate each preliminary solution.
     */
    public static final int DEFAULT_EXTRA_SUBSET_POINTS = 2;

    /**
     * Maximum number of times that the result is refined, selecting again the inliers after each refinement.
     */
    public static final int MAX_REFINEMENT_PASSES = 10;

    /**
     * Factor applied to the threshold to select the inliers after the first refinement. It decreases by one on each
     * pass until the threshold is the nominal one.
     */
    private static final int INITIAL_THRESHOLD_FACTOR = 3;

    /**
     * List of distorted points (aka measured points).
     */
    protected List<Point2D> distortedPoints;

    /**
     * List of undistorted points (aka ideal points).
     */
    protected List<Point2D> undistortedPoints;

    /**
     * Listener to be notified of events such as when estimation starts, ends or its progress significantly changes.
     */
    protected DistortionRobustEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    protected boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during estimation.
     */
    protected float progressDelta;

    /**
     * Seed used to initialize the random sampling of subsets of samples of the inner robust estimator.
     * A null value means that sampling is not seeded and is not reproducible.
     */
    protected Long seed;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is equivalent to 100%). The amount of
     * confidence indicates the probability that the estimated result is correct. Usually this value will be close
     * to 1.0, but not exactly 1.0.
     */
    protected double confidence;

    /**
     * Maximum allowed number of iterations. When the maximum number of iterations is exceeded, result will not be
     * available, however an approximate result will be available for retrieval.
     */
    protected int maxIterations;

    /**
     * Data related to inliers found after estimation.
     */
    protected InliersData inliersData;

    /**
     * Indicates whether the result must be refined using all the found inliers.
     */
    protected boolean refineResult;

    /**
     * Indicates whether covariance must be kept after refining the result.
     */
    protected boolean keepCovariance;

    /**
     * Estimated covariance of the estimated distortion parameters.
     */
    protected Matrix covariance;

    /**
     * Kind of distortion to be estimated.
     */
    private DistortionKind kind;

    /**
     * Number of points of each subset used to estimate preliminary solutions.
     */
    private int preliminarySubsetSize;

    /**
     * Constructor.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    protected DistortionRobustEstimator(final DistortionKind kind) {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        refineResult = DEFAULT_REFINE_RESULT;
        keepCovariance = DEFAULT_KEEP_COVARIANCE;
        internalSetKind(kind);
    }

    /**
     * Constructor.
     *
     * @param kind     kind of distortion to be estimated.
     * @param listener listener to be notified of events such as when
     *                 estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    protected DistortionRobustEstimator(final DistortionKind kind, final DistortionRobustEstimatorListener listener) {
        this(kind);
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or
     *                                  if provided lists of points don't have the same size or their size is
     *                                  smaller than the minimum number of points of the kind.
     */
    protected DistortionRobustEstimator(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        this(kind);
        internalSetPoints(distortedPoints, undistortedPoints);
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
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or
     *                                  if provided lists of points don't have the same size or their size is
     *                                  smaller than the minimum number of points of the kind.
     */
    protected DistortionRobustEstimator(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final DistortionRobustEstimatorListener listener) {
        this(kind, listener);
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Gets kind of distortion to be estimated.
     *
     * @return kind of distortion.
     */
    public DistortionKind getKind() {
        return kind;
    }

    /**
     * Sets kind of distortion to be estimated. Points are kept, and the size of the subsets is restored to its
     * default value for the new kind.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     * @throws LockedException          if this estimator is locked because an estimation is being computed.
     */
    public void setKind(final DistortionKind kind) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetKind(kind);
    }

    /**
     * Gets the minimum number of points required by the current kind.
     *
     * @return minimum number of points.
     */
    public int getMinNumberOfPoints() {
        return DistortionEstimator.getMinNumberOfPoints(kind);
    }

    /**
     * Gets the number of points of each subset used to estimate preliminary solutions.
     * By default, this is the minimum number of points of the kind plus {@link #DEFAULT_EXTRA_SUBSET_POINTS}.
     *
     * @return number of points of each subset.
     */
    public int getPreliminarySubsetSize() {
        return preliminarySubsetSize;
    }

    /**
     * Sets the number of points of each subset used to estimate preliminary solutions.
     *
     * @param preliminarySubsetSize number of points of each subset.
     * @throws IllegalArgumentException if the value is smaller than the minimum number of points of the kind.
     * @throws LockedException          if this estimator is locked because an estimation is being computed.
     */
    public void setPreliminarySubsetSize(final int preliminarySubsetSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (preliminarySubsetSize < getMinNumberOfPoints()) {
            throw new IllegalArgumentException();
        }
        this.preliminarySubsetSize = preliminarySubsetSize;
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public DistortionRobustEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final DistortionRobustEstimatorListener listener) throws LockedException {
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
     * Indicates if this instance is locked because estimation is being computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Returns amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @return amount of progress variation before notifying a progress change
     * during estimation.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @param progressDelta amount of progress variation before notifying a
     *                      progress change during estimation.
     * @throws IllegalArgumentException if progress delta is less than zero or
     *                                  greater than 1.
     * @throws LockedException          if this estimator is locked because an estimation
     *                                  is being computed.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (progressDelta < MIN_PROGRESS_DELTA || progressDelta > MAX_PROGRESS_DELTA) {
            throw new IllegalArgumentException();
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Gets the seed used for random sampling of subsets of samples.
     *
     * @return seed, or null if sampling is not seeded.
     */
    public Long getSeed() {
        return seed;
    }

    /**
     * Sets the seed used for random sampling of subsets of samples.
     * A non-null seed is applied again at the start of each estimation, so the same seed and the same
     * data always give the same result. A null value (the default) restores unseeded, non-reproducible sampling.
     *
     * @param seed seed to be set, or null to disable seeding.
     * @throws LockedException if this estimator is locked because an estimation is being computed.
     */
    public void setSeed(final Long seed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.seed = seed;
    }

    /**
     * Returns amount of confidence expressed as a value between 0.0 and 1.0
     * (which is equivalent to 100%). The amount of confidence indicates the
     * probability that the estimated result is correct. Usually this value will
     * be close to 1.0, but not exactly 1.0.
     *
     * @return amount of confidence as a value between 0.0 and 1.0.
     */
    public double getConfidence() {
        return confidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which
     * is equivalent to 100%). The amount of confidence indicates the
     * probability that the estimated result is correct. Usually this value will
     * be close to 1.0, but not exactly 1.0.
     *
     * @param confidence confidence to be set as a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and
     *                                  1.0.
     * @throws LockedException          if this estimator is locked because an estimator
     *                                  is being computed.
     */
    public void setConfidence(final double confidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (confidence < MIN_CONFIDENCE || confidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.confidence = confidence;
    }

    /**
     * Returns maximum allowed number of iterations. If maximum allowed number
     * of iterations is achieved without converging to a result when calling
     * estimate(), a RobustEstimatorException will be raised.
     *
     * @return maximum allowed number of iterations.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum allowed number of iterations. When the maximum number of
     * iterations is exceeded, result will not be available, however an
     * approximate result will be available for retrieval
     *
     * @param maxIterations maximum allowed number of iterations to be set.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if this estimator is locked because an estimation
     *                                  is being computed.
     */
    public void setMaxIterations(final int maxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.maxIterations = maxIterations;
    }

    /**
     * Sets list of corresponding distorted and undistorted points.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than the minimum number of points of the kind.
     */
    public void setPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Returns list of distorted points. Distorted points are obtained after
     * distortion is applied to an undistorted point.
     *
     * @return list of distorted points.
     */
    public List<Point2D> getDistortedPoints() {
        return distortedPoints;
    }

    /**
     * Returns list of undistorted points.
     *
     * @return list of undistorted points.
     */
    public List<Point2D> getUndistortedPoints() {
        return undistortedPoints;
    }

    /**
     * Indicates if lists of corresponding points have already been provided and
     * are available for retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean arePointsAvailable() {
        return distortedPoints != null && undistortedPoints != null;
    }

    /**
     * Indicates if this estimator is ready to start the estimation.
     * This is true when lists of points are provided, having equal size and
     * at least as many points as the size of the subsets ({@link #getPreliminarySubsetSize()}).
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return arePointsAvailable() && areValidPoints(distortedPoints, undistortedPoints)
                && distortedPoints.size() >= preliminarySubsetSize;
    }

    /**
     * Gets data related to inliers found after estimation.
     * When the result has been refined, inliers and residuals are the ones of the returned distortion, and inliers are
     * the points whose residual is not greater than {@link #getRefinementInlierThreshold()}. Otherwise, this is the
     * data provided by the robust method.
     *
     * @return data related to inliers found after estimation, or null if not available.
     */
    public InliersData getInliersData() {
        return inliersData;
    }

    /**
     * Indicates whether the result must be refined using a linear least squares fit over the inliers.
     * By default, this is {@link #DEFAULT_REFINE_RESULT}.
     *
     * @return true if result must be refined, false otherwise.
     */
    public boolean isResultRefined() {
        return refineResult;
    }

    /**
     * Specifies whether the result must be refined using a linear least squares fit over the inliers.
     *
     * @param refineResult true if result must be refined, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setResultRefined(final boolean refineResult) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refineResult = refineResult;
    }

    /**
     * Indicates whether covariance must be kept after refining the result.
     * This is only taken into account when the result is refined.
     * By default, this is {@link #DEFAULT_KEEP_COVARIANCE}.
     *
     * @return true if covariance must be kept, false otherwise.
     */
    public boolean isCovarianceKept() {
        return keepCovariance;
    }

    /**
     * Specifies whether covariance must be kept after refining the result.
     * This is only taken into account when the result is refined.
     *
     * @param keepCovariance true if covariance must be kept, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setCovarianceKept(final boolean keepCovariance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.keepCovariance = keepCovariance;
    }

    /**
     * Gets the covariance of the estimated distortion parameters.
     * It is only available when the result has been refined and covariance is kept.
     *
     * @return estimated covariance, or null if not available.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Returns quality scores corresponding to each point.
     * The larger the score value the better the quality of the point measure.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each point.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each point.
     * The larger the score value the better the quality of the point sample.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each sampled point.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 3 samples).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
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
    public abstract NormalizedDistortion estimate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Creates a robust estimator of the given kind using provided robust method.
     *
     * @param kind   kind of distortion to be estimated.
     * @param method method of a robust estimator algorithm to estimate the best distortion.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    public static DistortionRobustEstimator create(final DistortionKind kind, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDistortionRobustEstimator(kind);
            case MSAC -> new MSACDistortionRobustEstimator(kind);
            case PROSAC -> new PROSACDistortionRobustEstimator(kind);
            case PROMEDS -> new PROMedSDistortionRobustEstimator(kind);
            default -> new RANSACDistortionRobustEstimator(kind);
        };
    }

    /**
     * Creates a robust estimator of the given kind using provided points, quality scores and robust method.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each pair of matched points. Only used by PROSAC and
     *                          PROMedS.
     * @param method            method of a robust estimator algorithm to estimate the best distortion.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if
     *                                  points or quality scores are not valid.
     */
    public static DistortionRobustEstimator create(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            case MSAC -> new MSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            case PROSAC -> new PROSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints,
                    qualityScores);
            case PROMEDS -> new PROMedSDistortionRobustEstimator(kind, distortedPoints, undistortedPoints,
                    qualityScores);
            default -> new RANSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
        };
    }

    /**
     * Creates a robust estimator of the given kind using provided points and robust method.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @param method            method of a robust estimator algorithm to estimate the best distortion.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if
     *                                  points are not valid.
     */
    public static DistortionRobustEstimator create(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            case MSAC -> new MSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            case PROSAC -> new PROSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            case PROMEDS -> new PROMedSDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
            default -> new RANSACDistortionRobustEstimator(kind, distortedPoints, undistortedPoints);
        };
    }

    /**
     * Creates a robust estimator of the given kind using the default robust method.
     *
     * @param kind kind of distortion to be estimated.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    public static DistortionRobustEstimator create(final DistortionKind kind) {
        return create(kind, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a robust estimator of the given kind using provided points, quality scores and the default robust
     * method.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each pair of matched points.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if
     *                                  points or quality scores are not valid.
     */
    public static DistortionRobustEstimator create(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final double[] qualityScores) {
        return create(kind, distortedPoints, undistortedPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a robust estimator of the given kind using provided points and the default robust method.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @return an instance of a robust estimator.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, or if
     *                                  points are not valid.
     */
    public static DistortionRobustEstimator create(
            final DistortionKind kind, final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        return create(kind, distortedPoints, undistortedPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Checks whether provided lists of points are valid for the current kind.
     *
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @return true if lists of points are valid, false otherwise.
     */
    public boolean areValidPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        return distortedPoints != null && undistortedPoints != null
                && distortedPoints.size() == undistortedPoints.size()
                && distortedPoints.size() >= getMinNumberOfPoints();
    }

    /**
     * Gets standard deviation used for the refinement, which only scales the covariance.
     *
     * @return standard deviation used for the refinement.
     */
    protected abstract double getRefinementStandardDeviation();

    /**
     * Attempts to refine the estimated distortion using all the found inliers.
     * The refinement is repeated, up to {@link #MAX_REFINEMENT_PASSES} times, selecting again the inliers with the
     * refined distortion, because the preliminary solution of a subset of few points can leave out many true inliers
     * (typically when the robust method stops early). Inliers are the points whose residual is not greater than 3, 2
     * and then 1 times {@link #getRefinementInlierThreshold()} after the first, the second and the following passes.
     * When the result is refined, {@link #getInliersData()} is replaced by the data of the refined distortion.
     * If the refinement is disabled, fails or does not improve the result, the provided distortion is returned.
     *
     * @param distortion distortion to be refined.
     * @return refined distortion, or the provided one if refinement is not enabled, fails or does not improve the
     * result.
     */
    protected NormalizedDistortion attemptRefine(final NormalizedDistortion distortion) {
        if (!refineResult) {
            return distortion;
        }

        var current = distortion;
        InliersData refinedInliersData = null;
        BitSet previousInliers = null;
        try {
            var refiner = new DistortionRefiner(current, keepCovariance, getInliersData(), undistortedPoints,
                    distortedPoints, getRefinementStandardDeviation());
            for (var pass = 0; pass < MAX_REFINEMENT_PASSES; pass++) {
                final var result = (NormalizedDistortion) Distortion.create(kind, new double[kind.getNumParameters()]);
                final var improved = refiner.refine(result);
                if (keepCovariance && (improved || pass == 0)) {
                    // keep covariance, also when the first refinement does not improve the result (e.g. exact
                    // inliers), as the radial distortion estimators do
                    covariance = refiner.getCovariance();
                }
                if (!improved) {
                    break;
                }

                // select the inliers of the refined distortion for the next pass
                final var total = distortedPoints.size();
                final var inliers = new BitSet(total);
                final var nominalInliers = new BitSet(total);
                final var residuals = new double[total];
                final var testPoint = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);
                // the threshold is wider on the first passes, because a model estimated from few points can be
                // far from the real one, and it decreases to the nominal one once the model is closer
                final var nominalThreshold = getRefinementInlierThreshold();
                final var threshold = Math.max(1.0, INITIAL_THRESHOLD_FACTOR - pass) * nominalThreshold;
                for (var i = 0; i < total; i++) {
                    residuals[i] = computeResidual(result, i, testPoint);
                    inliers.set(i, residuals[i] <= threshold);
                    nominalInliers.set(i, residuals[i] <= nominalThreshold);
                }
                current = result;
                refinedInliersData = new RefinedInliersData(nominalInliers, residuals);

                final var numInliers = inliers.cardinality();
                if (numInliers < preliminarySubsetSize
                        || (pass >= INITIAL_THRESHOLD_FACTOR - 1 && inliers.equals(previousInliers))) {
                    break;
                }
                previousInliers = inliers;
                refiner = new DistortionRefiner(current, keepCovariance, inliers, residuals, numInliers,
                        undistortedPoints, distortedPoints, getRefinementStandardDeviation());
            }
        } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
            // refinement failed, so we keep the last valid value
        }

        if (refinedInliersData != null) {
            // this is done at the end, because the thresholds depend on the data of the robust method
            inliersData = refinedInliersData;
        }
        return current;
    }

    /**
     * Gets the maximum residual of a point to be considered an inlier when the result is refined again.
     * By default, this is the standard deviation used for the refinement.
     *
     * @return maximum residual of an inlier.
     */
    protected double getRefinementInlierThreshold() {
        return getRefinementStandardDeviation();
    }

    /**
     * Computes the distance between the distorted point and the undistorted one distorted with provided distortion.
     *
     * @param distortion distortion to be tested.
     * @param i          index of the pair of points.
     * @param testPoint  point to be reused.
     * @return distance between distorted points, or {@link Double#MAX_VALUE} if the distortion is not defined at the
     * point.
     */
    private double computeResidual(final NormalizedDistortion distortion, final int i, final Point2D testPoint) {
        try {
            distortion.distort(undistortedPoints.get(i), testPoint);
        } catch (final NotSupportedException | DistortionException e) {
            // the model cannot distort the point
            return Double.MAX_VALUE;
        }
        final var residual = testPoint.distanceTo(distortedPoints.get(i));
        return Double.isFinite(residual) ? residual : Double.MAX_VALUE;
    }

    /**
     * Sets the kind and restores the default size of the subsets.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if the kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    private void internalSetKind(final DistortionKind kind) {
        if (kind == null || kind == DistortionKind.BROWN_RADIAL_DISTORTION) {
            throw new IllegalArgumentException(
                    "Unsupported kind. Use RadialDistortionRobustEstimator for radial distortions");
        }
        this.kind = kind;
        preliminarySubsetSize = DistortionEstimator.getMinNumberOfPoints(kind) + DEFAULT_EXTRA_SUBSET_POINTS;
    }

    /**
     * Sets list of corresponding distorted and undistorted points.
     * This method does not check whether estimator is locked.
     *
     * @param distortedPoints   list of distorted points.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if provided lists of points don't have the same size or their size is
     *                                  smaller than the minimum number of points of the kind.
     */
    private void internalSetPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        if (!areValidPoints(distortedPoints, undistortedPoints)) {
            throw new IllegalArgumentException();
        }

        this.distortedPoints = distortedPoints;
        this.undistortedPoints = undistortedPoints;
    }

    /**
     * Listener of the robust estimators of irurueta-numerical, shared by all the robust estimation methods.
     * Subclasses only need to override the threshold and the quality scores.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<NormalizedDistortion>,
            MSACRobustEstimatorListener<NormalizedDistortion> {

        /**
         * Point to be reused when computing residuals.
         */
        private final Point2D testPoint = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);

        /**
         * Non-robust estimator used with each subset.
         */
        private final LMSEDistortionEstimator distortionEstimator = new LMSEDistortionEstimator(kind);

        /**
         * Subset of distorted (i.e. measured) points.
         */
        private final List<Point2D> subsetDistorted = new ArrayList<>();

        /**
         * Subset of undistorted (i.e. ideal) points.
         */
        private final List<Point2D> subsetUndistorted = new ArrayList<>();

        /**
         * Size of the subsets.
         */
        private final int subsetSize = preliminarySubsetSize;

        /**
         * Constructor.
         * The size of the subsets is the one set on the estimator at this moment.
         */
        RobustListener() {
        }

        /**
         * Returns total number of available samples (i.e. points).
         *
         * @return total number of available samples.
         */
        @Override
        public int getTotalSamples() {
            return distortedPoints.size();
        }

        /**
         * Returns number of samples of each subset.
         *
         * @return number of samples required for each subset.
         */
        @Override
        public int getSubsetSize() {
            return subsetSize;
        }

        @Override
        public void estimatePreliminarSolutions(
                final int[] samplesIndices, final List<NormalizedDistortion> solutions) {
            subsetDistorted.clear();
            subsetUndistorted.clear();
            for (var i = 0; i < subsetSize; i++) {
                subsetDistorted.add(distortedPoints.get(samplesIndices[i]));
                subsetUndistorted.add(undistortedPoints.get(samplesIndices[i]));
            }

            try {
                distortionEstimator.setPoints(subsetDistorted, subsetUndistorted);
                solutions.add(distortionEstimator.estimate());
            } catch (final Exception e) {
                // if anything fails, no solution is added
            }
        }

        @Override
        public double computeResidual(final NormalizedDistortion currentEstimation, final int i) {
            return DistortionRobustEstimator.this.computeResidual(currentEstimation, i, testPoint);
        }

        @Override
        public boolean isReady() {
            return DistortionRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<NormalizedDistortion> estimator) {
            if (listener != null) {
                listener.onEstimateStart(DistortionRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<NormalizedDistortion> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(DistortionRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<NormalizedDistortion> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(DistortionRobustEstimator.this, iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<NormalizedDistortion> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(DistortionRobustEstimator.this, progress);
            }
        }

        @Override
        public double getThreshold() {
            return 0.0;
        }

        @Override
        public double[] getQualityScores() {
            return null;
        }
    }

    /**
     * Inliers and residuals of a refined distortion.
     */
    private static final class RefinedInliersData extends InliersData {

        /**
         * Points considered inliers.
         */
        private final BitSet inliers;

        /**
         * Constructor.
         *
         * @param inliers   points considered inliers.
         * @param residuals residuals of all the points.
         */
        private RefinedInliersData(final BitSet inliers, final double[] residuals) {
            this.inliers = inliers;
            this.residuals = residuals;
            this.numInliers = inliers.cardinality();
        }

        /**
         * Gets the points considered inliers.
         *
         * @return points considered inliers.
         */
        @Override
        public BitSet getInliers() {
            return inliers;
        }
    }
}
