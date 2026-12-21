/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.refiners.RadialDistortionRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best
 * RadialDistortion for provided collections of matched distorted and
 * undistorted 2D points.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Each minimal sample has as many points as radial distortion coefficients to be estimated
 * ({@link #getNumKParams()}). Once the best model is found, by default the coefficients are refined with a linear
 * least squares fit over the inliers (see {@link RadialDistortionRefiner}), which can be disabled with
 * {@link #setResultRefined(boolean)}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-robust.html">Distortion estimators: robust estimators and refiners</a>.
 */
public abstract class RadialDistortionRobustEstimator {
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
     * Minimum number of required point correspondences to estimate a radial
     * distortion.
     */
    public static final int MIN_NUMBER_OF_POINTS = 2;

    /**
     * Default number of radial distortion parameters.
     */
    public static final int DEFAULT_NUM_K_PARAMS = 2;

    /**
     * Minimum number of radial distortion parameters.
     */
    public static final int MIN_K_PARAMS = 1;

    /**
     * Indicates that result is refined by default using all the found inliers.
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is not kept by default after the refinement.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = false;

    /**
     * Defines default focal length if none is defined.
     */
    public static final double DEFAULT_FOCAL_LENGTH = 1.0;

    /**
     * Defines default skewness if none is defined.
     */
    public static final double DEFAULT_SKEW = 0.0;

    /**
     * List of distorted points (aka measured points).
     */
    protected List<Point2D> distortedPoints;

    /**
     * List of undistorted points (aka ideal points).
     */
    protected List<Point2D> undistortedPoints;

    /**
     * Distortion center.
     */
    protected Point2D distortionCenter;

    /**
     * Horizontal focal length expressed in pixels.
     */
    protected double horizontalFocalLength;

    /**
     * Vertical focal length expressed in pixels.
     */
    protected double verticalFocalLength;

    /**
     * Skew in pixels.
     */
    protected double skew;

    /**
     * Number of radial distortion parameters to estimate.
     */
    protected int numKParams;

    /**
     * Listener to be notified of events such as when estimation starts, ends
     * or its progress significantly changes.
     */
    protected RadialDistortionRobustEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being
     * computed.
     */
    protected boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during
     * estimation.
     */
    protected float progressDelta;

    /**
     * Seed used to initialize the random sampling of subsets of samples of the inner robust estimator.
     * A null value means that sampling is not seeded and is not reproducible.
     */
    protected Long seed;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%). The amount of confidence indicates the probability
     * that the estimated result is correct. Usually this value will be close
     * to 1.0, but not exactly 1.0.
     */
    protected double confidence;

    /**
     * Maximum allowed number of iterations. When the maximum number of
     * iterations is exceeded, result will not be available, however an
     * approximate result will be available for retrieval.
     */
    protected int maxIterations;

    /**
     * Data related to inliers found after estimation.
     */
    protected InliersData inliersData;

    /**
     * Indicates whether the result must be refined using a linear least squares fit over the inliers.
     */
    protected boolean refineResult;

    /**
     * Indicates whether covariance must be kept after refining the result.
     */
    protected boolean keepCovariance;

    /**
     * Estimated covariance of the estimated radial distortion coefficients, when available.
     */
    protected Matrix covariance;

    /**
     * Constructor.
     */
    protected RadialDistortionRobustEstimator() {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        horizontalFocalLength = verticalFocalLength = DEFAULT_FOCAL_LENGTH;
        skew = DEFAULT_SKEW;
        numKParams = DEFAULT_NUM_K_PARAMS;
        refineResult = DEFAULT_REFINE_RESULT;
        keepCovariance = DEFAULT_KEEP_COVARIANCE;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when
     *                 estimation starts, ends or its progress significantly changes.
     */
    protected RadialDistortionRobustEstimator(final RadialDistortionRobustEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MIN_NUMBER_OF_POINTS.
     */
    protected RadialDistortionRobustEstimator(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        this();
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param listener          listener to be notified of events such as when
     *                          estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MIN_NUMBER_OF_POINTS.
     */
    protected RadialDistortionRobustEstimator(
            final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints,
            final RadialDistortionRobustEstimatorListener listener) {
        this(listener);
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  radial distortion center. If null it is assumed
     *                          to be the origin of coordinates, otherwise this is typically equal to
     *                          the camera principal point.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MIN_NUMBER_OF_POINTS.
     */
    protected RadialDistortionRobustEstimator(
            final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints,
            final Point2D distortionCenter) {
        this(distortedPoints, undistortedPoints);
        this.distortionCenter = distortionCenter;
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  radial distortion center. If null it is assumed
     *                          to be the origin of coordinates, otherwise this is typically equal to
     *                          the camera principal point.
     * @param listener          listener to be notified of events such as when
     *                          estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MIN_NUMBER_OF_POINTS.
     */
    protected RadialDistortionRobustEstimator(
            final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints,
            final Point2D distortionCenter,
            final RadialDistortionRobustEstimatorListener listener) {
        this(distortedPoints, undistortedPoints, listener);
        this.distortionCenter = distortionCenter;
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public RadialDistortionRobustEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final RadialDistortionRobustEstimatorListener listener) throws LockedException {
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
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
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
     * radial distortion is applied to an undistorted point.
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
     * Returns distortion center. This is usually equal to the principal point
     * of an estimated camera. If not set it is assumed to be at the origin of
     * coordinates (0,0).
     *
     * @return distortion center or null.
     */
    public Point2D getDistortionCenter() {
        return distortionCenter;
    }

    /**
     * Sets distortion center. This is usually equal to the principal point of
     * an estimated camera. If not set it is assumed to be at the origin of
     * coordinates (0,0).
     *
     * @param distortionCenter distortion center, or null if set at origin of
     *                         coordinates.
     * @throws LockedException if estimator is locked.
     */
    public void setDistortionCenter(final Point2D distortionCenter) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.distortionCenter = distortionCenter;
    }

    /**
     * Returns horizontal focal length expressed in pixels.
     *
     * @return horizontal focal length expressed in pixels.
     */
    public double getHorizontalFocalLength() {
        return horizontalFocalLength;
    }

    /**
     * Sets horizontal focal length expressed in pixels.
     *
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @throws LockedException if estimator is locked.
     */
    public void setHorizontalFocalLength(final double horizontalFocalLength) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.horizontalFocalLength = horizontalFocalLength;
    }

    /**
     * Returns vertical focal length expressed in pixels.
     *
     * @return vertical focal length expressed in pixels.
     */
    public double getVerticalFocalLength() {
        return verticalFocalLength;
    }

    /**
     * Sets vertical focal length expressed in pixels.
     *
     * @param verticalFocalLength vertical focal length expressed in pixels.
     * @throws LockedException if estimator is locked.
     */
    public void setVerticalFocalLength(final double verticalFocalLength) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.verticalFocalLength = verticalFocalLength;
    }

    /**
     * Returns skew expressed in pixels.
     *
     * @return skew expressed in pixels.
     */
    public double getSkew() {
        return skew;
    }

    /**
     * Sets skew expressed in pixels.
     *
     * @param skew skew expressed in pixels.
     * @throws LockedException if estimator is locked.
     */
    public void setSkew(final double skew) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.skew = skew;
    }

    /**
     * Returns pinhole camera intrinsic parameters associated to this estimator.
     *
     * @return pinhole camera intrinsic parameters associated to this estimator.
     */
    public PinholeCameraIntrinsicParameters getIntrinsic() {
        return new PinholeCameraIntrinsicParameters(horizontalFocalLength,
                verticalFocalLength,
                distortionCenter != null ? distortionCenter.getInhomX() : 0.0,
                distortionCenter != null ? distortionCenter.getInhomY() : 0.0,
                skew);
    }

    /**
     * Sets intrinsic parameters for this estimator from pinhole camera
     * intrinsic parameters.
     *
     * @param intrinsic intrinsic parameters.
     * @throws LockedException if estimator is locked.
     */
    public void setIntrinsic(final PinholeCameraIntrinsicParameters intrinsic)
            throws LockedException {
        setIntrinsic(new InhomogeneousPoint2D(
                intrinsic.getHorizontalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint()),
                intrinsic.getHorizontalFocalLength(),
                intrinsic.getVerticalFocalLength(),
                intrinsic.getSkewness());
    }

    /**
     * Sets intrinsic parameters for this estimator.
     *
     * @param distortionCenter      distortion center.
     * @param horizontalFocalLength horizontal focal length in pixels.
     * @param verticalFocalLength   vertical focal length in pixels.
     * @param skew                  skew in pixels.
     * @throws LockedException if estimator is locked.
     */
    public void setIntrinsic(
            final Point2D distortionCenter, final double horizontalFocalLength, final double verticalFocalLength,
            final double skew) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.distortionCenter = distortionCenter;
        this.horizontalFocalLength = horizontalFocalLength;
        this.verticalFocalLength = verticalFocalLength;
        this.skew = skew;
    }

    /**
     * Returns number of radial distortion parameters to estimate.
     *
     * @return number of radial distortion parameters to estimate.
     */
    public int getNumKParams() {
        return numKParams;
    }

    /**
     * Sets number of radial distortion parameters to estimate.
     *
     * @param numKParams number of radial distortion parameters to estimate.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if number of parameters is less than 1.
     */
    public void setNumKParams(final int numKParams) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (numKParams < MIN_K_PARAMS) {
            throw new IllegalArgumentException();
        }

        this.numKParams = numKParams;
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
     * Indicates if this estimator is ready to start th estimation.
     * This is true when lists of points are provided, having equal size and
     * at least 2 points, and at least as many points as radial distortion
     * coefficients to be estimated ({@link #getNumKParams()}).
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return arePointsAvailable() && areValidPoints(distortedPoints, undistortedPoints)
                && distortedPoints.size() >= numKParams;
    }

    /**
     * Gets data related to inliers found after estimation.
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
     * Gets the covariance of the estimated radial distortion coefficients.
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
     * Estimates a radial distortion using a robust estimator and
     * the best set of matched 2D points found using the robust estimator.
     *
     * @return a radial distortion.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws NotReadyException        if provided input data is not enough to start
     *                                  the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract RadialDistortion estimate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Creates a radial distortion robust estimator using provided robust method.
     *
     * @param method method of a robust estimator algorithm to estimate the best
     *               radial distortion.
     * @return an instance of a radial distortion robust estimator.
     */
    public static RadialDistortionRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSRadialDistortionRobustEstimator();
            case MSAC -> new MSACRadialDistortionRobustEstimator();
            case PROSAC -> new PROSACRadialDistortionRobustEstimator();
            case PROMEDS -> new PROMedSRadialDistortionRobustEstimator();
            default -> new RANSACRadialDistortionRobustEstimator();
        };
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points, as well as the distortion center. If no distortion
     * center is provided, it is assumed to be at the origin of coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each point.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @param method            method of a robust estimator algorithm to estimate the best
     *                          radial distortion.
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final double[] qualityScores,
            final Point2D distortionCenter, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSRadialDistortionRobustEstimator(distortedPoints, undistortedPoints,
                    distortionCenter);
            case MSAC -> new MSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, distortionCenter);
            case PROSAC -> new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores,
                    distortionCenter);
            case PROMEDS -> new PROMedSRadialDistortionRobustEstimator(distortedPoints, undistortedPoints,
                    qualityScores, distortionCenter);
            default -> new RANSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, distortionCenter);
        };
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points, as well as the distortion center. If no distortion
     * center is provided, it is assumed to be at the origin of coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @param method            method of a robust estimator algorithm to estimate the best
     *                          radial distortion.
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final Point2D distortionCenter,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSRadialDistortionRobustEstimator(distortedPoints, undistortedPoints,
                    distortionCenter);
            case MSAC -> new MSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, distortionCenter);
            case PROSAC -> new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints,
                    distortionCenter);
            case PROMEDS -> new PROMedSRadialDistortionRobustEstimator(distortedPoints, undistortedPoints,
                    distortionCenter);
            default -> new RANSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, distortionCenter);
        };
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points and assuming that distortion center is at origin of
     * coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each point.
     * @param method            method of a robust estimator algorithm to estimate the best
     *                          radial distortion.
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return create(distortedPoints, undistortedPoints, qualityScores, null, method);
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points and assuming that distortion center is at origin of
     * coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param method            method of a robust estimator algorithm to estimate the best
     *                          radial distortion.
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final RobustEstimatorMethod method) {
        return create(distortedPoints, undistortedPoints, (Point2D) null, method);
    }

    /**
     * Creates a radial distortion robust estimator using default robust method.
     *
     * @return an instance of a radial distortion robust estimator.
     */
    public static RadialDistortionRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }


    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points assuming that distortion center is at origin of
     * coordinates and using default robust estimation method.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each point
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final double[] qualityScores) {
        return create(distortedPoints, undistortedPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points assuming that distortion center is at origin of
     * coordinates and using default robust estimation method.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        return create(distortedPoints, undistortedPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points, as well as the distortion center using the default
     * robust estimation method. If no distortion center is provided, it is
     * assumed to be at the origin of coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param qualityScores     quality scores corresponding to each point.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final double[] qualityScores,
            final Point2D distortionCenter) {
        return create(distortedPoints, undistortedPoints, qualityScores, distortionCenter, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a radial distortion robust estimator using provided distorted and
     * undistorted points, as well as the distortion center using the default
     * robust estimation method. If no distortion center is provided, it is
     * assumed to be at the origin of coordinates.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @return an instance of a radial distortion robust estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public static RadialDistortionRobustEstimator create(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
            final Point2D distortionCenter) {
        return create(distortedPoints, undistortedPoints, distortionCenter, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Indicates if lists of corresponding distorted and undistorted points are
     * valid.
     * Lists are considered valid if they have the same number of points and
     * both have more than the required minimum of correspondences (which is 2).
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @return true if lists of points are valid, false otherwise.
     */
    public static boolean areValidPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        if (distortedPoints == null || undistortedPoints == null) {
            return false;
        }
        return distortedPoints.size() == undistortedPoints.size() && distortedPoints.size() >= MIN_NUMBER_OF_POINTS;
    }

    /**
     * Gets standard deviation used for the refinement, which only scales the covariance.
     *
     * @return standard deviation used for the refinement.
     */
    protected abstract double getRefinementStandardDeviation();

    /**
     * Attempts to refine the estimated radial distortion using all the found inliers.
     * If the refinement is disabled, fails or does not improve the result, the provided distortion is returned.
     *
     * @param distortion radial distortion to be refined.
     * @return refined radial distortion, or the provided one if refinement is not enabled, fails or does not
     * improve the result.
     */
    @SuppressWarnings("DuplicatedCode")
    protected RadialDistortion attemptRefine(final RadialDistortion distortion) {
        if (refineResult) {
            final var refiner = new RadialDistortionRefiner(distortion, keepCovariance, getInliersData(),
                    undistortedPoints, distortedPoints, getRefinementStandardDeviation());
            try {
                final var result = new RadialDistortion();
                final var improved = refiner.refine(result);
                if (keepCovariance) {
                    // keep covariance
                    covariance = refiner.getCovariance();
                }
                return improved ? result : distortion;
            } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
                // refinement failed, so we return input value
                return distortion;
            }
        } else {
            return distortion;
        }
    }

    /**
     * Sets list of corresponding distorted and undistorted points.
     * This method does not check whether estimator is locked.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    private void internalSetPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {

        if (distortedPoints == null || undistortedPoints == null) {
            throw new IllegalArgumentException();
        }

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
    class RobustListener implements PROMedSRobustEstimatorListener<RadialDistortion>,
            MSACRobustEstimatorListener<RadialDistortion> {

        /**
         * Point to be reused when computing residuals.
         */
        private final Point2D testPoint = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);

        /**
         * Non-robust radial distortion estimator used with each minimal subset.
         */
        private final LMSERadialDistortionEstimator radialDistortionEstimator = new LMSERadialDistortionEstimator();

        /**
         * Subset of distorted (i.e. measured) points.
         */
        private final List<Point2D> subsetDistorted = new ArrayList<>();

        /**
         * Subset of undistorted (i.e. ideal) points.
         */
        private final List<Point2D> subsetUndistorted = new ArrayList<>();

        /**
         * Constructor.
         * Number of coefficients and intrinsic parameters are provided to the non-robust estimator.
         *
         * @throws RobustEstimatorException if the intrinsic parameters are not valid (e.g. a null focal length).
         */
        RobustListener() throws RobustEstimatorException {
            try {
                radialDistortionEstimator.setLMSESolutionAllowed(false);
                radialDistortionEstimator.setNumKParams(numKParams);
                radialDistortionEstimator.setIntrinsic(getIntrinsic());
            } catch (final LockedException | RadialDistortionException e) {
                throw new RobustEstimatorException(e);
            }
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
         * Returns number of samples required to estimate a radial distortion, which is the number of coefficients.
         *
         * @return number of samples required for each subset.
         */
        @Override
        public int getSubsetSize() {
            return numKParams;
        }

        @Override
        public void estimatePreliminarSolutions(final int[] samplesIndices, final List<RadialDistortion> solutions) {
            subsetDistorted.clear();
            subsetUndistorted.clear();
            for (var i = 0; i < numKParams; i++) {
                subsetDistorted.add(distortedPoints.get(samplesIndices[i]));
                subsetUndistorted.add(undistortedPoints.get(samplesIndices[i]));
            }

            try {
                radialDistortionEstimator.setPoints(subsetDistorted, subsetUndistorted);
                solutions.add(radialDistortionEstimator.estimate());
            } catch (final Exception e) {
                // if anything fails, no solution is added
            }
        }

        @Override
        public double computeResidual(final RadialDistortion currentEstimation, final int i) {
            final var distortedPoint = distortedPoints.get(i);
            final var undistortedPoint = undistortedPoints.get(i);

            try {
                currentEstimation.distort(undistortedPoint, testPoint);
            } catch (final DistortionException e) {
                return Double.MAX_VALUE;
            }
            final var residual = testPoint.distanceTo(distortedPoint);
            return Double.isFinite(residual) ? residual : Double.MAX_VALUE;
        }

        @Override
        public boolean isReady() {
            return RadialDistortionRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<RadialDistortion> estimator) {
            if (listener != null) {
                listener.onEstimateStart(RadialDistortionRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<RadialDistortion> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(RadialDistortionRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<RadialDistortion> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(RadialDistortionRobustEstimator.this, iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(final RobustEstimator<RadialDistortion> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(RadialDistortionRobustEstimator.this, progress);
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
}
