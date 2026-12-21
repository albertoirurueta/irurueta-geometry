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
package com.irurueta.geometry.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quadric;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best quadric
 * that fits in a collection of 3D points.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and
 * executed from a single thread for performance reasons. The {@code locked} flag only
 * prevents changing settings while an estimation started from that same thread is in
 * progress; it does not provide any cross-thread visibility or synchronization.
 * <p>
 * Robust estimators of this hierarchy search for the best model among minimal samples picking the one with
 * the most support. Subclasses implement RANSAC (Fischler and Bolles, Random sample consensus, Communications
 * of the ACM 24(6), 1981), MSAC (Torr and Zisserman, MLESAC, Computer Vision and Image Understanding 78(1),
 * 2000), PROSAC (Chum and Matas, Matching with PROSAC, CVPR 2005), LMedS (least median of squares) and
 * PROMedS, by delegating to the robust estimators of irurueta-numerical. The mathematical details are
 * explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/estimators.html">Estimators</a>
 * (see also the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-fischler-bolles">bib-fischler-bolles</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-torr-zisserman-mlesac">bib-torr-zisserman-mlesac</a>
 * and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-chum-matas-prosac">bib-chum-matas-prosac</a>).
 */
@SuppressWarnings("DuplicatedCode")
public abstract class QuadricRobustEstimator {

    /**
     * Minimum number of 3D points required to estimate a quadric.
     */
    public static final int MINIMUM_SIZE = 9;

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
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Listener to be notified of events such as when estimation starts, ends
     * or its progress significantly changes.
     */
    protected QuadricRobustEstimatorListener listener;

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
     * List of points to be used to estimate a quadric. Provided list must have
     * a size greater or equal than MINIMUM_SIZE.
     */
    protected List<Point3D> points;

    /**
     * Matrix representation of a 3D point to be reused when computing
     * residuals.
     */
    private Matrix testPoint;

    /**
     * Matrix representation of a quadric to be reused when computing
     * residuals.
     */
    private Matrix testQ;

    /**
     * Constructor.
     */
    protected QuadricRobustEstimator() {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 stars, ends or its progress significantly changes.
     */
    protected QuadricRobustEstimator(final QuadricRobustEstimatorListener listener) {
        this.listener = listener;
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
    }

    /**
     * Constructor with points.
     *
     * @param points 3D points to estimate a quadric.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  a size greater or equal than MINIMUM_SIZE.
     */
    protected QuadricRobustEstimator(final List<Point3D> points) {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        internalSetPoints(points);
    }

    /**
     * Constructor.
     *
     * @param points   3D points to estimate a quadric.
     * @param listener listener to be notified of events such as when estimation
     *                 stars, ends or its progress significantly changes.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  a size greater or equal than MINIMUM_SIZE.
     */
    protected QuadricRobustEstimator(final QuadricRobustEstimatorListener listener, final List<Point3D> points) {
        this.listener = listener;
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        internalSetPoints(points);
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public QuadricRobustEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final QuadricRobustEstimatorListener listener) throws LockedException {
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
     * approximate result will be available for retrieval.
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
     * Returns list of points to be used to estimate a quadric.
     * Provided list must have a size greater or equal than MINIMUM_SIZE.
     *
     * @return list of points to be used to estimate a quadric.
     */
    public List<Point3D> getPoints() {
        return points;
    }

    /**
     * Sets list of points to be used to estimate a quadric.
     * Provided list must have a size greater or equal than MINIMUM_SIZE.
     *
     * @param points list of points to be used to estimate a quadric.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  a size greater or equal than MINIMUM_SIZE.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public void setPoints(final List<Point3D> points) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPoints(points);
    }

    /**
     * Indicates if estimator is ready to start the quadric estimation.
     * This is true when a minimum if MINIMUM_SIZE points are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return points != null && points.size() >= MINIMUM_SIZE;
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
     * The larger the score value the better the quality of the matching.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 9 samples).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate the best
     *               quadric.
     * @return an instance of a quadric robust estimator.
     */
    public static QuadricRobustEstimator create(final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator();
            case MSAC -> new MSACQuadricRobustEstimator();
            case PROSAC -> new PROSACQuadricRobustEstimator();
            case PROMEDS -> new PROMedSQuadricRobustEstimator();
            default -> new RANSACQuadricRobustEstimator();
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided points and robust estimator method.
     *
     * @param points 3D points to estimate a quadric.
     * @param method method of a robust estimator algorithm to estimate the best
     *               quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have a
     *                                  size greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(final List<Point3D> points, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(points);
            case MSAC -> new MSACQuadricRobustEstimator(points);
            case PROSAC -> new PROSACQuadricRobustEstimator(points);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(points);
            default -> new RANSACQuadricRobustEstimator(points);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 quadric.
     * @return an instance of a quadric robust estimator.
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(listener);
            case MSAC -> new MSACQuadricRobustEstimator(listener);
            case PROSAC -> new PROSACQuadricRobustEstimator(listener);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(listener);
            default -> new RANSACQuadricRobustEstimator(listener);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and points.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param points   3D points to estimate a quadric.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have a
     *                                  size greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final List<Point3D> points,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(listener, points);
            case MSAC -> new MSACQuadricRobustEstimator(listener, points);
            case PROSAC -> new PROSACQuadricRobustEstimator(listener, points);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(listener, points);
            default -> new RANSACQuadricRobustEstimator(listener, points);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each provided point.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 9 points).
     */
    public static QuadricRobustEstimator create(final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator();
            case MSAC -> new MSACQuadricRobustEstimator();
            case PROSAC -> new PROSACQuadricRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(qualityScores);
            default -> new RANSACQuadricRobustEstimator();
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided points and robust estimator method.
     *
     * @param points        3D points to estimate a quadric.
     * @param qualityScores quality scores corresponding to each provided point.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  the same size as the list of provided quality scores, or it their size
     *                                  is not greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(
            final List<Point3D> points, final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(points);
            case MSAC -> new MSACQuadricRobustEstimator(points);
            case PROSAC -> new PROSACQuadricRobustEstimator(points, qualityScores);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(points, qualityScores);
            default -> new RANSACQuadricRobustEstimator(points);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each provided point.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 5 points).
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(listener);
            case MSAC -> new MSACQuadricRobustEstimator(listener);
            case PROSAC -> new PROSACQuadricRobustEstimator(listener, qualityScores);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(listener, qualityScores);
            default -> new RANSACQuadricRobustEstimator(listener);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and points.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param points        3D points to estimate a quadric.
     * @param qualityScores quality scores corresponding to each provided point.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  the same size as the list of provided quality scores, or it their size
     *                                  is not greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final List<Point3D> points, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSQuadricRobustEstimator(listener, points);
            case MSAC -> new MSACQuadricRobustEstimator(listener, points);
            case PROSAC -> new PROSACQuadricRobustEstimator(listener, points, qualityScores);
            case PROMEDS -> new PROMedSQuadricRobustEstimator(listener, points, qualityScores);
            default -> new RANSACQuadricRobustEstimator(listener, points);
        };
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * default robust estimator method.
     *
     * @return an instance of a quadric robust estimator.
     */
    public static QuadricRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided points and default robust estimator method.
     *
     * @param points 3D points to estimate a quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have a
     *                                  size greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(final List<Point3D> points) {
        return create(points, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of a quadric robust estimator.
     */
    public static QuadricRobustEstimator create(final QuadricRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and points and default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param points   3D points to estimate a quadric.
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have a
     *                                  size greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final List<Point3D> points) {
        return create(listener, points, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each provided point
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 9 points).
     */
    public static QuadricRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided points and default estimator method.
     *
     * @param points        3D points to estimate a quadric.
     * @param qualityScores quality scores corresponding to each provided point
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  the same size as the list of provided quality scores, or it their size
     *                                  is not greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(final List<Point3D> points, final double[] qualityScores) {
        return create(points, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and default estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each provided point
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 9 points).
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a quadric robust estimator based on 3D point samples and using
     * provided listener and points and default estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param points        3D points to estimate a quadric.
     * @param qualityScores quality scores corresponding to each provided point
     * @return an instance of a quadric robust estimator.
     * @throws IllegalArgumentException if provided list of points don't have
     *                                  the same size as the list of provided quality scores, or it their size
     *                                  is not greater or equal than MINIMUM_SIZE.
     */
    public static QuadricRobustEstimator create(
            final QuadricRobustEstimatorListener listener, final List<Point3D> points, final double[] qualityScores) {
        return create(listener, points, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Estimates a quadric using a robust estimator and the best set of 3D
     * points that fit into the locus of the estimated quadric found using the
     * robust estimator.
     *
     * @return a quadric.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws NotReadyException        if provided input data is not enough to start
     *                                  the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract Quadric estimate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Computes the residual between a quadric and a point.
     *
     * @param q     a quadric.
     * @param point a 3D point.
     * @return residual.
     */
    protected double residual(final Quadric q, final Point3D point) {
        q.normalize();
        try {
            if (testQ == null) {
                testQ = q.asMatrix();
            } else {
                q.asMatrix(testQ);
            }

            if (testPoint == null) {
                testPoint = new Matrix(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            }
            point.normalize();
            testPoint.setElementAt(0, 0, point.getHomX());
            testPoint.setElementAt(1, 0, point.getHomY());
            testPoint.setElementAt(2, 0, point.getHomZ());
            testPoint.setElementAt(3, 0, point.getHomW());
            final var locusMatrix = testPoint.transposeAndReturnNew();
            locusMatrix.multiply(testQ);
            locusMatrix.multiply(testPoint);
            return Math.abs(locusMatrix.getElementAt(0, 0));
        } catch (final AlgebraException e) {
            return Double.MAX_VALUE;
        }
    }

    /**
     * Internal method to set lists of points to be used to estimate a quadric.
     * This method does not check whether estimator is locked or not.
     *
     * @param points list of points to be used to estimate a quadric.
     * @throws IllegalArgumentException if provided list of points doesn't have
     *                                  a size greater or equal than MINIMUM_SIZE.
     */
    private void internalSetPoints(final List<Point3D> points) {
        if (points.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        this.points = points;
    }

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<Quadric>,
            MSACRobustEstimatorListener<Quadric> {

        /**
         * Constructor.
         */
        RobustListener() {
            // no action needed
        }

        @Override
        public int getTotalSamples() {
            return points.size();
        }

        @Override
        public int getSubsetSize() {
            return MINIMUM_SIZE;
        }

        @Override
        public void estimatePreliminarSolutions(final int[] samplesIndices, final List<Quadric> solutions) {
            final var point1 = points.get(samplesIndices[0]);
            final var point2 = points.get(samplesIndices[1]);
            final var point3 = points.get(samplesIndices[2]);
            final var point4 = points.get(samplesIndices[3]);
            final var point5 = points.get(samplesIndices[4]);
            final var point6 = points.get(samplesIndices[5]);
            final var point7 = points.get(samplesIndices[6]);
            final var point8 = points.get(samplesIndices[7]);
            final var point9 = points.get(samplesIndices[8]);

            try {
                final var quadric = new Quadric(point1, point2, point3, point4, point5, point6, point7, point8,
                        point9);
                solutions.add(quadric);
            } catch (final CoincidentPointsException e) {
                // if points are coincident, no solution is added
            }
        }

        @Override
        public double computeResidual(final Quadric currentEstimation, final int i) {
            return residual(currentEstimation, points.get(i));
        }

        @Override
        public boolean isReady() {
            return QuadricRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<Quadric> estimator) {
            if (listener != null) {
                listener.onEstimateStart(QuadricRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<Quadric> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(QuadricRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(final RobustEstimator<Quadric> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(QuadricRobustEstimator.this, iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(final RobustEstimator<Quadric> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(QuadricRobustEstimator.this, progress);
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
