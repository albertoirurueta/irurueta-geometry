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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.EuclideanTransformation2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.refiners.LineCorrespondenceEuclideanTransformation2DRefiner;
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
 * This is an abstract class for algorithms to robustly find the best Euclidean
 * (rigid, rotation plus translation) 2D transformation for collections of matching 2D lines.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Residuals are computed algebraically, in the same way as for the affine line
 * correspondence estimators, as {@code 1 - |l'·T(l)|} on normalized lines,
 * where {@code l} is an input line, {@code l'} its matched output line and
 * {@code T} the estimated transformation.
 * <p>
 * A minimum of {@link #MINIMUM_SIZE} line correspondences is required.
 * <p>
 * Provided lines are never modified.
 * <p>
 * This class is standalone and does not extend any point correspondence based
 * robust estimator, which are restricted to point correspondences.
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
public abstract class LineCorrespondenceEuclideanTransformation2DRobustEstimator {

    /**
     * Minimum number of matched lines required to estimate a Euclidean 2D
     * transformation.
     */
    public static final int MINIMUM_SIZE = LineCorrespondenceEuclideanTransformation2DEstimator.MINIMUM_SIZE;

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
     * Indicates that result is refined by default using Levenberg-Marquardt
     * fitting algorithm over found inliers.
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is not kept by default after refining result.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = false;

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Listener to be notified of events such as when estimation starts, ends
     * or its progress significantly changes.
     */
    protected LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener;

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
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%). The amount of confidence indicates the probability
     * that the estimated result is correct. Usually this value will be close
     * to 1.0, but not exactly 1.0.
     */
    protected double confidence;

    /**
     * Seed used to initialize the random sampling of subsets of samples of the inner robust estimator.
     * A null value means that sampling is not seeded and is not reproducible.
     */
    protected Long seed;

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
     * Indicates whether result must be refined using Levenberg-Marquardt
     * fitting algorithm over found inliers.
     * If true, inliers will be computed and kept in any implementation
     * regardless of the settings.
     */
    protected boolean refineResult;

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     */
    protected boolean keepCovariance;

    /**
     * Estimated covariance of estimated 2D Euclidean transformation.
     * This is only available when result has been refined and covariance is
     * kept.
     */
    protected Matrix covariance;

    /**
     * List of lines to be used to estimate a Euclidean 2D transformation.
     * Each line in the list of input lines must be matched with the
     * corresponding line in the list of output lines located at the same
     * position. Hence, both input lines and output lines must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Line2D> inputLines;

    /**
     * List of lines to be used to estimate a Euclidean 2D transformation.
     * Each point in the list of output lines must be matched with the
     * corresponding line in the list of input lines located at the same
     * position. Hence, both input lines and output lines must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Line2D> outputLines;

    /**
     * Constructor.
     */
    protected LineCorrespondenceEuclideanTransformation2DRobustEstimator() {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        refineResult = DEFAULT_REFINE_RESULT;
        keepCovariance = DEFAULT_KEEP_COVARIANCE;
    }

    /**
     * Constructor with lists of lines to be used to estimate a Euclidean 2D
     * transformation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputLines  list of input lines to be used to estimate a Euclidean 2D
     *                    transformation.
     * @param outputLines list of output lines ot be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected LineCorrespondenceEuclideanTransformation2DRobustEstimator(
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this();
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected LineCorrespondenceEuclideanTransformation2DRobustEstimator(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor with listener and lists of lines to be used to estimate a
     * Euclidean 2D transformation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected LineCorrespondenceEuclideanTransformation2DRobustEstimator(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this(listener);
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener)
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
     * Gets data related to inliers found after estimation.
     *
     * @return data related to inliers found after estimation.
     */
    public InliersData getInliersData() {
        return inliersData;
    }

    /**
     * Indicates whether result must be refined using Levenberg-Marquardt
     * fitting algorithm over found inliers.
     * If ture, inliers will be computed and kept in any implementation
     * regardless of the settings.
     *
     * @return true to refine result, false to simply use result found by
     * robust estimator without further refining.
     */
    public boolean isResultRefined() {
        return refineResult;
    }

    /**
     * Specifies whether result must be refined using Levenberg-Marquardt
     * fitting algorithm over found inliers.
     *
     * @param refineResult true to refine result, false to simply use result
     *                     found by robust estimator without further refining.
     * @throws LockedException if estimator is locked.
     */
    public void setResultRefined(final boolean refineResult) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refineResult = refineResult;
    }

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @return true if covariance must be kept after refining result, false
     * otherwise.
     */
    public boolean isCovarianceKept() {
        return keepCovariance;
    }

    /**
     * Specifies whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @param keepCovariance true if covariance must be kept after refining
     *                       result, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setCovarianceKept(final boolean keepCovariance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.keepCovariance = keepCovariance;
    }

    /**
     * Gets estimated covariance of estimated Euclidean 2D transformation if available.
     * This is only available when result has been refined and covariance is
     * kept.
     *
     * @return estimated covariance or null.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Estimates a Euclidean 2D transformation using a robust estimator and
     * the best set of matched 2D line correspondences found using the
     * robust estimator.
     *
     * @return a Euclidean 2D transformation.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws NotReadyException        if provided input data is not enough to start
     *                                  the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract EuclideanTransformation2D estimate() throws LockedException, NotReadyException,
            RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Returns minimum number of matched lines required to start the
     * estimation, which is always {@link #MINIMUM_SIZE} (i.e. 3 lines), since
     * there is no weak minimum size for line correspondences.
     *
     * @return minimum number of matched lines required to start the estimation.
     */
    public int getMinimumLines() {
        return MINIMUM_SIZE;
    }

    /**
     * Returns list of input lines to be used to estimate a Euclidean 2D
     * transformation.
     * Each line in the list of input lines must be matched with the
     * corresponding line in the list of output lines located at the same
     * position. Hence, both input lines and output lines must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input lines to be used to estimate a Euclidean 2D
     * transformation.
     */
    public List<Line2D> getInputLines() {
        return inputLines;
    }

    /**
     * Returns list of output lines to be used to estimate a Euclidean 2D
     * transformation.
     * Each line in the list of output lines must be matched with the
     * corresponding line in the list of input lines located at the same
     * position. Hence, both input lines and output lines must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output lines to be used to estimate a Euclidean 2D
     * transformation.
     */
    public List<Line2D> getOutputLines() {
        return outputLines;
    }

    /**
     * Sets lists of lines to be used to estimate a Euclidean 2D transformation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputLines  list of input lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public final void setLines(final List<Line2D> inputLines, final List<Line2D> outputLines) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Indicates if estimator is ready to start the Euclidean 2D transformation
     * estimation.
     * This is true when input data (i.e. lists of matched lines) are provided
     * and a minimum of MINIMUM_SIZE lines are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputLines != null && outputLines != null && inputLines.size() == outputLines.size()
                && inputLines.size() >= MINIMUM_SIZE;
    }

    /**
     * Returns quality scores corresponding to each pair of matched lines.
     * The larger the score value the better the quality of the matching.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each pair of matched points.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each pair of matched lines.
     * The larger the score value the better the quality of the matching.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 3 samples).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate the
     *               best Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator();
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param inputLines  list of input lines to be used to estimate an
     *                    Euclidean 2D transformation.
     * @param outputLines list of output lines to be used to estimate an
     *                    Euclidean 2D transformation.
     * @param method      method of a robust estimator algorithm to estimate the
     *                    best Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            case PROSAC ->
                    new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            case PROMEDS ->
                    new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param method      method of a robust estimator algorithm to estimate the best
     *                    Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator();
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(qualityScores);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator();
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param inputLines    list of input lines to be used to estimate an
     *                      Euclidean 2D transformation.
     * @param outputLines   list of output lines to be used to estimate an
     *                      Euclidean 2D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    inputLines, outputLines, qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    inputLines, outputLines, qualityScores);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(inputLines, outputLines);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
            case PROSAC ->
                    new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener, qualityScores);
            case PROMEDS ->
                    new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener, qualityScores);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(listener);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputLines    list of input lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param outputLines   list of output lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines, qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines, qualityScores);
            default -> new RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator(
                    listener, inputLines, outputLines);
        };
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param inputLines  list of input lines to be used to estimate an
     *                    Euclidean 2D transformation.
     * @param outputLines list of output lines to be used to estimate an
     *                    Euclidean 2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        return create(inputLines, outputLines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        return create(listener, inputLines, outputLines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param inputLines    list of input lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param outputLines   list of output lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores) {
        return create(inputLines, outputLines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of Euclidean 2D transformation estimator.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 2D transformation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputLines    list of input lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param outputLines   list of output lines to be used to estimate a Euclidean
     *                      2D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @return an instance of Euclidean 2D transformation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceEuclideanTransformation2DRobustEstimator create(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores) {
        return create(listener, inputLines, outputLines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Computes residual by comparing two lines algebraically by doing the
     * dot product of their parameters.
     * A residual of 0 indicates that dot product was 1 or -1 and lines were
     * equal.
     * A residual of 1 indicates that dot product was 0 and lines were
     * orthogonal.
     * If dot product was -1, then although their director vectors are opposed,
     * lines are considered equal, since sign changes are not taken into account.
     * Provided lines are not modified.
     *
     * @param line            originally sampled output line.
     * @param transformedLine estimated output line obtained after using
     *                        estimated transformation.
     * @return computed residual.
     */
    protected static double getResidual(final Line2D line, final Line2D transformedLine) {
        // lines are normalized on the fly (instead of calling Line2D#normalize)
        // so that provided instances are never modified
        final var a1 = line.getA();
        final var b1 = line.getB();
        final var c1 = line.getC();
        final var a2 = transformedLine.getA();
        final var b2 = transformedLine.getB();
        final var c2 = transformedLine.getC();
        final var norm1 = Math.sqrt(a1 * a1 + b1 * b1 + c1 * c1);
        final var norm2 = Math.sqrt(a2 * a2 + b2 * b2 + c2 * c2);

        final var dotProduct = Math.abs(a1 * a2 + b1 * b2 + c1 * c2) / (norm1 * norm2);
        return 1.0 - dotProduct;
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution of the same provided solution
     * if refinement is not requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this
     * method will also keep covariance of refined transformation. If
     * refinement fails, or covariance is not kept, covariance is reset to null,
     * so that a covariance of a previous estimation is never reported.
     *
     * @param transformation transformation estimated by a robust estimator
     *                       without refinement.
     * @return solution after refinement (if requested) or the provided
     * non-refined solution if not requested or refinement failed.
     */
    protected EuclideanTransformation2D attemptRefine(final EuclideanTransformation2D transformation) {
        if (refineResult) {
            try {
                final var refiner = new LineCorrespondenceEuclideanTransformation2DRefiner(transformation,
                        keepCovariance, getInliersData(), inputLines, outputLines,
                        getRefinementStandardDeviation());
                final var result = new EuclideanTransformation2D();
                final var improved = refiner.refine(result);

                // keep covariance (when the error does not decrease, the fitted
                // parameters are those of the returned transformation, since
                // Levenberg-Marquardt never accepts a step increasing the error)
                covariance = keepCovariance ? refiner.getCovariance() : null;

                return improved ? result : transformation;
            } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
                // refinement failed, so we return input value, which has no
                // covariance (and any covariance of a previous estimation must
                // not be reported for it)
                covariance = null;
                return transformation;
            }
        } else {
            return transformation;
        }
    }

    /**
     * Gets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of
     * such threshold.
     *
     * @return standard deviation used for refinement.
     */
    protected abstract double getRefinementStandardDeviation();

    /**
     * Internal method to set lists of lines to be used to estimate a Euclidean
     * 2D transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputLines  list of input lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    private void internalSetLines(final List<Line2D> inputLines, final List<Line2D> outputLines) {
        if (inputLines.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        if (inputLines.size() != outputLines.size()) {
            throw new IllegalArgumentException();
        }
        this.inputLines = inputLines;
        this.outputLines = outputLines;
    }

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<EuclideanTransformation2D>,
            MSACRobustEstimatorListener<EuclideanTransformation2D> {

        /**
         * Copy of the input line being evaluated, so that provided input lines
         * are not modified when they are transformed (transforming a line
         * normalizes it in place).
         */
        private final Line2D testInputLine = new Line2D();

        /**
         * Line to be reused when computing residuals.
         */
        private final Line2D testLine = new Line2D();

        /**
         * Input lines of each sample used to estimate preliminar solutions.
         */
        private final List<Line2D> sampleInputLines = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Output lines of each sample used to estimate preliminar solutions.
         */
        private final List<Line2D> sampleOutputLines = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Non-robust estimator used to estimate preliminar solutions from
         * each sample. It works on normalized copies, so provided lines are
         * not modified.
         */
        private final LineCorrespondenceEuclideanTransformation2DEstimator nonRobustEstimator =
                new LineCorrespondenceEuclideanTransformation2DEstimator();

        /**
         * Constructor.
         */
        RobustListener() {
            // no action needed
        }

        @Override
        public int getTotalSamples() {
            return inputLines.size();
        }

        @Override
        public int getSubsetSize() {
            return MINIMUM_SIZE;
        }

        @Override
        public void estimatePreliminarSolutions(
                final int[] samplesIndices, final List<EuclideanTransformation2D> solutions) {
            sampleInputLines.clear();
            sampleOutputLines.clear();
            for (final var index : samplesIndices) {
                sampleInputLines.add(inputLines.get(index));
                sampleOutputLines.add(outputLines.get(index));
            }

            try {
                nonRobustEstimator.setLines(sampleInputLines, sampleOutputLines);
                solutions.add(nonRobustEstimator.estimate());
            } catch (final CoincidentLinesException | LockedException | NotReadyException e) {
                // if lines are coincident, no solution is added
            }
        }

        @Override
        public double computeResidual(final EuclideanTransformation2D currentEstimation, final int i) {
            final var inputLine = inputLines.get(i);
            final var outputLine = outputLines.get(i);

            // transform a copy of input line (transformation normalizes it in
            // place) and store result in testLine
            testInputLine.setParameters(inputLine.getA(), inputLine.getB(), inputLine.getC());
            currentEstimation.transform(testInputLine, testLine);

            return getResidual(outputLine, testLine);
        }

        @Override
        public boolean isReady() {
            return LineCorrespondenceEuclideanTransformation2DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<EuclideanTransformation2D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(
                        LineCorrespondenceEuclideanTransformation2DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<EuclideanTransformation2D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(
                        LineCorrespondenceEuclideanTransformation2DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<EuclideanTransformation2D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(
                        LineCorrespondenceEuclideanTransformation2DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<EuclideanTransformation2D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(
                        LineCorrespondenceEuclideanTransformation2DRobustEstimator.this,
                        progress);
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
