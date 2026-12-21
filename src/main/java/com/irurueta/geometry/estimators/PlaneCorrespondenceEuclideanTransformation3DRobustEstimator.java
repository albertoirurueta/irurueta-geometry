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
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.refiners.PlaneCorrespondenceEuclideanTransformation3DRefiner;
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
 * 3D transformation (rotation and translation) for collections
 * of matching planes.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * Residuals are computed algebraically by comparing each output plane with the
 * corresponding transformed input plane: once both planes are normalized, the
 * residual is {@code 1 - |p'·T(p)|}, so that a residual of 0 indicates equal
 * planes (regardless of sign) and a residual of 1 indicates orthogonal planes.
 * A minimum of {@link #MINIMUM_SIZE} matched planes is required, and their
 * normals must span the whole 3D space.
 * Symmetric configurations (e.g. the corner of a box, formed by three mutually
 * orthogonal planes) admit several valid solutions, and all of them are
 * considered when estimating preliminar solutions from a sample.
 * Provided planes are never modified.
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
public abstract class PlaneCorrespondenceEuclideanTransformation3DRobustEstimator {

    /**
     * Minimum number of matched planes required to estimate a Euclidean 3D
     * transformation.
     */
    public static final int MINIMUM_SIZE = PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE;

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
    protected PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener;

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
     * Maximum allowed number of iterations. When the maximum number of
     * iterations is exceeded, result will not be available, however an
     * approximate result will be available for retrieval.
     */
    protected int maxIterations;

    /**
     * Seed used to initialize the random sampling of subsets of samples of the inner robust estimator.
     * A null value means that sampling is not seeded and is not reproducible.
     */
    protected Long seed;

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
     * List of planes to be used to estimate a Euclidean 3D transformation.
     * Each plane in the list of input planes must be matched with the
     * corresponding plane in the list of output planes located at the same
     * position. Hence, both input planes and output planes must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Plane> inputPlanes;

    /**
     * List of planes to be used to estimate a Euclidean 3D transformation.
     * Each plane in the list of output planes must be matched with the
     * corresponding plane in the list of input planes located at the same
     * position. Hence, both input planes and output planes must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Plane> outputPlanes;

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     */
    private boolean keepCovariance;

    /**
     * Estimated covariance of estimated Euclidean 3D transformation.
     * This is only available when result has been refined and covariance is
     * kept.
     */
    private Matrix covariance;

    /**
     * Constructor.
     */
    protected PlaneCorrespondenceEuclideanTransformation3DRobustEstimator() {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        refineResult = DEFAULT_REFINE_RESULT;
        keepCovariance = DEFAULT_KEEP_COVARIANCE;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected PlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor with lists of planes to be used to estimate a Euclidean 3D
     * transformation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this();
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Constructor with listener and lists of planes to be used to estimate a
     * Euclidean 3D transformation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this(listener);
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns list of input planes to be used to estimate a Euclidean 3D
     * transformation.
     * Each plane in the list of input planes must be matched with the
     * corresponding plane in the list of output planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input planes to be used to estimate a Euclidean 3D
     * transformation.
     */
    public List<Plane> getInputPlanes() {
        return inputPlanes;
    }

    /**
     * Returns list of output planes to be used to estimate a Euclidean 3D
     * transformation.
     * Each plane in the list of output planes must be matched with the
     * corresponding plane in the list of input planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output planes to be used to estimate a Euclidean 3D
     * transformation.
     */
    public List<Plane> getOutputPlanes() {
        return outputPlanes;
    }

    /**
     * Sets lists of planes to be used to estimate a Euclidean 3D transformation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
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
     * Indicates if estimator is ready to start the Euclidean 3D transformation
     * estimation.
     * This is true when input data (i.e. lists of matched planes) are provided
     * and a minimum of MINIMUM_SIZE planes are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPlanes != null && outputPlanes != null && inputPlanes.size() == outputPlanes.size()
                && inputPlanes.size() >= MINIMUM_SIZE;
    }

    /**
     * Returns quality scores corresponding to each pair of matched planes.
     * The larger the score value the better the quality of the matching.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each pair of matched planes.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each pair of matched planes.
     * The larger the score value the better the quality of the matching.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 4 samples).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener)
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
     * If true, inliers will be computed and kept in any implementation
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
     * Gets estimated covariance of estimated Euclidean 3D transformation if
     * available.
     * This is only available when result has been refined and covariance is
     * kept.
     *
     * @return estimated covariance or null.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Estimates a Euclidean 3D transformation using a robust estimator and
     * the best set of matched 3D plane correspondences found using the robust
     * estimator.
     *
     * @return a Euclidean 3D transformation.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws NotReadyException        if provided input data is not enough to start
     *                                  the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract EuclideanTransformation3D estimate() throws LockedException, NotReadyException,
            RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate
     *               the best Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param inputPlanes  list of input planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @param method       method of a robust estimator algorithm to estimate
     *                     the best Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS ->
                    new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    inputPlanes, outputPlanes);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    inputPlanes, outputPlanes);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param method       method of a robust estimator algorithm to estimate best
     *                     Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(qualityScores);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param inputPlanes   list of input planes to be used to estimate a
     *                      Euclidean 3D transformation.
     * @param outputPlanes  list of output planes to be used to estimate a
     *                      Euclidean 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS ->
                    new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    inputPlanes, outputPlanes, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    inputPlanes, outputPlanes, qualityScores);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
            case PROSAC ->
                    new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, qualityScores);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPlanes   list of input planes to be used to estimate a Euclidean
     *                      3D transformation.
     * @param outputPlanes  list of output planes to be used to estimate a Euclidean
     *                      3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes,
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes, qualityScores);
            default -> new RANSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param inputPlanes  list of input planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        return create(inputPlanes, outputPlanes, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        return create(listener, inputPlanes, outputPlanes, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using default robust estimator method.
     *
     * @param inputPlanes   list of input planes to be used to estimate a Euclidean
     *                      3D transformation.
     * @param outputPlanes  list of output planes to be used to estimate a Euclidean
     *                      3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final double[] qualityScores) {
        return create(inputPlanes, outputPlanes, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on 3D plane
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of Euclidean 3D transformation estimator.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a Euclidean 3D transformation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPlanes   list of input planes to be used to estimate a Euclidean
     *                      3D transformation.
     * @param outputPlanes  list of output planes to be used to estimate a
     *                      Euclidean 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of Euclidean 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceEuclideanTransformation3DRobustEstimator create(
            final PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes,
            final List<Plane> outputPlanes, final double[] qualityScores) {
        return create(listener, inputPlanes, outputPlanes, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution or the same provided solution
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
    protected EuclideanTransformation3D attemptRefine(final EuclideanTransformation3D transformation) {
        if (refineResult) {
            final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner(transformation, keepCovariance,
                    getInliersData(), inputPlanes, outputPlanes, getRefinementStandardDeviation());

            try {
                final var result = new EuclideanTransformation3D();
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
     * Computes residual by comparing two planes algebraically by doing the
     * dot product of their normalized parameters.
     * A residual of 0 indicates that dot product was 1 or -1 and planes were
     * equal.
     * A residual of 1 indicates that dot product was 0 and planes were
     * orthogonal.
     * If dot product was -1, then although their director vectors are opposed,
     * planes are considered equal, since sign changes are not taken into account.
     * Provided planes are not modified, since normalization is done on local
     * values.
     *
     * @param plane            originally sampled output plane.
     * @param transformedPlane estimated output plane obtained after using
     *                         estimated transformation.
     * @return computed residual.
     */
    private static double getResidual(final Plane plane, final Plane transformedPlane) {
        final var a1 = plane.getA();
        final var b1 = plane.getB();
        final var c1 = plane.getC();
        final var d1 = plane.getD();
        final var a2 = transformedPlane.getA();
        final var b2 = transformedPlane.getB();
        final var c2 = transformedPlane.getC();
        final var d2 = transformedPlane.getD();

        final var norm1 = Math.sqrt(a1 * a1 + b1 * b1 + c1 * c1 + d1 * d1);
        final var norm2 = Math.sqrt(a2 * a2 + b2 * b2 + c2 * c2 + d2 * d2);

        final var dotProduct = Math.abs(a1 * a2 + b1 * b2 + c1 * c2 + d1 * d2) / (norm1 * norm2);
        return 1.0 - dotProduct;
    }

    /**
     * Internal method to set lists of planes to be used to estimate a Euclidean
     * 3D transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPlanes  list of input planes to be used to estimate a Euclidean
     *                     3D transformation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     Euclidean 3D transformation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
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

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<EuclideanTransformation3D>,
            MSACRobustEstimatorListener<EuclideanTransformation3D> {

        /**
         * Non-robust estimator used to estimate preliminar solutions from
         * samples of matched planes.
         */
        private final PlaneCorrespondenceEuclideanTransformation3DEstimator nonRobustEstimator =
                new PlaneCorrespondenceEuclideanTransformation3DEstimator();

        /**
         * Subset of input planes to be reused when estimating preliminar
         * solutions.
         */
        private final List<Plane> subsetInputPlanes = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Subset of output planes to be reused when estimating preliminar
         * solutions.
         */
        private final List<Plane> subsetOutputPlanes = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Copy of input plane to be reused when computing residuals, so that
         * provided input planes are not modified when being transformed
         * (transformation normalizes the plane being transformed).
         */
        private final Plane inputPlaneCopy = new Plane();

        /**
         * Plane to be reused when computing residuals.
         */
        private final Plane testPlane = new Plane();

        /**
         * Constructor.
         */
        RobustListener() {
            // no action needed
        }

        @Override
        public int getTotalSamples() {
            return inputPlanes.size();
        }

        @Override
        public int getSubsetSize() {
            return MINIMUM_SIZE;
        }

        @Override
        public void estimatePreliminarSolutions(
                final int[] samplesIndices, final List<EuclideanTransformation3D> solutions) {
            subsetInputPlanes.clear();
            subsetOutputPlanes.clear();
            for (final var samplesIndex : samplesIndices) {
                subsetInputPlanes.add(inputPlanes.get(samplesIndex));
                subsetOutputPlanes.add(outputPlanes.get(samplesIndex));
            }

            try {
                nonRobustEstimator.setPlanes(subsetInputPlanes, subsetOutputPlanes);
                // all sign hypotheses within tolerance of the best one are accepted, since symmetric samples
                // (e.g. a box corner) cannot be disambiguated until residuals are computed on the whole data set
                solutions.addAll(nonRobustEstimator.estimateHypotheses());
            } catch (final LockedException | NotReadyException | CoincidentPlanesException e) {
                // if planes are degenerate, no solution is added
            }
        }

        @Override
        public double computeResidual(final EuclideanTransformation3D currentEstimation, final int i) {
            final var inputPlane = inputPlanes.get(i);
            final var outputPlane = outputPlanes.get(i);

            // transform a copy of input plane and store result in testPlane
            inputPlaneCopy.setParameters(inputPlane.getA(), inputPlane.getB(), inputPlane.getC(),
                    inputPlane.getD());
            currentEstimation.transform(inputPlaneCopy, testPlane);

            return getResidual(outputPlane, testPlane);
        }

        @Override
        public boolean isReady() {
            return PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<EuclideanTransformation3D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<EuclideanTransformation3D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<EuclideanTransformation3D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<EuclideanTransformation3D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.this,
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
