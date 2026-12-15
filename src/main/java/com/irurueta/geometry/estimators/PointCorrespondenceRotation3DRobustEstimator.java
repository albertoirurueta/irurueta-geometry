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
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.refiners.PointCorrespondenceRotation3DRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best 3D rotation (about the origin)
 * for collections of matching 3D points.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Residuals are the Euclidean distances between each output point and the corresponding rotated input point.
 * A minimum of {@link #MINIMUM_SIZE} point correspondences is required, and the points must not be collinear
 * with the origin.
 * <p>
 * Provided points are never modified.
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
public abstract class PointCorrespondenceRotation3DRobustEstimator extends Rotation3DRobustEstimator {

    /**
     * Minimum number of matched points required to estimate a 3D
     * rotation.
     */
    public static final int MINIMUM_SIZE = PointCorrespondenceRotation3DEstimator.MINIMUM_SIZE;

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * List of points to be used to estimate a 3D rotation.
     * Each point in the list of input points must be matched with the
     * corresponding point in the list of output points located at the same
     * position. Hence, both input points and output points must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Point3D> inputPoints;

    /**
     * List of points to be used to estimate a 3D rotation.
     * Each point in the list of output points must be matched with the
     * corresponding point in the list of input points located at the same
     * position. Hence, both input points and output points must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Point3D> outputPoints;

    /**
     * Constructor.
     */
    protected PointCorrespondenceRotation3DRobustEstimator() {
        super();
    }

    /**
     * Constructor with lists of points to be used to estimate a 3D
     * rotation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points ot be used to estimate a 3D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PointCorrespondenceRotation3DRobustEstimator(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        this();
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected PointCorrespondenceRotation3DRobustEstimator(
            final Rotation3DRobustEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor with listener and lists of points to be used to estimate a
     * 3D rotation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points to be used to estimate a 3D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PointCorrespondenceRotation3DRobustEstimator(
            final Rotation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        this(listener);
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Returns minimum number of matched points required to start the
     * estimation, which is always {@link #MINIMUM_SIZE} (i.e. 2 points), since
     * there is no weak minimum size for point correspondences.
     *
     * @return minimum number of matched points required to start the estimation.
     */
    public int getMinimumPoints() {
        return MINIMUM_SIZE;
    }

    /**
     * Returns list of input points to be used to estimate a 3D
     * rotation.
     * Each point in the list of input points must be matched with the
     * corresponding point in the list of output points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input points to be used to estimate a 3D
     * rotation.
     */
    public List<Point3D> getInputPoints() {
        return inputPoints;
    }

    /**
     * Returns list of output points to be used to estimate a 3D
     * rotation.
     * Each point in the list of output points must be matched with the
     * corresponding point in the list of input points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output points to be used to estimate a 3D
     * rotation.
     */
    public List<Point3D> getOutputPoints() {
        return outputPoints;
    }

    /**
     * Sets lists of points to be used to estimate a 3D rotation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points to be used to estimate a 3D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public final void setPoints(final List<Point3D> inputPoints, final List<Point3D> outputPoints)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Indicates if estimator is ready to start the 3D rotation
     * estimation.
     * This is true when input data (i.e. lists of matched points) are provided
     * and a minimum of MINIMUM_SIZE points are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPoints != null && outputPoints != null && inputPoints.size() == outputPoints.size()
                && inputPoints.size() >= MINIMUM_SIZE;
    }

    /**
     * Returns quality scores corresponding to each pair of matched points.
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
     * Sets quality scores corresponding to each pair of matched points.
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
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate the
     *               best 3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator();
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator();
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator();
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator();
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator();
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param inputPoints  list of input points to be used to estimate an
     *                    3D rotation.
     * @param outputPoints list of output points to be used to estimate an
     *                    3D rotation.
     * @param method      method of a robust estimator algorithm to estimate the
     *                    best 3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            case PROSAC ->
                    new PROSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            case PROMEDS ->
                    new PROMedSPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(listener);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(listener);
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator(listener);
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator(listener);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points to be used to estimate a 3D
     *                    rotation.
     * @param method      method of a robust estimator algorithm to estimate the best
     *                    3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator();
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator();
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator(qualityScores);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator();
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param inputPoints    list of input points to be used to estimate an
     *                      3D rotation.
     * @param outputPoints   list of output points to be used to estimate an
     *                      3D rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator(
                    inputPoints, outputPoints, qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator(
                    inputPoints, outputPoints, qualityScores);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(listener);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(listener);
            case PROSAC ->
                    new PROSACPointCorrespondenceRotation3DRobustEstimator(listener, qualityScores);
            case PROMEDS ->
                    new PROMedSPointCorrespondenceRotation3DRobustEstimator(listener, qualityScores);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPoints    list of input points to be used to estimate a 3D
     *                      rotation.
     * @param outputPoints   list of output points to be used to estimate a 3D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints, qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints, qualityScores);
            default -> new RANSACPointCorrespondenceRotation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param inputPoints  list of input points to be used to estimate an
     *                    3D rotation.
     * @param outputPoints list of output points to be used to estimate an
     *                    3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        return create(inputPoints, outputPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points to be used to estimate a 3D
     *                    rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        return create(listener, inputPoints, outputPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param inputPoints    list of input points to be used to estimate a 3D
     *                      rotation.
     * @param outputPoints   list of output points to be used to estimate a 3D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores) {
        return create(inputPoints, outputPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 3D rotation estimator.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPoints    list of input points to be used to estimate a 3D
     *                      rotation.
     * @param outputPoints   list of output points to be used to estimate a 3D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores) {
        return create(listener, inputPoints, outputPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution of the same provided solution
     * if refinement is not requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this
     * method will also keep covariance of refined rotation. If
     * refinement fails, or covariance is not kept, covariance is reset to null,
     * so that a covariance of a previous estimation is never reported.
     *
     * @param rotation rotation estimated by a robust estimator
     *                       without refinement.
     * @return solution after refinement (if requested) or the provided
     * non-refined solution if not requested or refinement failed.
     */
    protected Rotation3D attemptRefine(final Rotation3D rotation) {
        if (refineResult) {
            try {
                final var refiner = new PointCorrespondenceRotation3DRefiner(rotation,
                        keepCovariance, getInliersData(), inputPoints, outputPoints,
                        getRefinementStandardDeviation());
                final var result = new MatrixRotation3D();
                final var improved = refiner.refine(result);

                // keep covariance (when the error does not decrease, the fitted
                // parameters are those of the returned rotation, since
                // Levenberg-Marquardt never accepts a step increasing the error)
                covariance = keepCovariance ? refiner.getCovariance() : null;

                return improved ? result : rotation;
            } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
                // refinement failed, so we return input value, which has no
                // covariance (and any covariance of a previous estimation must
                // not be reported for it)
                covariance = null;
                return rotation;
            }
        } else {
            return rotation;
        }
    }

    /**
     * Internal method to set lists of points to be used to estimate a 3D
     * rotation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPoints  list of input points to be used to estimate a 3D
     *                    rotation.
     * @param outputPoints list of output points to be used to estimate a 3D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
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

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<Rotation3D>,
            MSACRobustEstimatorListener<Rotation3D> {

        /**
         * Copy of the input point being evaluated, so that provided input points
         * are not modified when they are rotated (rotating a point normalizes it in place).
         */
        private final HomogeneousPoint3D inputPointCopy = new HomogeneousPoint3D();

        /**
         * Point to be reused when computing residuals.
         */
        private final HomogeneousPoint3D testPoint = new HomogeneousPoint3D();

        /**
         * Input points of each sample used to estimate preliminar solutions.
         */
        private final List<Point3D> sampleInputPoints = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Output points of each sample used to estimate preliminar solutions.
         */
        private final List<Point3D> sampleOutputPoints = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Non-robust estimator used to estimate preliminar solutions from
         * each sample. It works on normalized copies, so provided points are
         * not modified.
         */
        private final PointCorrespondenceRotation3DEstimator nonRobustEstimator =
                new PointCorrespondenceRotation3DEstimator();

        /**
         * Constructor.
         */
        RobustListener() {
            // no action needed
        }

        @Override
        public int getTotalSamples() {
            return inputPoints.size();
        }

        @Override
        public int getSubsetSize() {
            return MINIMUM_SIZE;
        }

        @Override
        public void estimatePreliminarSolutions(
                final int[] samplesIndices, final List<Rotation3D> solutions) {
            sampleInputPoints.clear();
            sampleOutputPoints.clear();
            for (final var index : samplesIndices) {
                sampleInputPoints.add(inputPoints.get(index));
                sampleOutputPoints.add(outputPoints.get(index));
            }

            try {
                nonRobustEstimator.setPoints(sampleInputPoints, sampleOutputPoints);
                solutions.add(nonRobustEstimator.estimate());
            } catch (final CoincidentPointsException | LockedException | NotReadyException e) {
                // if points are coincident, no solution is added
            }
        }

        @Override
        public double computeResidual(final Rotation3D currentEstimation, final int i) {
            final var inputPoint = inputPoints.get(i);
            final var outputPoint = outputPoints.get(i);

            // rotate a copy of input point and store result in testPoint
            inputPointCopy.setHomogeneousCoordinates(inputPoint.getHomX(), inputPoint.getHomY(), inputPoint.getHomZ(),
                    inputPoint.getHomW());
            currentEstimation.rotate(inputPointCopy, testPoint);

            return outputPoint.distanceTo(testPoint);
        }

        @Override
        public boolean isReady() {
            return PointCorrespondenceRotation3DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<Rotation3D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(
                        PointCorrespondenceRotation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<Rotation3D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(
                        PointCorrespondenceRotation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<Rotation3D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(
                        PointCorrespondenceRotation3DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<Rotation3D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(
                        PointCorrespondenceRotation3DRobustEstimator.this,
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
