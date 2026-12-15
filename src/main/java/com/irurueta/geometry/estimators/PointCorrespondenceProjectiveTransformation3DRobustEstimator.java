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

import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.ProjectiveTransformation3D;
import com.irurueta.geometry.refiners.PointCorrespondenceProjectiveTransformation3DRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best projective
 * 3D transformation for collection of matching 3D points.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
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
public abstract class PointCorrespondenceProjectiveTransformation3DRobustEstimator
        extends ProjectiveTransformation3DRobustEstimator {

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * List of points to be used to estimate a projective 3D transformation.
     * Each point in the list of input points must be matched with the
     * corresponding point in the list of output points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Point3D> inputPoints;

    /**
     * List of points to be used to estimate a projective 3D transformation.
     * Each point in the list of output points must be matched with the
     * corresponding point in the list of input points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Point3D> outputPoints;

    /**
     * Constructor.
     */
    protected PointCorrespondenceProjectiveTransformation3DRobustEstimator() {
        super();
    }

    /**
     * Constructor with lists of points to be used to estimate a projective 3D
     * transformation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PointCorrespondenceProjectiveTransformation3DRobustEstimator(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        super();
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 stars, ends or its progress significantly changes.
     */
    protected PointCorrespondenceProjectiveTransformation3DRobustEstimator(
            final ProjectiveTransformation3DRobustEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor with listener and lists of points to be used to estimate a
     * projective 3D transformation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PointCorrespondenceProjectiveTransformation3DRobustEstimator(
            final ProjectiveTransformation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        super(listener);
        internalSetPoints(inputPoints, outputPoints);
    }

    /**
     * Returns list of input points to be used to estimate a projective 3D
     * transformation.
     * Each point in the list of input points must be matched with the
     * corresponding point in the list of output points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input points to be used to estimate a projective 3D
     * transformation.
     */
    public List<Point3D> getInputPoints() {
        return inputPoints;
    }

    /**
     * Returns list of output points to be used to estimate a projective 3D
     * transformation.
     * Each point in the list of output points must be matched with the
     * corresponding point in the list of input points located at the same
     * position. Hence, both input points and output points must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output points to be used to estimate an affine 2D
     * transformation.
     */
    public List<Point3D> getOutputPoints() {
        return outputPoints;
    }

    /**
     * Sets lists of points to be used to estimate a projective 3D
     * transformation.
     * Points in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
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
     * Indicates if estimator is ready to start the projective 3D transformation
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
     * Creates a projective 3D transformation estimator based on 2D point
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate
     *               best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator();
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @param method       method of a robust estimator algorithm to estimate
     *                     best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate
     *                 best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @param method       method of a robust estimator algorithm to estimate
     *                     the best affine 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener, final List<Point3D> inputPoints,
            final List<Point3D> outputPoints, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate
     *                      best projective 3D transformation.
     * @return an instance of affine 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator();
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(qualityScores);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator();
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param inputPoints   list of input points to be used to estimate a
     *                      projective 3D transformation.
     * @param outputPoints  list of output points to be used to estimate a
     *                      projective 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate
     *                      best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints, qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints, qualityScores);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    inputPoints, outputPoints);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate
     *                      best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, qualityScores);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPoints   list of input points to be used to estimate a
     *                      projective 3D transformation.
     * @param outputPoints  list of output points to be used to estimate a
     *                      projective 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate
     *                      best projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener, final List<Point3D> inputPoints,
            final List<Point3D> outputPoints, final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case MSAC -> new MSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
            case PROSAC -> new PROSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints, qualityScores);
            case PROMEDS -> new PROMedSPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints, qualityScores);
            default -> new RANSACPointCorrespondenceProjectiveTransformation3DRobustEstimator(
                    listener, inputPoints, outputPoints);
        };
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        return create(inputPoints, outputPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints) {
        return create(listener, inputPoints, outputPoints, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param inputPoints   list of input points to be used to estimate a
     *                      projective 3D transformation.
     * @param outputPoints  list of output points to be used to estimate a
     *                      projective 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores) {
        return create(inputPoints, outputPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of projective 3D transformation estimator.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener, final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a projective 3D transformation estimator based on 3D point
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPoints   list of input points to be used to estimate a
     *                      projective 3D transformation.
     * @param outputPoints  list of output points to be used to estimate a
     *                      projective 3D transformation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of projective 3D transformation estimator.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PointCorrespondenceProjectiveTransformation3DRobustEstimator create(
            final ProjectiveTransformation3DRobustEstimatorListener listener,
            final List<Point3D> inputPoints, final List<Point3D> outputPoints, final double[] qualityScores) {
        return create(listener, inputPoints, outputPoints, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution of the same provided solution
     * if refinement is not requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this
     * method will also keep covariance of refined transformation.
     *
     * @param transformation transformation estimated by a robust estimator
     *                       without refinement.
     * @return solution after refinement (if requested) or the provided
     * non-refined solution if not requested or refinement failed.
     */
    @SuppressWarnings("DuplicatedCode")
    protected ProjectiveTransformation3D attemptRefine(final ProjectiveTransformation3D transformation) {
        if (refineResult) {
            final var refiner = new PointCorrespondenceProjectiveTransformation3DRefiner(transformation, keepCovariance,
                    getInliersData(), inputPoints, outputPoints, getRefinementStandardDeviation());

            try {
                final var result = new ProjectiveTransformation3D();
                final var improved = refiner.refine(result);

                if (keepCovariance) {
                    // keep covariance
                    covariance = refiner.getCovariance();
                }

                return improved ? result : transformation;
            } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
                // refinement failed, so we return input value
                return transformation;
            }
        } else {
            return transformation;
        }
    }

    /**
     * Internal method to set lists of points to be used to estimate a
     * projective 3D transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPoints  list of input points to be used to estimate a
     *                     projective 3D transformation.
     * @param outputPoints list of output points to be used to estimate a
     *                     projective 3D transformation.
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
    class RobustListener implements PROMedSRobustEstimatorListener<ProjectiveTransformation3D>,
            MSACRobustEstimatorListener<ProjectiveTransformation3D> {

        /**
         * Point to be reused when computing residuals.
         */
        private final Point3D testPoint = Point3D.create(CoordinatesType.HOMOGENEOUS_COORDINATES);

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
                final int[] samplesIndices, final List<ProjectiveTransformation3D> solutions) {
            final var inputPoint1 = inputPoints.get(samplesIndices[0]);
            final var inputPoint2 = inputPoints.get(samplesIndices[1]);
            final var inputPoint3 = inputPoints.get(samplesIndices[2]);
            final var inputPoint4 = inputPoints.get(samplesIndices[3]);
            final var inputPoint5 = inputPoints.get(samplesIndices[4]);

            final var outputPoint1 = outputPoints.get(samplesIndices[0]);
            final var outputPoint2 = outputPoints.get(samplesIndices[1]);
            final var outputPoint3 = outputPoints.get(samplesIndices[2]);
            final var outputPoint4 = outputPoints.get(samplesIndices[3]);
            final var outputPoint5 = outputPoints.get(samplesIndices[4]);

            try {
                final var transformation = new ProjectiveTransformation3D(inputPoint1, inputPoint2,
                        inputPoint3, inputPoint4, inputPoint5, outputPoint1, outputPoint2, outputPoint3,
                        outputPoint4, outputPoint5);
                solutions.add(transformation);
            } catch (final CoincidentPointsException e) {
                // if points are coincident, no solution is added
            }
        }

        @Override
        public double computeResidual(final ProjectiveTransformation3D currentEstimation, final int i) {
            final var inputPoint = inputPoints.get(i);
            final var outputPoint = outputPoints.get(i);

            // transform input point and store result in testPoint
            currentEstimation.transform(inputPoint, testPoint);

            return outputPoint.distanceTo(testPoint);
        }

        @Override
        public boolean isReady() {
            return PointCorrespondenceProjectiveTransformation3DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<ProjectiveTransformation3D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(
                        PointCorrespondenceProjectiveTransformation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<ProjectiveTransformation3D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(
                        PointCorrespondenceProjectiveTransformation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<ProjectiveTransformation3D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(
                        PointCorrespondenceProjectiveTransformation3DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<ProjectiveTransformation3D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(
                        PointCorrespondenceProjectiveTransformation3DRobustEstimator.this,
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
