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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.refiners.PlaneCorrespondenceRotation3DRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best 3D rotation (about the origin)
 * for collections of matching planes.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Residuals are computed algebraically as {@code 1 - |p'·R(p)|} on normalized planes, where {@code p} is an
 * input plane, {@code p'} its matched output plane and {@code R} the estimated rotation, so that a residual of 0
 * indicates equal planes (regardless of sign).
 * <p>
 * A minimum of {@link #MINIMUM_SIZE} matched planes is required, and their normals must not be all parallel.
 * Samples made of planes passing through the origin only constrain the direction of the normals, so two valid
 * rotations exist for each such sample (they differ by a half turn about the cross product of the input
 * normals) and both are added as preliminary solutions, so that the whole data set decides which one is kept.
 * <p>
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
public abstract class PlaneCorrespondenceRotation3DRobustEstimator extends Rotation3DRobustEstimator {

    /**
     * Minimum number of matched planes required to estimate a 3D
     * rotation.
     */
    public static final int MINIMUM_SIZE = PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE;

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * List of planes to be used to estimate a 3D rotation.
     * Each plane in the list of input planes must be matched with the
     * corresponding plane in the list of output planes located at the same
     * position. Hence, both input planes and output planes must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Plane> inputPlanes;

    /**
     * List of planes to be used to estimate a 3D rotation.
     * Each plane in the list of output planes must be matched with the
     * corresponding plane in the list of input planes located at the same
     * position. Hence, both input planes and output planes must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Plane> outputPlanes;

    /**
     * Constructor.
     */
    protected PlaneCorrespondenceRotation3DRobustEstimator() {
        super();
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected PlaneCorrespondenceRotation3DRobustEstimator(
            final Rotation3DRobustEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor with lists of planes to be used to estimate a 3D
     * rotation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PlaneCorrespondenceRotation3DRobustEstimator(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this();
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Constructor with listener and lists of planes to be used to estimate a
     * 3D rotation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected PlaneCorrespondenceRotation3DRobustEstimator(
            final Rotation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this(listener);
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns minimum number of matched planes required to start the
     * estimation, which is always {@link #MINIMUM_SIZE} (i.e. 2 planes).
     *
     * @return minimum number of matched planes required to start the estimation.
     */
    public int getMinimumPlanes() {
        return MINIMUM_SIZE;
    }

    /**
     * Returns list of input planes to be used to estimate a 3D
     * rotation.
     * Each plane in the list of input planes must be matched with the
     * corresponding plane in the list of output planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input planes to be used to estimate a 3D
     * rotation.
     */
    public List<Plane> getInputPlanes() {
        return inputPlanes;
    }

    /**
     * Returns list of output planes to be used to estimate a 3D
     * rotation.
     * Each plane in the list of output planes must be matched with the
     * corresponding plane in the list of input planes located at the same
     * position. Hence, both input planes and output planes must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output planes to be used to estimate a 3D
     * rotation.
     */
    public List<Plane> getOutputPlanes() {
        return outputPlanes;
    }

    /**
     * Sets lists of planes to be used to estimate a 3D rotation.
     * Planes in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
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
     * Indicates if estimator is ready to start the 3D rotation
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
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate
     *               the best 3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator();
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator();
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator();
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator();
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator();
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param inputPlanes  list of input planes to be used to estimate a
     *                     3D rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
     * @param method       method of a robust estimator algorithm to estimate
     *                     the best 3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS ->
                    new LMedSPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(
                    inputPlanes, outputPlanes);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    inputPlanes, outputPlanes);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator(listener);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(listener);
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(listener);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(listener);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a 3D
     *                     rotation.
     * @param method       method of a robust estimator algorithm to estimate best
     *                     3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator();
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator();
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(qualityScores);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator();
        };
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param inputPlanes   list of input planes to be used to estimate a
     *                      3D rotation.
     * @param outputPlanes  list of output planes to be used to estimate a
     *                      3D rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS ->
                    new LMedSPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(
                    inputPlanes, outputPlanes, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    inputPlanes, outputPlanes, qualityScores);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator(listener);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(listener);
            case PROSAC ->
                    new PROSACPlaneCorrespondenceRotation3DRobustEstimator(listener, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, qualityScores);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPlanes   list of input planes to be used to estimate a 3D
     *                      rotation.
     * @param outputPlanes  list of output planes to be used to estimate a 3D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes,
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case MSAC -> new MSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
            case PROSAC -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes, qualityScores);
            case PROMEDS -> new PROMedSPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes, qualityScores);
            default -> new RANSACPlaneCorrespondenceRotation3DRobustEstimator(
                    listener, inputPlanes, outputPlanes);
        };
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param inputPlanes  list of input planes to be used to estimate a
     *                     3D rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        return create(inputPlanes, outputPlanes, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or its progress significantly changes.
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        return create(listener, inputPlanes, outputPlanes, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using default robust estimator method.
     *
     * @param inputPlanes   list of input planes to be used to estimate a 3D
     *                      rotation.
     * @param outputPlanes  list of output planes to be used to estimate a 3D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final double[] qualityScores) {
        return create(inputPlanes, outputPlanes, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on 3D plane
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of 3D rotation estimator.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 3D rotation estimator based on plane
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputPlanes   list of input planes to be used to estimate a 3D
     *                      rotation.
     * @param outputPlanes  list of output planes to be used to estimate a
     *                      3D rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes.
     * @return an instance of 3D rotation estimator.
     * @throws IllegalArgumentException if provided lists of planes don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static PlaneCorrespondenceRotation3DRobustEstimator create(
            final Rotation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes,
            final List<Plane> outputPlanes, final double[] qualityScores) {
        return create(listener, inputPlanes, outputPlanes, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution or the same provided solution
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
                final var refiner = new PlaneCorrespondenceRotation3DRefiner(rotation, keepCovariance,
                        getInliersData(), inputPlanes, outputPlanes, getRefinementStandardDeviation());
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
     *                         estimated rotation.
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
     * Internal method to set lists of planes to be used to estimate a 3D
     * rotation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPlanes  list of input planes to be used to estimate a 3D
     *                     rotation.
     * @param outputPlanes list of output planes to be used to estimate a
     *                     3D rotation.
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
    class RobustListener implements PROMedSRobustEstimatorListener<Rotation3D>,
            MSACRobustEstimatorListener<Rotation3D> {

        /**
         * Minimum norm of the cross product of two unit normals for them to be considered non-parallel.
         */
        private static final double MIN_CROSS_NORM = 1e-9;

        /**
         * Offsets whose absolute value is below this fraction of the norm of the plane normal are considered
         * negligible (plane passing through the origin).
         */
        private static final double RELATIVE_NEGLIGIBLE_OFFSET = 1e-9;

        /**
         * Non-robust estimator used to estimate preliminar solutions from
         * samples of matched planes.
         */
        private final PlaneCorrespondenceRotation3DEstimator nonRobustEstimator =
                new PlaneCorrespondenceRotation3DEstimator();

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
         * provided input planes are not modified when being rotated
         * (rotating a plane normalizes it in place).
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
                final int[] samplesIndices, final List<Rotation3D> solutions) {
            subsetInputPlanes.clear();
            subsetOutputPlanes.clear();
            for (final var samplesIndex : samplesIndices) {
                subsetInputPlanes.add(inputPlanes.get(samplesIndex));
                subsetOutputPlanes.add(outputPlanes.get(samplesIndex));
            }

            try {
                nonRobustEstimator.setPlanes(subsetInputPlanes, subsetOutputPlanes);
                final var rotation = nonRobustEstimator.estimate();
                solutions.add(rotation);
                addHalfTurnAlternative(rotation, solutions);
            } catch (final LockedException | NotReadyException | CoincidentPlanesException e) {
                // if planes are degenerate, no solution is added
            }
        }

        @Override
        public double computeResidual(final Rotation3D currentEstimation, final int i) {
            final var inputPlane = inputPlanes.get(i);
            final var outputPlane = outputPlanes.get(i);

            // transform a copy of input plane and store result in testPlane
            inputPlaneCopy.setParameters(inputPlane.getA(), inputPlane.getB(), inputPlane.getC(),
                    inputPlane.getD());
            currentEstimation.rotate(inputPlaneCopy, testPlane);

            return getResidual(outputPlane, testPlane);
        }

        @Override
        public boolean isReady() {
            return PlaneCorrespondenceRotation3DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<Rotation3D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(PlaneCorrespondenceRotation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<Rotation3D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(PlaneCorrespondenceRotation3DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<Rotation3D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(PlaneCorrespondenceRotation3DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<Rotation3D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(PlaneCorrespondenceRotation3DRobustEstimator.this,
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

        /**
         * Adds the second exact hypothesis of a sample made of planes passing through the origin.
         * Such planes only constrain the direction of their normals (a normal and its opposite define the same
         * plane), hence two rotations map every input plane of the sample onto its output plane. If {@code R} is the
         * rotation returned by the non-robust estimator and {@code c} is the unit cross product of the input normals,
         * the other one is {@code R * (2 * c * c' - I)}, which composes {@code R} with a half turn about {@code c}.
         * Nothing is added if the sample does not consist of planes passing through the origin.
         *
         * @param rotation  rotation estimated from the current sample.
         * @param solutions list where the alternative solution is added.
         */
        private void addHalfTurnAlternative(final Rotation3D rotation, final List<Rotation3D> solutions) {
            for (var i = 0; i < MINIMUM_SIZE; i++) {
                if (!passesThroughOrigin(subsetInputPlanes.get(i)) || !passesThroughOrigin(subsetOutputPlanes.get(i))) {
                    return;
                }
            }

            final var first = subsetInputPlanes.get(0);
            final var second = subsetInputPlanes.get(1);
            final var cx = first.getB() * second.getC() - first.getC() * second.getB();
            final var cy = first.getC() * second.getA() - first.getA() * second.getC();
            final var cz = first.getA() * second.getB() - first.getB() * second.getA();
            final var norm = Math.sqrt(cx * cx + cy * cy + cz * cz)
                    / (normalNorm(first) * normalNorm(second));
            if (norm < MIN_CROSS_NORM) {
                return;
            }
            final var length = Math.sqrt(cx * cx + cy * cy + cz * cz);
            final var axis = new double[]{cx / length, cy / length, cz / length};

            try {
                final var halfTurn = new Matrix(3, 3);
                for (var i = 0; i < 3; i++) {
                    for (var j = 0; j < 3; j++) {
                        halfTurn.setElementAt(i, j, 2.0 * axis[i] * axis[j] - (i == j ? 1.0 : 0.0));
                    }
                }
                final var matrix = rotation.asInhomogeneousMatrix();
                matrix.multiply(halfTurn);
                final var alternative = new MatrixRotation3D();
                alternative.fromMatrix(matrix);
                solutions.add(alternative);
            } catch (final WrongSizeException | InvalidRotationMatrixException ignore) {
                // alternative hypothesis cannot be computed, so only the first one is kept
            }
        }

        /**
         * Indicates whether provided plane passes through the origin of coordinates.
         *
         * @param plane plane to be checked.
         * @return true if plane passes through the origin, false otherwise.
         */
        private static boolean passesThroughOrigin(final Plane plane) {
            return Math.abs(plane.getD()) <= RELATIVE_NEGLIGIBLE_OFFSET * normalNorm(plane);
        }

        /**
         * Gets norm of the normal vector of provided plane.
         *
         * @param plane plane to be checked.
         * @return norm of the normal vector.
         */
        private static double normalNorm(final Plane plane) {
            final var a = plane.getA();
            final var b = plane.getB();
            final var c = plane.getC();
            return Math.sqrt(a * a + b * b + c * c);
        }
    }
}
