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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.EconomyQRDecomposer;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * This class defines the interface for an estimator of radial distortion.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single
 * thread for performance reasons.
 */
public abstract class RadialDistortionEstimator {

    /**
     * Default number of radial distortion parameters.
     */
    public static final int DEFAULT_NUM_K_PARAMS = 2;

    /**
     * Minimum number of radial distortion parameters.
     */
    public static final int MIN_K_PARAMS = 1;

    /**
     * Defines default focal length if none is defined.
     */
    public static final double DEFAULT_FOCAL_LENGTH = 1.0;

    /**
     * Defines default skewness if none is defined.
     */
    public static final double DEFAULT_SKEW = 0.0;

    /**
     * Default estimator type.
     */
    public static final RadialDistortionEstimatorType DEFAULT_ESTIMATOR_TYPE =
            RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR;

    /**
     * Tolerance to determine whether the linear system is rank deficient. It is relative, because the columns of the
     * system are scaled to have unit norm.
     */
    private static final double RANK_TOLERANCE = 1e-12;

    /**
     * True when estimator is estimating radial distortion.
     */
    protected boolean locked;

    /**
     * Listener to be notified of events such as when estimation starts, ends or
     * estimation progress changes.
     */
    protected RadialDistortionEstimatorListener listener;

    /**
     * Distortion center. This is usually equal to the principal point
     * of an estimated camera. If not set it is assumed to be at the origin of
     * coordinates (0,0).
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
     * Intrinsic parameters matrix.
     */
    protected Matrix kInv;

    /**
     * List of distorted points. Distorted points are obtained after radial
     * distortion is applied to an undistorted point.
     */
    protected List<Point2D> distortedPoints;

    /**
     * List of undistorted points.
     */
    protected List<Point2D> undistortedPoints;

    /**
     * Number of radial distortion parameters to estimate.
     */
    protected int numKParams;

    /**
     * Constructor.
     */
    protected RadialDistortionEstimator() {
        locked = false;
        listener = null;
        numKParams = DEFAULT_NUM_K_PARAMS;
        try {
            setInternalIntrinsic(null, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    protected RadialDistortionEstimator(final RadialDistortionEstimatorListener listener) {
        locked = false;
        this.listener = listener;
        numKParams = DEFAULT_NUM_K_PARAMS;
        try {
            setInternalIntrinsic(null, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    protected RadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        this();
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param listener          listener to be notified of events such as when estimation
     *                          starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    protected RadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                        final RadialDistortionEstimatorListener listener) {
        this(listener);
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Constructor with distortion center.
     *
     * @param distortionCenter Distortion center. This is usually equal to the
     *                         principal point of an estimated camera. If not set it is assumed to be at
     *                         the origin of coordinates (0,0).
     */
    protected RadialDistortionEstimator(final Point2D distortionCenter) {
        locked = false;
        listener = null;
        numKParams = DEFAULT_NUM_K_PARAMS;
        try {
            setInternalIntrinsic(distortionCenter, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with listener and distortion center.
     *
     * @param distortionCenter Distortion center. This is usually equal to the
     *                         principal point of an estimated camera. If not set it is assumed to be at
     *                         the origin of coordinates (0,0).
     * @param listener         listener to be notified of events such as when estimation
     *                         starts, ends or estimation progress changes.
     */
    protected RadialDistortionEstimator(
            final Point2D distortionCenter, final RadialDistortionEstimatorListener listener) {
        this(listener);
        try {
            setInternalIntrinsic(distortionCenter, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with points and distortion center.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    protected RadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                        final Point2D distortionCenter) {
        this(distortedPoints, undistortedPoints);
        try {
            setInternalIntrinsic(distortionCenter, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @param listener          listener to be notified of events such as when estimation
     *                          starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    protected RadialDistortionEstimator(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final Point2D distortionCenter,
            final RadialDistortionEstimatorListener listener) {
        this(distortedPoints, undistortedPoints, listener);
        try {
            setInternalIntrinsic(distortionCenter, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Returns listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @return listener to be notified of events.
     */
    public RadialDistortionEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final RadialDistortionEstimatorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether this instance is locked.
     *
     * @return true if this estimator is busy estimating a camera, false
     * otherwise.
     */
    public boolean isLocked() {
        return locked;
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

        try {
            setInternalIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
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
     * @throws LockedException           if estimator is locked.
     * @throws RadialDistortionException if provided value is degenerate (i.e.
     *                                   zero).
     */
    public void setHorizontalFocalLength(final double horizontalFocalLength) throws LockedException,
            RadialDistortionException {
        if (isLocked()) {
            throw new LockedException();
        }

        setInternalIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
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
     * @throws LockedException           if estimator is locked.
     * @throws RadialDistortionException if provided value is degenerate (i.e.
     *                                   zero).
     */
    public void setVerticalFocalLength(final double verticalFocalLength) throws LockedException,
            RadialDistortionException {
        if (isLocked()) {
            throw new LockedException();
        }

        setInternalIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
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

        try {
            setInternalIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Sets intrinsic parameters.
     *
     * @param distortionCenter      radial distortion center.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws LockedException           if estimator is locked.
     * @throws RadialDistortionException if focal length is degenerate (i.e.
     *                                   zero).
     */
    public final void setIntrinsic(
            final Point2D distortionCenter, final double horizontalFocalLength, final double verticalFocalLength,
            final double skew) throws LockedException, RadialDistortionException {
        if (isLocked()) {
            throw new LockedException();
        }

        setInternalIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Returns pinhole camera intrinsic parameters associated to this estimator.
     *
     * @return pinhole camera intrinsic parameters associated to this estimator.
     */
    public PinholeCameraIntrinsicParameters getIntrinsic() {
        return new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                distortionCenter != null ? distortionCenter.getInhomX() : 0.0,
                distortionCenter != null ? distortionCenter.getInhomY() : 0.0,
                skew);
    }

    /**
     * Sets intrinsic parameters for this estimator from pinhole camera
     * intrinsic parameters.
     *
     * @param intrinsic intrinsic parameters.
     * @throws LockedException           if estimator is locked.
     * @throws RadialDistortionException if focal length is degenerate (i.e.
     *                                   zero).
     */
    public void setIntrinsic(final PinholeCameraIntrinsicParameters intrinsic) throws LockedException,
            RadialDistortionException {
        setIntrinsic(new InhomogeneousPoint2D(
                intrinsic.getHorizontalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint()),
                intrinsic.getHorizontalFocalLength(),
                intrinsic.getVerticalFocalLength(),
                intrinsic.getSkewness());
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
     * Returns minimum number of required matched points to compute the radial
     * distortion. This is equal to the number of radial distortion parameters.
     * The larger the number of radial distortion parameters, the larger the
     * number of matched points required. Typically, 2 radial distortion
     * parameters are enough, since the following terms can be safely neglected
     *
     * @return minimum number of required matched points to compute the radial
     * distortion.
     */
    public int getMinNumberOfMatchedPoints() {
        return numKParams;
    }

    /**
     * Indicates if lists of corresponding distorted and undistorted points are
     * valid.
     * Lists are considered valid if they have the same number of points and
     * both have more than the required minimum of correspondences (which is 2)
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @return true if lists of points are valid, false otherwise.
     */
    public boolean areValidPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        if (distortedPoints == null || undistortedPoints == null) {
            return false;
        }
        return distortedPoints.size() == undistortedPoints.size()
                && distortedPoints.size() >= getMinNumberOfMatchedPoints();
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
     * at least 2 points.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return arePointsAvailable() && areValidPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Estimates a radial distortion.
     *
     * @return estimated radial distortion.
     * @throws LockedException                    if estimator is locked.
     * @throws NotReadyException                  if input has not yet been provided.
     * @throws RadialDistortionEstimatorException if an error occurs during
     *                                            estimation, usually because input data is not valid.
     */
    public abstract RadialDistortion estimate() throws LockedException, NotReadyException,
            RadialDistortionEstimatorException;

    /**
     * Returns type of radial distortion estimator.
     *
     * @return type of radial distortion estimator.
     */
    public abstract RadialDistortionEstimatorType getType();

    /**
     * Creates an instance of a radial distortion estimator using default
     * type.
     *
     * @return an instance of a radial distortion estimator.
     */
    public static RadialDistortionEstimator create() {
        return create(DEFAULT_ESTIMATOR_TYPE);
    }

    /**
     * Creates an instance of a radial distortion estimator using provided
     * type.
     *
     * @param type type of radial distortion estimator.
     * @return an instance of a radial distortion estimator.
     */
    public static RadialDistortionEstimator create(final RadialDistortionEstimatorType type) {
        return type == RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR
                ? new WeightedRadialDistortionEstimator() : new LMSERadialDistortionEstimator();
    }

    /**
     * Fills the two rows of the linear system that correspond to a pair of matched points.
     * Each row and its right hand side are only multiplied by the provided weight, so that the residual of the row
     * (the difference between the measured and the predicted distorted coordinate) is multiplied by the weight and
     * the sum of squared residuals of the whole system is the sum of squared distances between measured and
     * predicted distorted points, each one multiplied by the squared weight of its pair of points. Rows are not
     * normalized because that would change the weight of each point and so the solution. Conditioning is improved
     * by scaling columns in {@link #solve(Matrix, double[])}, which does not change the solution. Points aligned
     * with the distortion center produce rows of zeros in the coefficients, which is correct as those points carry
     * no information about the distortion. This code is shared by the LMSE and weighted estimators.
     *
     * @param aMatrix     matrix of the linear system, where rows {@code 2 * counter} and {@code 2 * counter + 1}
     *                    are set.
     * @param b           right hand side of the linear system, where positions {@code 2 * counter} and
     *                    {@code 2 * counter + 1} are set.
     * @param counter     index of the pair of points being processed.
     * @param distorted   distorted point.
     * @param undistorted undistorted point. It is normalized by this method.
     * @param weight      weight of the pair of points (1.0 when points are not weighted).
     */
    void fillRows(final Matrix aMatrix, final double[] b, final int counter, final Point2D distorted,
                  final Point2D undistorted, final double weight) {
        undistorted.normalize();

        final var uDenormHomX = undistorted.getHomX();
        final var uDenormHomY = undistorted.getHomY();
        final var uDenormHomW = undistorted.getHomW();

        final var uDenormInhomX = uDenormHomX / uDenormHomW;
        final var uDenormInhomY = uDenormHomY / uDenormHomW;

        // multiply intrinsic parameters by undistorted point
        final var uNormHomX = kInv.getElementAt(0, 0) * uDenormHomX
                + kInv.getElementAt(0, 1) * uDenormHomY
                + kInv.getElementAt(0, 2) * uDenormHomW;
        final var uNormHomY = kInv.getElementAt(1, 0) * uDenormHomX
                + kInv.getElementAt(1, 1) * uDenormHomY
                + kInv.getElementAt(1, 2) * uDenormHomW;
        final var uNormHomW = kInv.getElementAt(2, 0) * uDenormHomX
                + kInv.getElementAt(2, 1) * uDenormHomY
                + kInv.getElementAt(2, 2) * uDenormHomW;

        final var uNormInhomX = uNormHomX / uNormHomW;
        final var uNormInhomY = uNormHomY / uNormHomW;

        // radial distance of undistorted normalized (calibration independent) coordinates
        final var r2 = uNormInhomX * uNormInhomX + uNormInhomY * uNormInhomY;

        final var dInhomX = distorted.getInhomX();
        final var dInhomY = distorted.getInhomY();

        // radial distortion center
        var centerX = 0.0;
        var centerY = 0.0;
        if (distortionCenter != null) {
            centerX = distortionCenter.getInhomX();
            centerY = distortionCenter.getInhomY();
        }

        var a = 1.0;
        for (var i = 0; i < numKParams; i++) {
            a *= r2;

            // x and y coordinates generate linear dependent equations, for
            // that reason we need more than one point
            aMatrix.setElementAt(counter * 2, i, weight * (uDenormInhomX - centerX) * a);
            aMatrix.setElementAt(counter * 2 + 1, i, weight * (uDenormInhomY - centerY) * a);
        }

        b[counter * 2] = weight * (dInhomX - uDenormInhomX);
        b[counter * 2 + 1] = weight * (dInhomY - uDenormInhomY);
    }

    /**
     * Solves the linear system built with {@link #fillRows(Matrix, double[], int, Point2D, Point2D, double)} in the
     * least squares sense. Columns are divided by their Euclidean norm to improve conditioning (powers of
     * {@code r^2} can differ by many orders of magnitude, for instance with points expressed in pixels) and
     * coefficients are scaled back afterwards. Scaling columns does not change the solution, whereas scaling rows
     * would change the weight of each point and so the solution.
     *
     * @param aMatrix matrix of the linear system. It is modified by this method.
     * @param b       right hand side of the linear system.
     * @return solution of the system (radial distortion coefficients).
     * @throws AlgebraException                   if the system cannot be solved, or if it is rank deficient (e.g.
     *                                            there are fewer different distances from the points to the
     *                                            distortion center than coefficients).
     * @throws RadialDistortionEstimatorException if a column has a zero or non-finite norm (e.g. all the points
     *                                            are at the distortion center or all the weights are zero) or a
     *                                            coefficient is not finite.
     */
    double[] solve(final Matrix aMatrix, final double[] b) throws AlgebraException,
            RadialDistortionEstimatorException {
        final var rows = aMatrix.getRows();
        final var columns = aMatrix.getColumns();
        final var norms = new double[columns];
        for (var j = 0; j < columns; j++) {
            var sum = 0.0;
            for (var i = 0; i < rows; i++) {
                final var value = aMatrix.getElementAt(i, j);
                sum += value * value;
            }
            final var norm = Math.sqrt(sum);
            if (!Double.isFinite(norm) || norm <= 0.0) {
                throw new RadialDistortionEstimatorException("Degenerate system: column " + j
                        + " has a zero or non-finite norm");
            }
            norms[j] = norm;
        }

        for (var j = 0; j < columns; j++) {
            for (var i = 0; i < rows; i++) {
                aMatrix.setElementAt(i, j, aMatrix.getElementAt(i, j) / norms[j]);
            }
        }

        // Utils.solve is not used because it has no tolerance to detect rank deficient systems
        final var decomposer = new EconomyQRDecomposer(aMatrix);
        decomposer.decompose();
        final var params = decomposer.solve(Matrix.newFromArray(b, true), RANK_TOLERANCE).toArray(true);
        for (var j = 0; j < columns; j++) {
            params[j] /= norms[j];
            if (!Double.isFinite(params[j])) {
                throw new RadialDistortionEstimatorException("Non finite coefficient " + j);
            }
        }
        return params;
    }

    /**
     * Internally sets intrinsic parameters.
     * This method does not check whether estimator is locked.
     *
     * @param distortionCenter      radial distortion center.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws RadialDistortionException if focal length is degenerate (i.e.
     *                                   zero).
     */
    @SuppressWarnings("DuplicatedCode")
    private void setInternalIntrinsic(
            final Point2D distortionCenter, final double horizontalFocalLength, final double verticalFocalLength,
            final double skew) throws RadialDistortionException {
        this.distortionCenter = distortionCenter;
        this.horizontalFocalLength = horizontalFocalLength;
        this.verticalFocalLength = verticalFocalLength;
        this.skew = skew;

        try {
            if (kInv == null) {
                kInv = new Matrix(3, 3);
            }

            // initially matrix is zero
            final var k = new Matrix(3, 3);

            k.setElementAt(0, 0, horizontalFocalLength);
            k.setElementAt(1, 1, verticalFocalLength);
            k.setElementAt(0, 1, skew);
            // if center is not provided, values below are zero
            if (this.distortionCenter != null) {
                k.setElementAt(0, 2, this.distortionCenter.getInhomX());
                k.setElementAt(1, 2, this.distortionCenter.getInhomY());
            }
            k.setElementAt(2, 2, 1.0);

            Utils.inverse(k, kInv);
        } catch (AlgebraException e) {
            throw new RadialDistortionException(e);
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

}
