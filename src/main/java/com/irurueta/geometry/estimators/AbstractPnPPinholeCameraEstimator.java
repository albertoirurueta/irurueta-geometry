/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.*;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.*;

import java.util.ArrayList;
import java.util.List;

/**
 * Base class for pinhole camera estimators based on point correspondences using PnP (Perspective-n-Point)
 * algorithms such as EPnP and UPnP.
 * This class contains the code that is shared by those estimators.
 */
abstract class AbstractPnPPinholeCameraEstimator extends PointCorrespondencePinholeCameraEstimator {

    /**
     * Initial value of the flag indicating whether planar configuration is allowed.
     */
    static final boolean INITIAL_PLANAR_CONFIGURATION_ALLOWED = true;

    /**
     * Initial value of the flag indicating whether a dimension 2 null-space is allowed.
     */
    static final boolean INITIAL_NULLSPACE_DIMENSION2_ALLOWED = true;

    /**
     * Initial threshold to determine whether 3D matched points are in a planar configuration.
     */
    static final double INITIAL_PLANAR_THRESHOLD = 1e13;

    /**
     * Number of control points used in a general configuration.
     */
    static final int GENERAL_NUM_CONTROL_POINTS = 4;

    /**
     * Number of control points used in a planar configuration.
     */
    static final int PLANAR_NUM_CONTROL_POINTS = 3;

    /**
     * Multiple of {@code Math.ulp(1.0)} used as convergence tolerance of the
     * {@link SingularValueDecomposer} when decomposing the covariance matrix of the 3D points
     * (instead of its default {@link SingularValueDecomposer#EPS}, which is too coarse to
     * resolve the default planar threshold). Measured on 48,000 exactly planar scenes (shifts
     * 0 to 1e6, spreads 0.01 to 100) plus 189,000 general and degenerate matrices: with this
     * value the decomposition converged in every case (0 failures).
     */
    private static final double SVD_EPS_FACTOR = 4.0;

    /**
     * Factor applied to the configured convergence tolerance of the
     * {@link SingularValueDecomposer} ({@code SVD_EPS_FACTOR * Math.ulp(1.0)}) and to the
     * largest singular value of the covariance matrix of the 3D points to obtain the numerical
     * noise of its smallest singular value.
     * The decomposer only resolves singular values up to about {@code eps * s0}: on exactly
     * planar scenes, at any distance from the origin, the smallest singular value was measured
     * up to about {@code 1.2 * eps * s0} (pure SVD noise), so this factor leaves a margin of
     * about 8. The overall maximum of {@code s2 / s0} measured on exactly planar scenes
     * (dominated by coordinate rounding) was 1.5e-14, below the default planar threshold
     * (1e13 means 1e-13).
     */
    private static final double SVD_NOISE_FACTOR = 10.0;

    /**
     * Factor applied to the squared rounding error of the coordinates of the 3D points,
     * {@code (eps * scale)^2}, where {@code scale} is their largest absolute coordinate.
     * Each coordinate carries an absolute rounding error of at most {@code eps * scale / 2}, so
     * the variance of exactly planar points along the normal of their plane caused by rounding
     * is below {@code 3 / 4 * (eps * scale)^2}; this factor leaves a wide margin.
     */
    private static final double COORDINATE_NOISE_FACTOR = 100.0;

    /**
     * Number of inhomogeneous coordinates of 3D points.
     */
    private static final int INHOM_COORDS = 3;

    /**
     * Number of homogeneous coordinates of 3D points.
     */
    private static final int HOM_COORDS = 4;

    /**
     * Indicates whether the case where a dimension 2 null-space is allowed.
     * When allowed, additional constraints are taken into account to ensure
     * equality of scales so that less point correspondences are required.
     * Enabling this parameter is usually ok.
     */
    protected boolean nullspaceDimension2Allowed = INITIAL_NULLSPACE_DIMENSION2_ALLOWED;

    /**
     * Indicates whether provided correspondences were found to be laying in a
     * planar configuration during the estimation.
     */
    protected boolean isPlanar;

    /**
     * Computed control points in world coordinates.
     */
    protected List<Point3D> controlWorldPoints;

    /**
     * Contains barycentric coordinates to express 3D world point in terms of
     * control points.
     * For general configuration, each row contains 4 coordinates and alphas
     * has size nx4, where n is the number of provided 3D world points.
     * For planar configuration, each row contains 3 coordinates and alphas
     * has size nx3, where n is the number of provided 3D world points.
     * both reference frames are centered in the centroid, alphas can be used
     * in both world and camera coordinates.
     */
    protected Matrix alphas;

    /**
     * M matrix to find control points in camera coordinates.
     * M has size 2*n x 12 (general configuration) or 2*n x 9
     * (planar configuration), where n is the number of provided 2D observed
     * points.
     */
    protected Matrix m;

    /**
     * List containing columns of null-space of M. Linear combinations of these
     * columns contain possible solutions for control points coordinates in
     * camera reference (up to scale).
     * First item of the list contains last column of v, which corresponds to
     * the smallest singular value.
     * Last item of the list contains (column - number of control points) column
     * of v.
     */
    protected List<double[]> nullspace;

    /**
     * Possible solutions for the estimation.
     */
    protected List<Solution> solutions;

    /**
     * Indicates whether planar configuration is checked to determine whether
     * point correspondences are in such configuration and find a specific
     * solution for such case.
     */
    private boolean planarConfigurationAllowed = INITIAL_PLANAR_CONFIGURATION_ALLOWED;

    /**
     * Threshold to determine whether 3D matched points are in a planar
     * configuration.
     * Points are considered to be laying in a plane when the smallest singular
     * value of their covariance matrix has a value much smaller than the
     * largest one as many times as this value.
     * The SVD used to compute those singular values is configured with a
     * tolerance of a few units of machine epsilon, so its numerical noise
     * floor is several orders of magnitude below the default threshold.
     * Points are also considered planar when the smallest singular value is
     * within that noise floor (plus the rounding noise of the coordinates),
     * so exactly planar points are always detected as planar, and larger
     * thresholds make planar detection stricter, down to that noise floor
     * (about {@code 1e-14} relative to the largest singular value for the
     * default tolerance). The rounding noise of the coordinates grows with
     * {@code (Math.ulp(1.0) * scale)^2}, where {@code scale} is the largest
     * absolute coordinate, so for points far from the origin compared with
     * their spread the floor is higher (e.g. about {@code 1.6e-13} relative
     * to the largest singular value for points 1e6 away from the origin with a
     * spread of 0.01), and thresholds beyond its inverse have no further
     * effect. Use {@link #setPlanarConfigurationAllowed(boolean)}
     * to always use the general configuration instead.
     */
    private double planarThreshold = INITIAL_PLANAR_THRESHOLD;

    /**
     * Constructor.
     */
    protected AbstractPnPPinholeCameraEstimator() {
        super();
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    protected AbstractPnPPinholeCameraEstimator(final PinholeCameraEstimatorListener listener) {
        super(listener);
    }

    /**
     * Sets list of corresponding points.
     *
     * @param points3D list of corresponding 3D points.
     * @param points2D list of corresponding 2D points.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if any of the lists are null.
     * @throws WrongListSizesException  if provided lists of points don't have
     *                                  the same size and enough points.
     */
    @Override
    public void setLists(final List<Point3D> points3D, final List<Point2D> points2D) throws LockedException,
            WrongListSizesException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetListsPnP(points3D, points2D);
    }

    /**
     * Indicates whether planar configuration is checked to determine whether
     * point correspondences are in such configuration and find a specific
     * solution for such case.
     *
     * @return true to allow specific solutions for planar configurations,
     * false to always find a solution assuming the general case.
     */
    public boolean isPlanarConfigurationAllowed() {
        return planarConfigurationAllowed;
    }

    /**
     * Specifies whether planar configuration is checked to determine whether
     * point correspondences are in such configuration and find a specific
     * solution for such case.
     *
     * @param planarConfigurationAllowed true to allow specific solutions for
     *                                   planar configurations, false to always find a solution assuming the
     *                                   general case.
     * @throws LockedException if estimator is locked.
     */
    public void setPlanarConfigurationAllowed(final boolean planarConfigurationAllowed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.planarConfigurationAllowed = planarConfigurationAllowed;
    }

    /**
     * Indicates whether the case where a dimension 2 null-space is allowed.
     * When allowed, additional constraints are taken into account to ensure
     * equality of scales so that less point correspondences are required.
     * Enabling this parameter is usually ok.
     *
     * @return true to allow 2-dimensional null-space, false otherwise.
     */
    public boolean isNullspaceDimension2Allowed() {
        return nullspaceDimension2Allowed;
    }

    /**
     * Specifies whether the case where a dimension 2 null-space is allowed.
     * When allowed, additional constraints are taken into account to ensure
     * equality of scales so that less point correspondences are required.
     * Enabling this parameter is usually ok.
     *
     * @param nullspaceDimension2Allowed true to allow 2-dimensional null-space,
     *                                   false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setNullspaceDimension2Allowed(final boolean nullspaceDimension2Allowed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.nullspaceDimension2Allowed = nullspaceDimension2Allowed;
    }

    /**
     * Gets threshold to determine whether 3D matched points are in a planar
     * configuration.
     * Points are considered to be laying in a plane when the smallest singular
     * value of their covariance matrix has a value much smaller than the
     * largest one as many times as this value.
     * The SVD used to compute those singular values is configured with a
     * tolerance of a few units of machine epsilon, so its numerical noise
     * floor is several orders of magnitude below the default threshold.
     * Points are also considered planar when the smallest singular value is
     * within that noise floor (plus the rounding noise of the coordinates),
     * so exactly planar points are always detected as planar, and larger
     * thresholds make planar detection stricter, down to that noise floor
     * (about {@code 1e-14} relative to the largest singular value for the
     * default tolerance). The rounding noise of the coordinates grows with
     * {@code (Math.ulp(1.0) * scale)^2}, where {@code scale} is the largest
     * absolute coordinate, so for points far from the origin compared with
     * their spread the floor is higher (e.g. about {@code 1.6e-13} relative
     * to the largest singular value for points 1e6 away from the origin with a
     * spread of 0.01), and thresholds beyond its inverse have no further
     * effect. Use {@link #setPlanarConfigurationAllowed(boolean)}
     * to always use the general configuration instead.
     *
     * @return threshold to determine whether 3D matched points are in a planar
     * configuration.
     */
    public double getPlanarThreshold() {
        return planarThreshold;
    }

    /**
     * Sets threshold to determine whether 3D matched points are in a planar
     * configuration.
     * Points are considered to be laying in a plane when the smallest singular
     * value of their covariance matrix has a value much smaller than the
     * largest one as many times as this value.
     * The SVD used to compute those singular values is configured with a
     * tolerance of a few units of machine epsilon, so its numerical noise
     * floor is several orders of magnitude below the default threshold.
     * Points are also considered planar when the smallest singular value is
     * within that noise floor (plus the rounding noise of the coordinates),
     * so exactly planar points are always detected as planar, and larger
     * thresholds make planar detection stricter, down to that noise floor
     * (about {@code 1e-14} relative to the largest singular value for the
     * default tolerance). The rounding noise of the coordinates grows with
     * {@code (Math.ulp(1.0) * scale)^2}, where {@code scale} is the largest
     * absolute coordinate, so for points far from the origin compared with
     * their spread the floor is higher (e.g. about {@code 1.6e-13} relative
     * to the largest singular value for points 1e6 away from the origin with a
     * spread of 0.01), and thresholds beyond its inverse have no further
     * effect. Use {@link #setPlanarConfigurationAllowed(boolean)}
     * to always use the general configuration instead.
     *
     * @param planarThreshold threshold to determine whether 3D matched points
     *                        are in a planar configuration.
     * @throws IllegalArgumentException if provided threshold is negative.
     * @throws LockedException          if estimator is locked.
     */
    public void setPlanarThreshold(final double planarThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (planarThreshold < 0.0) {
            throw new IllegalArgumentException();
        }
        this.planarThreshold = planarThreshold;
    }

    /**
     * Indicates if provided point correspondences are normalized to increase
     * the accuracy of the estimation.
     *
     * @return true if input point correspondences will be normalized, false
     * otherwise.
     */
    @Override
    public boolean arePointCorrespondencesNormalized() {
        return false;
    }

    /**
     * Specifies whether provided point correspondences are normalized to
     * increase the accuracy of the estimation.
     *
     * @param normalize true if input point correspondences will be normalized,
     *                  false otherwise.
     * @throws LockedException if estimator is locked.
     */
    @Override
    public void setPointCorrespondencesNormalized(final boolean normalize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
    }

    /**
     * Indicates whether provided correspondences were found to be laying in a
     * planar configuration during the estimation.
     *
     * @return true if point correspondences are in a planar configuration,
     * false otherwise.
     */
    public boolean isPlanar() {
        return isPlanar;
    }

    /**
     * Internal method that actually computes the normalized pinhole camera
     * internal matrix.
     * This implementation makes no action.
     *
     * @param points3D list of 3D points. Points might or might not be
     *                 normalized.
     * @param points2D list of 2D points. Points might or might not be
     *                 normalized.
     * @return matrix of estimated pinhole camera.
     */
    @Override
    protected Matrix internalEstimate(final List<Point3D> points3D, final List<Point2D> points2D) {
        return null;
    }

    /**
     * Internal method to set list of corresponding points (it does not check
     * if estimator is locked).
     *
     * @param points3D list of corresponding 3D points.
     * @param points2D list of corresponding 2D points.
     * @throws IllegalArgumentException if any of the lists are null
     * @throws WrongListSizesException  if provided lists of points don't have
     *                                  the same size and enough points.
     */
    void internalSetListsPnP(final List<Point3D> points3D, final List<Point2D> points2D)
            throws WrongListSizesException {

        if (points3D == null || points2D == null) {
            throw new IllegalArgumentException();
        }

        if (!areValidLists(points3D, points2D)) {
            throw new WrongListSizesException();
        }

        this.points3D = points3D;
        this.points2D = points2D;
    }

    /**
     * Picks best solution (the one having the smallest re-projection error).
     *
     * @return best solution.
     */
    Solution pickBestSolution() {
        return pickSmallestReprojectionError();
    }

    /**
     * Picks best solution for planar configurations when intrinsic parameters
     * are known: the one having the smallest re-projection error among those
     * having most of the 3D points in front of the camera.
     * <p>
     * For planar configurations, a camera {@code Pm} that sees the plane from
     * behind (all points behind the camera) produces exactly the same
     * projections as the camera {@code Pt = -Pm * S} located at its reflection
     * across the plane, where {@code S} is the 4x4 reflection across the
     * plane. Solutions are obtained up to sign, so the computed solutions may
     * contain only the mirrored camera. Hence, the reflected counterpart of
     * each solution having most points behind the camera is also considered.
     * Re-projection error alone cannot tell both cameras apart (homogeneous
     * projection does not distinguish them), so cheirality (points in front of
     * the camera) breaks the tie. If no solution has most of its points in
     * front of the camera, the one with the smallest re-projection error is
     * returned.
     *
     * @return best solution.
     */
    Solution pickBestPlanarSolution() {
        final var reflection = planeReflection();

        Solution bestSolution = null;
        var bestInFront = false;
        var bestError = Double.MAX_VALUE;
        for (final var s : solutions) {
            var candidate = s;
            var inFront = areMostPointsInFront(s.camera);
            if (!inFront && reflection != null) {
                final var reflected = reflectedSolution(s, reflection);
                if (reflected != null && areMostPointsInFront(reflected.camera)) {
                    candidate = reflected;
                    inFront = true;
                }
            }
            if (bestSolution == null || (inFront && !bestInFront)
                    || (inFront == bestInFront && candidate.reprojectionError < bestError)) {
                bestError = candidate.reprojectionError;
                bestInFront = inFront;
                bestSolution = candidate;
            }
        }

        return bestSolution;
    }

    /**
     * Estimates world to camera transformation using estimated control points
     * in world and camera coordinates as a metric transformation.
     *
     * @param controlCameraPoints control points in camera coordinates.
     * @return metric transformation relating control points from world to
     * camera coordinates.
     * @throws LockedException           never happens.
     * @throws NotReadyException         never happens.
     * @throws CoincidentPointsException if a point degeneracy has occurred.
     */
    MetricTransformation3D worldToCameraTransformationMetric(final List<Point3D> controlCameraPoints)
            throws LockedException, NotReadyException, CoincidentPointsException {
        final var estimator = new MetricTransformation3DEstimator(controlWorldPoints, controlCameraPoints, isPlanar);
        return estimator.estimate();
    }

    /**
     * Number of equations required to solve constraints for case 1 to 4.
     *
     * @param numControl number of control points.
     * @return number of constraint equations.
     */
    static int numEquations(final int numControl) {
        var numEquations = 0;
        for (var i = 1; i < numControl; i++) {
            numEquations += i;
        }
        return numEquations;
    }

    /**
     * Right term of linearized system of equations to solve betas.
     *
     * @param controlWorldPoints control points in world coordinates.
     * @return right term.
     */
    static double[] rhos(final List<Point3D> controlWorldPoints) {
        final var numControl = controlWorldPoints.size();
        final var numEquations = numEquations(numControl);
        final var rhos = new double[numEquations];

        // squared distance from control world i to control world j
        double dcijSqr;
        var pos = 0;
        for (var i = 0; i < numControl; i++) {
            final var ci = controlWorldPoints.get(i);

            for (var j = i + 1; j < numControl; j++) {
                final var cj = controlWorldPoints.get(j);

                dcijSqr = Math.pow(ci.distanceTo(cj), 2.0);
                rhos[pos] = dcijSqr;
                pos++;
            }
        }

        return rhos;
    }

    /**
     * Total re-projection error for provided camera.
     *
     * @param camera camera to estimate re-projection error.
     * @return reprojection error.
     */
    double reprojectionError(final PinholeCamera camera) {
        final var n = points2D.size();

        Point3D point3D;
        final var projected = Point2D.create();
        Point2D point2D;
        var error = 0.0;
        for (var i = 0; i < n; i++) {
            point3D = points3D.get(i);
            point2D = points2D.get(i);
            camera.project(point3D, projected);
            error += projected.distanceTo(point2D);
        }
        return error;
    }

    /**
     * Computes list of control points from provided array containing one column
     * of the null-space of M or a linear combination of columns of the
     * null-space.
     *
     * @param v one column of the null-space of M or a linear combination of
     *          columns of the null-space.
     * @return control points.
     */
    List<Point3D> controlPointsFromV(final double[] v) {
        final var numControl = controlWorldPoints.size();
        final var points = new ArrayList<Point3D>();

        for (var j = 0; j < numControl; j++) {
            final var k = j * 3;
            final var p = new InhomogeneousPoint3D(v[k], v[k + 1], v[k + 2]);
            points.add(p);
        }

        return points;
    }

    /**
     * Solves null-space of matrix M containing possible solutions of camera
     * coordinates of control points.
     *
     * @throws AlgebraException if something fails due to numerical
     *                          instabilities.
     */
    void solveNullspace() throws AlgebraException {
        final var rows = m.getRows();
        final var cols = m.getColumns();
        final var numControl = cols / Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

        // normalize rows of m to increase numerical accuracy
        for (var i = 0; i < rows; i++) {
            normalizeRow(m, i);
        }

        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        // Singular values are always in descending order, hence null space is in
        // the last columns of v.
        // V is 12x12 (general configuration) or 9x9 (planar configuration).
        // Each column of v contains coordinates of control points in camera
        // coordinates.
        // A solution for the linear system M*x = 0 is obtained as a linear
        // combination of the columns of v forming the null-space.
        final var v = decomposer.getV();

        // although nullity of M could be determined after SVD, it is assumed
        // instead that null-space could be located in any of the latter columns
        // of v up to the number of control points.
        // Hence, for general configuration we pick the last 4 columns of v and
        // for planar configuration we pick the last 3.

        // extract null points from the null space
        nullspace = new ArrayList<>();
        final var colsMinusOne = cols - 1;
        for (var i = 0; i < numControl; i++) {
            final var column = colsMinusOne - i;

            // each picked column of v contains a possible solution
            final var vCol = v.getSubmatrixAsArray(0, column, colsMinusOne, column);
            nullspace.add(vCol);
        }
    }

    /**
     * Computes the coordinates of each provided world point in terms of
     * estimated control points in world coordinates.
     * Such coordinates (i.e. barycentric coordinates) are stored in alphas
     * matrix, where each row contains the coordinates of each world point in
     * terms of control points.
     * For general configuration, each row contains 4 coordinates and alphas
     * has size nx4, where n is the number of provided 3D world points.
     * For planar configuration, each row contains 3 coordinates and alphas
     * has size nx3, where n is the number of provided 3D world points.
     * Because world and camera coordinates are related by a rotation (since
     * both reference frames are centered in the centroid), alphas can be used
     * in both world and camera coordinates.
     *
     * @throws AlgebraException if there are numerical instabilities.
     */
    void computeBarycentricCoordinates() throws AlgebraException {
        // we need to express world points in terms of control points in world
        // coordinates

        // In the general configuration case:
        // For a point p1 in world inhomogeneous coordinates
        // p1 =  alpha1 + c1 + alpha2 * c2 + alpha3 * c3 + alpha4 * c4
        // where alpha1, alpha2, alpha3, alpha4 are scalars and
        // c1, c2, c3 are the control points in the principal axes and
        // centroid is the last control point c4, all 4 expressed in world
        // inhomogeneous coordinates as 3-column vectors.

        // Assuming a matrix form:
        // [p1] = [c1 c2 c3 c4]*[alpha1]
        //                      [alpha2]
        //                      [alpha3]
        //                      [alpha4]

        // or in simpler for p = C * alpha, where p is a 3-column vector, C is a
        // 3x4 matrix and alpha is a 4-1 vector.
        // This can be repeated for each i-th point so that:
        // pi = C * alphai --> alphai = inv(C)*pi
        // However, in this form C is not invertible because it is rank deficient
        // To avoid this deficiency we add the constraint that the sum of alphas
        // for a point must be 1, so we can use the reduced form:
        // [p1 - c4] = [(c1 - c4) (c2 - c4) (c3 - c4)]*[alpha1]
        //                                             [alpha2]
        //                                             [alpha3]
        // and set alpha4 = 1 - alpha1 - alpha2 - alpha3

        // This way the equation still holds:
        // p1 - c4 = (c1 - c4) * alpha1 + (c2 - c4) * alpha2 + (c3 - c4) * alpha3 =
        //         = c1 * alpha1 + c2 * alpha2 + c3 * alpha3 - c4 * (alpha1 + alpha2 + alpha3)
        // p1 = c1 * alpha1 + c2 * alpha2 * c3 * alpha3 + c4 * (1 - alpha1 - alpha2 - alpha3)

        // This way, we create reduced matrix C as having 3 rows (one for each
        // inhomogeneous coordinate) and 3 columns in the general case.

        // In the planar case we have only 3 control points, and the last one
        // (c3) is the centroid.

        final var numControl = controlWorldPoints.size();
        final var numDimensions = numControl - 1;
        final var numControlMinusTwo = numControl - 2;
        final var c = new Matrix(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, numDimensions);

        // the last control point is the centroid (or mean point)
        final var mean = controlWorldPoints.get(numDimensions);
        final var meanX = mean.getInhomX();
        final var meanY = mean.getInhomY();
        final var meanZ = mean.getInhomZ();

        for (var i = 0; i < numDimensions; i++) {
            final var controlPoint = controlWorldPoints.get(i);
            c.setElementAt(0, i, controlPoint.getInhomX() - meanX);
            c.setElementAt(1, i, controlPoint.getInhomY() - meanY);
            c.setElementAt(2, i, controlPoint.getInhomZ() - meanZ);
        }

        // to find  reduced alphas, we need to inverse the reduced C matrix and
        // multiply it by [p - centroid], where centroid can be c4 or c3 in
        // planar case.

        final var invC = Utils.inverse(c);

        // x is p - centroid, where p is each 3D world point
        final var n = points3D.size();
        final var reducedPoint = new Matrix(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, 1);
        final var reducedAlpha = new Matrix(numDimensions, 1);
        double[] buffer;
        Point3D worldPoint;
        alphas = new Matrix(n, numControl);
        for (var i = 0; i < n; i++) {
            worldPoint = points3D.get(i);
            reducedPoint.setElementAtIndex(0, worldPoint.getInhomX() - meanX);
            reducedPoint.setElementAtIndex(1, worldPoint.getInhomY() - meanY);
            reducedPoint.setElementAtIndex(2, worldPoint.getInhomZ() - meanZ);

            invC.multiply(reducedPoint, reducedAlpha);
            buffer = reducedAlpha.getBuffer();

            // copy reducedAlpha into the former components of i-th row of alphas
            alphas.setSubmatrix(i, 0, i, numControlMinusTwo, buffer);

            // The last component of each alpha for each point is computed so
            // that their sum is equal to one
            if (numControl == GENERAL_NUM_CONTROL_POINTS) {
                // general configuration
                alphas.setElementAt(i, numDimensions, 1.0 - buffer[0] - buffer[1] - buffer[2]);
            } else {
                // planar configuration
                alphas.setElementAt(i, numDimensions, 1.0 - buffer[0] - buffer[1]);
            }
        }
    }

    /**
     * Computes control points in world coordinates and determines whether
     * they are located in a planar configuration or not.
     * This method computes the centroid of provided 3D points and their
     * covariance.
     * Uses PCA by means of SVD decomposition of their covariance matrix in
     * order to find the principal directions of the cloud formed by the
     * collection of points and sets control points as the computed centroid
     * and points along the principal axes so that they form a basis that
     * can be used to express any 3D points into.
     * If the smallest singular value is close to zero in comparison to the
     * largest one (according to the planar threshold), or it is not larger
     * than the numerical noise floor of the SVD and of the coordinates, then
     * it is assumed that 3D points are in a planar
     * configuration.
     * If a planar configuration is allowed, then only 3 control points are
     * computed along the plane using the centroid and two points on the
     * principal directions of such plane.
     * Otherwise, in general configuration, 4 control points are computed as
     * the centroid and 3 points along the principal axes of the cloud of 3D
     * points.
     *
     * @throws AlgebraException if something fails because of numerical
     *                          instabilities.
     */
    void computeWorldControlPointsAndPointConfiguration() throws AlgebraException {
        final var centroid = Point3D.centroid(points3D);

        // covariance matrix elements, summed up here for speed
        var c11 = 0.0;
        var c12 = 0.0;
        var c13 = 0.0;
        var c22 = 0.0;
        var c23 = 0.0;
        var c33 = 0.0;
        double dx;
        double dy;
        double dz;
        final var n = points3D.size();
        var scale = Math.max(Math.abs(centroid.getInhomX()),
                Math.max(Math.abs(centroid.getInhomY()), Math.abs(centroid.getInhomZ())));
        for (final var point : points3D) {
            scale = Math.max(scale, Math.max(Math.abs(point.getInhomX()),
                    Math.max(Math.abs(point.getInhomY()), Math.abs(point.getInhomZ()))));
            dx = point.getInhomX() - centroid.getInhomX();
            dy = point.getInhomY() - centroid.getInhomY();
            dz = point.getInhomZ() - centroid.getInhomZ();

            c11 += dx * dx;
            c12 += dx * dy;
            c13 += dx * dz;

            c22 += dy * dy;
            c23 += dy * dz;

            c33 += dz * dz;
        }
        c11 /= n;
        c12 /= n;
        c13 /= n;
        c22 /= n;
        c23 /= n;
        c33 /= n;

        final var covar = new Matrix(3, 3);
        covar.setElementAt(0, 0, c11);
        covar.setElementAt(1, 0, c12);
        covar.setElementAt(2, 0, c13);

        covar.setElementAt(0, 1, c12);
        covar.setElementAt(1, 1, c22);
        covar.setElementAt(2, 1, c23);

        covar.setElementAt(0, 2, c13);
        covar.setElementAt(1, 2, c23);
        covar.setElementAt(2, 2, c33);

        final var decomposer = new SingularValueDecomposer(covar);
        final var eps = decomposeCovariance(decomposer);

        final var singularValues = decomposer.getSingularValues();
        final var v = decomposer.getV();

        // planar check
        int numControl;
        // Even for exactly planar points the smallest singular value is not zero: the SVD only converges
        // up to the tolerance actually used (eps = SVD_EPS_FACTOR * ulp(1.0), or the default
        // SingularValueDecomposer.EPS if the decomposition had to be retried) relative to the largest singular
        // value, and coordinates carry a rounding error of about ulp(1.0) * scale.
        // Hence the ratio criterion is combined with a noise floor that is relative to s0
        // (and translation invariant) plus the negligible coordinate rounding.
        final var s0 = Math.abs(singularValues[0]);
        final var coordinateNoise = Math.ulp(1.0) * scale;
        final var noiseFloor = SVD_NOISE_FACTOR * eps * s0
                + COORDINATE_NOISE_FACTOR * coordinateNoise * coordinateNoise;
        if (!planarConfigurationAllowed
                || Math.abs(singularValues[2]) > Math.max(s0 / planarThreshold, noiseFloor)) {
            // general configuration
            numControl = GENERAL_NUM_CONTROL_POINTS;
            isPlanar = false;
        } else {
            // planar configuration (only if allowed)
            numControl = PLANAR_NUM_CONTROL_POINTS;
            isPlanar = true;
        }

        controlWorldPoints = new ArrayList<>();

        final var centroidX = centroid.getInhomX();
        final var centroidY = centroid.getInhomY();
        final var centroidZ = centroid.getInhomZ();

        final var numDimensions = numControl - 1;
        final var k = Math.sqrt(singularValues[0] / n);
        double vx;
        double vy;
        double vz;
        for (var i = 0; i < numDimensions; i++) {
            vx = v.getElementAt(0, i) * k;
            vy = v.getElementAt(1, i) * k;
            vz = v.getElementAt(2, i) * k;

            controlWorldPoints.add(new InhomogeneousPoint3D(centroidX + vx, centroidY + vy, centroidZ + vz));
        }

        // add centroid (it will be used for the metric transformation
        // estimation)
        controlWorldPoints.add(centroid);
    }

    /**
     * Decomposes the covariance matrix of the 3D points with a tight convergence
     * tolerance ({@code SVD_EPS_FACTOR * Math.ulp(1.0)}), so that its smallest
     * singular value is resolved finely enough for the default planar threshold.
     * If the decomposition does not converge within the maximum number of
     * iterations with that tolerance, it is retried once with the default
     * tolerance ({@link SingularValueDecomposer#EPS}), so that the planar check
     * never fails where it used to succeed (planar detection then becomes as
     * coarse as before the tolerance was tightened).
     *
     * @param decomposer decomposer whose input matrix is the covariance matrix
     *                   of the 3D points.
     * @return convergence tolerance actually used by the decomposition.
     * @throws AlgebraException if the decomposition fails even with the default
     *                          tolerance.
     */
    static double decomposeCovariance(final SingularValueDecomposer decomposer) throws AlgebraException {
        final var eps = SVD_EPS_FACTOR * Math.ulp(1.0);
        decomposer.setEps(eps);
        try {
            decomposer.decompose();
            return eps;
        } catch (final NoConvergenceException e) {
            decomposer.setEps(SingularValueDecomposer.EPS);
            decomposer.decompose();
            return SingularValueDecomposer.EPS;
        }
    }

    /**
     * Picks the solution having the smallest re-projection error.
     *
     * @return solution having the smallest re-projection error.
     */
    private Solution pickSmallestReprojectionError() {
        Solution bestSolution = null;
        var bestError = Double.MAX_VALUE;
        for (final var s : solutions) {
            if (s.reprojectionError < bestError) {
                bestError = s.reprojectionError;
                bestSolution = s;
            }
        }
        return bestSolution;
    }

    /**
     * Computes the 4x4 matrix of the reflection across the plane containing the
     * control points in world coordinates (only for planar configurations).
     *
     * @return reflection matrix, or null if it cannot be computed.
     */
    private Matrix planeReflection() {
        if (controlWorldPoints == null || controlWorldPoints.size() < PLANAR_NUM_CONTROL_POINTS) {
            return null;
        }
        // last control point is the centroid, and the others span the plane
        final var origin = controlWorldPoints.get(controlWorldPoints.size() - 1);
        final var c0 = controlWorldPoints.get(0);
        final var c1 = controlWorldPoints.get(1);
        final var u = new double[]{
                c0.getInhomX() - origin.getInhomX(), c0.getInhomY() - origin.getInhomY(),
                c0.getInhomZ() - origin.getInhomZ()};
        final var v = new double[]{
                c1.getInhomX() - origin.getInhomX(), c1.getInhomY() - origin.getInhomY(),
                c1.getInhomZ() - origin.getInhomZ()};
        final var normal = new double[]{
                u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        final var norm = Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
        if (norm == 0.0 || !Double.isFinite(norm)) {
            return null;
        }
        for (var i = 0; i < normal.length; i++) {
            normal[i] /= norm;
        }
        final var o = new double[]{origin.getInhomX(), origin.getInhomY(), origin.getInhomZ()};
        final var offset = 2.0 * (normal[0] * o[0] + normal[1] * o[1] + normal[2] * o[2]);

        try {
            // X' = (I - 2 n n') X + 2 (n' o) n
            final var result = Matrix.identity(HOM_COORDS, HOM_COORDS);
            for (var r = 0; r < INHOM_COORDS; r++) {
                for (var c = 0; c < INHOM_COORDS; c++) {
                    result.setElementAt(r, c, result.getElementAt(r, c) - 2.0 * normal[r] * normal[c]);
                }
                result.setElementAt(r, INHOM_COORDS, offset * normal[r]);
            }
            return result;
        } catch (final WrongSizeException e) {
            return null;
        }
    }

    /**
     * Computes the solution whose camera is the reflection across the plane of
     * the points of the camera of provided solution, i.e. {@code -P * S}. The
     * resulting camera is decomposed, so that its intrinsic parameters,
     * rotation and center are available.
     *
     * @param solution   solution to be reflected.
     * @param reflection 4x4 reflection across the plane.
     * @return reflected solution, or null if it cannot be computed.
     */
    private Solution reflectedSolution(final Solution solution, final Matrix reflection) {
        try {
            final var matrix = solution.camera.getInternalMatrix().multiplyAndReturnNew(reflection);
            matrix.multiplyByScalar(-1.0);
            final var result = new Solution();
            result.camera = new PinholeCamera(matrix);
            // decompose so that intrinsic parameters, rotation and center are available, as for other solutions
            result.camera.decompose();
            result.reprojectionError = reprojectionError(result.camera);
            return result;
        } catch (final WrongSizeException | CameraException e) {
            return null;
        }
    }

    /**
     * Indicates whether more than half of provided 3D points are located in
     * front of provided camera. Provided 3D points are not modified.
     *
     * @param camera camera to be checked.
     * @return true if most points are in front of the camera, false otherwise
     * (or if cheirality cannot be determined).
     */
    private boolean areMostPointsInFront(final PinholeCamera camera) {
        if (camera == null) {
            return false;
        }
        try {
            // a copy is used, since computing cheirality normalizes the point
            final var copy = Point3D.create();
            var inFront = 0;
            for (final var point : points3D) {
                copy.setHomogeneousCoordinates(point.getHomX(), point.getHomY(), point.getHomZ(), point.getHomW());
                if (camera.isPointInFrontOfCamera(copy)) {
                    inFront++;
                }
            }
            return 2 * inFront > points3D.size();
        } catch (final CameraException e) {
            return false;
        }
    }

    /**
     * Normalizes provided row of m.
     *
     * @param m   matrix to be normalized.
     * @param row row to be normalized.
     */
    private static void normalizeRow(final Matrix m, final int row) {
        final var cols = m.getColumns();

        var norm = 0.0;
        for (var i = 0; i < cols; i++) {
            norm += Math.pow(m.getElementAt(row, i), 2.0);
        }
        norm = Math.sqrt(norm);

        for (var i = 0; i < cols; i++) {
            m.setElementAt(row, i, m.getElementAt(row, i) / norm);
        }
    }

    /**
     * A possible solution.
     */
    static class Solution {
        /**
         * Pinhole camera using provided intrinsic parameters and estimated
         * transformation for this solution.
         */
        protected PinholeCamera camera;

        /**
         * Re-projection error.
         */
        protected double reprojectionError;

        /**
         * Constructor.
         */
        Solution() {
            // no action needed
        }
    }
}
