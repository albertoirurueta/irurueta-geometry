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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.ArrayList;
import java.util.List;

/**
 * UPnP (Uncalibrated Perspective-n-Point) implementation to estimate pinhole
 * cameras from 2D/3D point correspondences.
 * This class besides determining camera pose is also capable to find its focal
 * length assuming unitary aspect ratio (equal horizontal and vertical focal
 * lengths) and that the resulting focal length is positive.
 * For planar configurations the reprojection error cannot distinguish a camera
 * from its mirror image across the plane, hence the solution having most points
 * in front of the camera is preferred (the reflected counterpart of each
 * candidate is also considered). General configurations keep the solution with
 * the smallest reprojection error.
 * This class is an implementation following the one proposed by Adrian
 * Penate-Senchez et al. on "Exhaustive Linearization for Robust Camera Pose and
 * Focal Length Estimation".
 * Paper can be found at:
 * <a href="http://www.iri.upc.edu/files/scidoc/1404-Exhaustive-linearization-for-robust-camera-pose-and-focal-length-estimation.pdf">
 *     http://www.iri.upc.edu/files/scidoc/1404-Exhaustive-linearization-for-robust-camera-pose-and-focal-length-estimation.pdf
 * </a>
 */
@SuppressWarnings("DuplicatedCode")
public class UPnPPointCorrespondencePinholeCameraEstimator extends AbstractPnPPinholeCameraEstimator {

    /**
     * Indicates that by default planar configuration is checked to determine
     * whether point correspondences are in such configuration and find a
     * specific solution for such case.
     */
    public static final boolean DEFAULT_PLANAR_CONFIGURATION_ALLOWED = INITIAL_PLANAR_CONFIGURATION_ALLOWED;

    /**
     * Indicates that by default a dimension 2 null-space is not allowed.
     */
    public static final boolean DEFAULT_NULLSPACE_DIMENSION2_ALLOWED = INITIAL_NULLSPACE_DIMENSION2_ALLOWED;

    /**
     * Default threshold to determine whether 3D matched points are in a planar
     * configuration.
     * Points are considered to be laying in a plane when the smallest singular
     * value of their covariance matrix has a value much smaller than the second
     * smallest as many times as this value.
     */
    public static final double DEFAULT_PLANAR_THRESHOLD = INITIAL_PLANAR_THRESHOLD;

    /**
     * Default skewness value.
     */
    public static final double DEFAULT_SKEWNESS = 0.0;

    /**
     * Default value for horizontal coordinate of principal point.
     */
    public static final double DEFAULT_HORIZONTAL_PRINCIPAL_POINT = 0.0;

    /**
     * Default value for vertical coordinate of principal point.
     */
    public static final double DEFAULT_VERTICAL_PRINCIPAL_POINT = 0.0;

    /**
     * Maximum number of passes used to refine the focal length when skewness is not zero.
     */
    private static final int MAX_SKEWNESS_ITERATIONS = 30;

    /**
     * Maximum absolute value of the skewness to focal length ratio for which iterations are performed.
     * The focal length estimated on the first passes is biased, hence this is far above the ratio of real cameras.
     */
    private static final double MAX_SKEWNESS_RATIO = 1.0;

    /**
     * Relative change of the skewness to focal length ratio below which iterations are considered converged.
     */
    private static final double SKEWNESS_RATIO_CONVERGENCE = 1e-9;

    /**
     * Skewness value of intrinsic parameters to be used on estimated camera.
     */
    private double skewness = DEFAULT_SKEWNESS;

    /**
     * Horizontal coordinate of principal point on intrinsic parameters to be
     * used on estimated camera.
     */
    private double horizontalPrincipalPoint = DEFAULT_HORIZONTAL_PRINCIPAL_POINT;

    /**
     * Vertical coordinate of principal point on intrinsic parameters to be
     * used on estimated camera.
     */
    private double verticalPrincipalPoint = DEFAULT_VERTICAL_PRINCIPAL_POINT;

    /**
     * Current estimation of skewness divided by focal length, used to build matrix M.
     * It is 0.0 on the first pass and updated iteratively when skewness is not zero.
     */
    private double skewnessRatio;

    /**
     * Constructor.
     */
    public UPnPPointCorrespondencePinholeCameraEstimator() {
        super();
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    public UPnPPointCorrespondencePinholeCameraEstimator(final PinholeCameraEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor.
     *
     * @param points3D list of corresponding 3D points.
     * @param points2D list of corresponding 2D points.
     * @throws IllegalArgumentException if any of the lists are null.
     * @throws WrongListSizesException  if provided lists of points don't have
     *                                  the same size and enough points.
     */
    public UPnPPointCorrespondencePinholeCameraEstimator(
            final List<Point3D> points3D, final List<Point2D> points2D) throws WrongListSizesException {
        super();
        internalSetListsPnP(points3D, points2D);
    }

    /**
     * Constructor.
     *
     * @param points3D list of corresponding 3D points.
     * @param points2D list of corresponding 2D points.
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if any of the lists are null.
     * @throws WrongListSizesException  if provided lists of points don't have
     *                                  the same size and enough points.
     */
    public UPnPPointCorrespondencePinholeCameraEstimator(
            final List<Point3D> points3D, final List<Point2D> points2D, final PinholeCameraEstimatorListener listener)
            throws WrongListSizesException {
        super(listener);
        internalSetListsPnP(points3D, points2D);
    }

    /**
     * Gets skewness value of intrinsic parameters to be used on estimated
     * camera.
     *
     * @return skewness value of intrinsic parameters to be used on estimated
     * camera.
     */
    public double getSkewness() {
        return skewness;
    }

    /**
     * Sets skewness value of intrinsic parameters to be used on estimated
     * camera.
     *
     * @param skewness skewness value of intrinsic parameters to be used on
     *                 estimated camera.
     * @throws LockedException if estimator is locked.
     */
    public void setSkewness(final double skewness) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.skewness = skewness;
    }

    /**
     * Returns horizontal coordinate of principal point on intrinsic parameters
     * to be used on estimated camera.
     *
     * @return horizontal coordinate of principal point on intrinsic parameters
     * to be used on estimated camera.
     */
    public double getHorizontalPrincipalPoint() {
        return horizontalPrincipalPoint;
    }

    /**
     * Sets horizontal coordinate of principal point on intrinsic parameters to
     * be used on estimated camera.
     *
     * @param horizontalPrincipalPoint horizontal coordinate of principal point
     *                                 on intrinsic parameters to be used on estimated camera.
     * @throws LockedException if estimator is locked.
     */
    public void setHorizontalPrincipalPoint(final double horizontalPrincipalPoint) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.horizontalPrincipalPoint = horizontalPrincipalPoint;
    }

    /**
     * Returns vertical coordinate of principal point on intrinsic parameters
     * to be used on estimated camera.
     *
     * @return vertical coordinate of principal point on intrinsic parameters to
     * be used on estimated camera.
     */
    public double getVerticalPrincipalPoint() {
        return verticalPrincipalPoint;
    }

    /**
     * Sets vertical coordinate of principal point on intrinsic parameters
     * to be used on estimated camera.
     *
     * @param verticalPrincipalPoint vertical coordinate of principal point on
     *                               intrinsic parameters to be used on estimated camera.
     * @throws LockedException if estimator is locked.
     */
    public void setVerticalPrincipalPoint(final double verticalPrincipalPoint) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.verticalPrincipalPoint = verticalPrincipalPoint;
    }

    /**
     * Indicates if this estimator is ready to start the estimation.
     *
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return areListsAvailable() && areValidLists(points3D, points2D);
    }

    /**
     * Returns type of pinhole camera estimator.
     *
     * @return type of pinhole camera estimator.
     */
    @Override
    public PinholeCameraEstimatorType getType() {
        return PinholeCameraEstimatorType.UPNP_PINHOLE_CAMERA_ESTIMATOR;
    }

    /**
     * Estimates a pinhole camera.
     *
     * @return estimated pinhole camera.
     * @throws LockedException                 if estimator is locked.
     * @throws NotReadyException               if input has not yet been provided.
     * @throws PinholeCameraEstimatorException if an error occurs during
     *                                         estimation, usually because input data is not valid.
     */
    @Override
    public PinholeCamera estimate() throws LockedException, NotReadyException, PinholeCameraEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        final Solution bestSolution;
        try {
            locked = true;
            skewnessRatio = 0.0;
            try {
                if (listener != null) {
                    listener.onEstimateStart(this);
                }

                computeWorldControlPointsAndPointConfiguration();
                computeBarycentricCoordinates();
            } catch (final AlgebraException e) {
                throw new PinholeCameraEstimatorException(e);
            }

            // With non-zero skewness s, the camera constraint is x + (s/f)*y + (u0 - u)*z/f = 0, where the
            // coefficient of y depends on the unknown focal length f. Hence f is estimated iteratively: the
            // first pass assumes s/f = 0 and each following pass uses the s/f ratio obtained on the previous one.
            // Iterations might not converge (e.g. for noisy minimal samples), so the best of all passes is kept.
            final var maxIterations = skewness == 0.0 ? 1 : MAX_SKEWNESS_ITERATIONS;
            Solution solution = null;
            for (var iteration = 0; iteration < maxIterations; iteration++) {
                Solution passSolution;
                try {
                    buildM();
                    solveNullspace();
                    passSolution = solveCurrentPass();
                } catch (final AlgebraException e) {
                    if (solution != null) {
                        break;
                    }
                    throw new PinholeCameraEstimatorException(e);
                }

                if (passSolution == null) {
                    break;
                }
                solution = pickBestOf(solution, passSolution);

                if (iteration + 1 >= maxIterations) {
                    break;
                }

                try {
                    final var ratio = skewness
                            / passSolution.camera.getIntrinsicParameters().getHorizontalFocalLength();
                    if (!Double.isFinite(ratio) || Math.abs(ratio) > MAX_SKEWNESS_RATIO
                            || Math.abs(ratio - skewnessRatio) <= SKEWNESS_RATIO_CONVERGENCE * Math.abs(ratio)) {
                        break;
                    }
                    skewnessRatio = ratio;
                } catch (final NotAvailableException e) {
                    break;
                }
            }

            if (listener != null) {
                listener.onEstimateEnd(this);
            }

            bestSolution = solution;
            if (bestSolution == null) {
                throw new PinholeCameraEstimatorException();
            }
        } finally {
            locked = false;
        }

        return attemptRefine(bestSolution.camera);
    }

    /**
     * Generates all possible solutions from the current nullspace and picks the best one.
     *
     * @return best solution or null if none is found.
     */
    private Solution solveCurrentPass() {
        solutions = new ArrayList<>();

        // general case
        try {
            generalSolution1();
        } catch (final AlgebraException ignore) {
            // if it fails, solution is not added
        }
        if (nullspaceDimension2Allowed) {
            try {
                generalSolution2();
            } catch (final AlgebraException ignore) {
                // if it fails, solution is not added
            }
        }

        return pickBest();
    }

    /**
     * Picks the best solution of two different passes.
     *
     * @param previous best solution of previous passes or null if there is none yet.
     * @param current  best solution of current pass.
     * @return best solution of both. If both are equally good, the previous one is returned.
     */
    private Solution pickBestOf(final Solution previous, final Solution current) {
        if (previous == null) {
            return current;
        }

        solutions = new ArrayList<>();
        solutions.add(previous);
        solutions.add(current);
        return pickBest();
    }

    /**
     * Picks the best of the available solutions.
     *
     * @return best solution or null if there are none.
     */
    private Solution pickBest() {
        return isPlanar ? pickBestPlanarSolution() : pickBestSolution();
    }

    /**
     * Tests solution 2 for general point configuration.
     * Because solution is up to scale, 4 different solutions for different
     * beta1 and beta2 signs are tried.
     *
     * @throws AlgebraException if a numerical degeneracy occurs.
     */
    private void generalSolution2() throws AlgebraException {
        if (isPlanar) {
            return;
        }

        final var va = nullspace.get(0);
        final var vb = nullspace.get(1);

        final var controlCameraPointsA = controlPointsFromV(va);
        final var controlCameraPointsB = controlPointsFromV(vb);

        final var c = constraintMatrixSolution2(controlCameraPointsA, controlCameraPointsB);
        final var rhos = rhos(controlWorldPoints);

        final var a = Utils.solve(c, rhos);

        // a contains alpha1, alpha2, alpha3, alpha4, alpha5 and alpha6
        // where:
        // alpha1 = a[0] = beta1^2 --> beta11
        // alpha2 = a[1] = beta1*beta2 --> beta12
        // alpha3 = a[2] = beta2^2 --> beta22
        // alpha4 = a[3] = beta1^2*f^2 --> betaff11
        // alpha5 = a[4] = beta1*beta2*f^2 --> betaff12
        // alpha6 = a[5] = beta2^2*f^2 --> betaff22

        // add solutions for the following triplets:
        // [beta11, beta12, betaff11]
        // [beta11, beta12, betaff12]
        // [beta11, beta12, betaff22]
        // [beta11, beta22, betaff11]
        // the solution with the smallest re-projection error will be picked
        double beta1;
        double beta2;
        double focalLength;
        double initialBeta1;
        double initialBeta2;

        // 1st triplet: [beta11, beta12, betaff11] = [alpha1, alpha2, alpha4]
        // ------------------------------------------------------------------
        initialBeta1 = beta1 = Math.sqrt(Math.abs(a[0]));
        initialBeta2 = beta2 = a[1] / beta1;
        focalLength = Math.sqrt(Math.abs(a[3] / a[0]));

        final var tmp1 = ArrayUtils.multiplyByScalarAndReturnNew(va, beta1);
        final var tmp2 = ArrayUtils.multiplyByScalarAndReturnNew(vb, beta2);
        final var finalV = ArrayUtils.sumAndReturnNew(tmp1, tmp2);
        denormalizeV(finalV, focalLength);

        var controlCameraPoints = controlPointsFromV(finalV);

        Solution solution;
        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        // 2nd triplet: [beta11, beta12, betaff12] = [alpha1, alpha2, alpha5]
        // ------------------------------------------------------------------
        initialBeta1 = beta1 = Math.sqrt(Math.abs(a[0]));
        initialBeta2 = beta2 = a[1] / beta1;
        focalLength = Math.sqrt(Math.abs(a[4] / a[1]));

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            //if it fails, solution is not added
        }

        // 3rd triplet: [beta11, beta12, betaff22] = [alpha1, alpha2, alpha6]
        // ------------------------------------------------------------------
        initialBeta1 = beta1 = Math.sqrt(Math.abs(a[0]));
        initialBeta2 = beta2 = a[1] / beta1;
        focalLength = Math.sqrt(Math.abs(a[5] / a[2]));

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        // 4th triplet: [beta11, beta22, betaff11] = [alpha1, alpha3, alpha4]
        // ------------------------------------------------------------------
        initialBeta1 = beta1 = Math.sqrt(Math.abs(a[0]));
        initialBeta2 = beta2 = Math.sqrt(Math.abs(a[2]));
        focalLength = Math.sqrt(Math.abs(a[3] / a[0]));

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = initialBeta1;
        beta2 = -initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        beta1 = -initialBeta1;
        beta2 = initialBeta2;

        ArrayUtils.multiplyByScalar(va, beta1, tmp1);
        ArrayUtils.multiplyByScalar(vb, beta2, tmp2);
        ArrayUtils.sum(tmp1, tmp2, finalV);
        denormalizeV(finalV, focalLength);

        controlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }
    }

    /**
     * Fills constraint matrix to solve betas and focal length using control
     * points (with normalized z coordinates by an unknown focal length) from
     * last 2 columns of v (the null-space).
     * The solution obtained with this constraint matrix and rhos will be
     * control points in camera coordinates and estimated focal length.
     *
     * @param controlCameraPointsA control points of last column of v.
     * @param controlCameraPointsB control points of second last column of v.
     * @return constraint matrix to solve a linear system of equations.
     * @throws AlgebraException never happens.
     */
    private static Matrix constraintMatrixSolution2(
            final List<Point3D> controlCameraPointsA, final List<Point3D> controlCameraPointsB)
            throws AlgebraException {

        final var numControl = controlCameraPointsA.size();
        final var numEquations = numEquations(numControl);

        final var c = new Matrix(numEquations, 6);
        var row = 0;
        for (var i = 0; i < numControl; i++) {
            final var vai = controlCameraPointsA.get(i);
            final var vbi = controlCameraPointsB.get(i);

            for (var j = i + 1; j < numControl; j++) {
                final var vaj = controlCameraPointsA.get(j);
                final var vbj = controlCameraPointsB.get(j);

                fillRowConstraintMatrixSolution2(row, c, vai, vaj, vbi, vbj);
                row++;
            }
        }

        return c;
    }

    /**
     * Fills a row of constraint matrix for solution2.
     * Solution 2 takes into account the last 2 columns of v as its null-space:
     * va = [vax, vay, vaz/f] and vb = [vbx, vby, vbz/f].
     * Constraint:
     * ||beta*vi - beta*vj||^2 = ||ci - cj||^2, i,j 1...4
     * we need to find beta to scale control camera points, but since we are
     * using 2 columns of the null-space v, then v is a linear combination
     * v = beta1*vA + beta2*vB and the previous constraint becomes:
     * ||(beta1*vAi + beta2*vBi) - (beta1*vAj + beta2*vBj)||^2 = ||ci - cj||^2, i,j 1...4
     * This results in a linear system of 6 equations (when we have 4 control
     * points) and 6 unknowns
     * The previous constraint can be expanded as follows:
     * ((beta1*vAi + beta2*vBi) - (beta1*vAj + beta2*vBj))^2 = (ci - cj)^2, i,j 1...4
     * ((beta1*vAix + beta2*vBix) - (beta1*vAjx + beta2*vBjx))^2 + ((beta1*vAiy + beta2*vBiy) - (beta1*vAjy +
     *     beta2*vBjy))^2 + ((beta1*vAiz + beta2*vBiz)*f - (beta1*vAjz + beta2*vBjz)*f)^2 = (cix - cjx)^2 +
     *         (ciy - cjy)^2 + (ciz - cjz)^2,     i,j 1...4
     * (beta1*(vAix - vAjx) + beta2*(vBix - vBjx))^2 + (beta1*(vAiy - vAjy) + beta2*(vBiy - vBjy))^2 +
     *     (beta1*(vAiz - vAjz)*f + beta2*(vBiz - vBjz)*f)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
     *         (ciz - cjz)^2,     i,j 1...4
     * beta1^2*(vAix - vAjx)^2 + beta1*beta2*2*(vAix - vAjx)*(vBix - vBjx) + beta2^2*(vBix - vBjx)^2 +
     *     beta1^2*(vAiy - vAjy)^2 + beta1*beta2*2*(vAiy - vAjy)*(vBiy - vBjy) + beta2^2*(vBiy - vBjy)^2 +
     *         beta1^2*f^2*(vAiz - vAjz)^2 + beta1*beta2*f^2*2*(vAiz - vAjz)*(vBiz - vBjz) +
     *             beta2^2*f^2*(vBiz - vBjz)^2 = ((cix - cjx)^2 + (ciy - cjy)^2 + (ciz - cjz)^2),  i,j 1...4
     * <p>
     * Since beta1, beta2 and f are the unknowns, we can reorganize equation as:
     * beta1^2*((vAix - vAjx)^2 + (vAiy - vAjy)^2) +
     * beta1*beta2*2*((vAix - vAjx)*(vBix - vBjx) + (vAiy - vAjy)*(vBiy - vBjy)) +
     * beta2^2*((vBix - vBjx)^2 + (vBiy - vBjy)^2)+
     * beta1^2*f^2*(vAiz - vAjz)^2 +
     * beta1*beta2*f^2*2*(vAiz - vAjz)*(vBiz - vBjz) +
     * beta2^2*f^2*(vBiz - vBjz)^2 =
     * ((cix - cjx)^2 + (ciy - cjy)^2 + (ciz - cjz)^2),  i,j 1...4
     * <p>
     * The system is linearized assuming:
     * alpha1 = beta1^2
     * alpha2 = beta1*beta2
     * alpha3 = beta2^2
     * alpha4 = beta1^2*f^2
     * alpha5 = beta1*beta2*f^2
     * alpha6 = beta2^2*f^2
     * <p>
     * alpha1*((vAix - vAjx)^2 + (vAiy - vAjy)^2) +
     * alpha2*2*((vAix - vAjx)*(vBix - vBjx) + (vAiy - vAjy)*(vBiy - vBjy)) +
     * alpha3*((vBix - vBjx)^2 + (vBiy - vBjy)^2)+
     * alpha4*(vAiz - vAjz)^2 +
     * alpha5*2*(vAiz - vAjz)*(vBiz - vBjz) +
     * alpha6*(vBiz - vBjz)^2 =
     * ((cix - cjx)^2 + (ciy - cjy)^2 + (ciz - cjz)^2),  i,j 1...4
     *
     * @param row row to be filled.
     * @param c   matrix to be filled.
     * @param vai i-th control point in camera coordinates of last column of v
     *            (i.e. the nullspace) where z coordinate is normalized by some unknown
     *            focal length.
     * @param vaj j-th control point in camera coordinates of last column of v
     *            (i.e. the nullspace) where z coordinate is normalized by some unknown
     *            focal length.
     * @param vbi i-th control point in camera coordinates of second last column
     *            of v (i.e. the nullspace) where z coordinate is normalized by some
     *            unknown focal length.
     * @param vbj j-th control point in camera coordinates of second last column
     *            of v (i.e. the nullspace) where z coordinate is normalized by some
     *            unknown focal length.
     */
    private static void fillRowConstraintMatrixSolution2(
            final int row, final Matrix c, final Point3D vai, final Point3D vaj, final Point3D vbi, final Point3D vbj) {

        final var vaix = vai.getInhomX();
        final var vaiy = vai.getInhomY();
        final var vaiz = vai.getInhomZ();

        final var vajx = vaj.getInhomX();
        final var vajy = vaj.getInhomY();
        final var vajz = vaj.getInhomZ();

        final var vbix = vbi.getInhomX();
        final var vbiy = vbi.getInhomY();
        final var vbiz = vbi.getInhomZ();

        final var vbjx = vbj.getInhomX();
        final var vbjy = vbj.getInhomY();
        final var vbjz = vbj.getInhomZ();

        // 1st column
        c.setElementAt(row, 0, Math.pow(vaix - vajx, 2.0) + Math.pow(vaiy - vajy, 2.0));

        // 2nd column
        c.setElementAt(row, 1, 2.0 * ((vaix - vajx) * (vbix - vbjx) + (vaiy - vajy) * (vbiy - vbjy)));

        // 3rd column
        c.setElementAt(row, 2, Math.pow(vbix - vbjx, 2.0) + Math.pow(vbiy - vbjy, 2.0));

        // 4th column
        c.setElementAt(row, 3, Math.pow(vaiz - vajz, 2.0));

        // 5th column
        c.setElementAt(row, 4, 2.0 * (vaiz - vajz) * (vbiz - vbjz));

        // 6th column
        c.setElementAt(row, 5, Math.pow(vbiz - vbjz, 2.0));
    }

    /**
     * Tests solution 1 for general point configuration.
     * Because solution is up to scale. Two possible solutions must be evaluated
     * (positive or negative scale). The one with the smallest re-projection
     * error will be picked.
     *
     * @throws AlgebraException if a numerical degeneracy occurs.
     */
    private void generalSolution1() throws AlgebraException {
        // pick last column of null-space, contains control points in camera
        // coordinates up to scale (including sign change)
        final var v = nullspace.get(0);

        // The following constraint is imposed on the null-space of v = [vx, vy, vz/f].
        // Constraint:
        // ||beta*vi - beta*vj||^2 = ||ci - cj||^2, i,j 1...4
        // This results in a linear system of 6 equations (when we have 4 control points)
        // The previous constraint can be expanded as follows:
        // (beta*vi - beta*vj)^2 = (ci - cj)^2
        // (beta*vix - beta*vjx)^2 + (beta*viy - beta*vjy)^2 + (beta*viz*f - beta*vjz*f)^2 = (cix - cjx)^2 +
        //     (ciy - cjy)^2 + (ciz - cjz)^2,     i,j 1...4
        // beta^2*(vix - vjx)^2 + beta^2*(viy - vjy)^2 + beta^2*f^2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
        //     (ciz - cjz)^2,      i,j 1...4
        // beta^2*((vix - vjx)^2 + (viy - vjy)^2) + beta^2*f^2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
        //     (ciz - cjz)^2,       i,j 1...4

        // The system is linearized assuming
        // alpha1 = beta^2
        // alpha2 = beta^2*f^2

        // alpha1*((vix - vjx)^2 + (viy - vjy)^2) + alpha2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
        //     (ciz - cjz)^2,       i,j 1...4

        final var controlCameraPoints = controlPointsFromV(v);

        final var c = constraintMatrixSolution1(controlCameraPoints);
        final var rhos = rhos(controlWorldPoints);

        final var a = Utils.solve(c, rhos);

        // a contains alpha1 and alpha2

        // sign can change
        final var beta = Math.sqrt(Math.abs(a[0]));
        // always positive
        final var focalLength = Math.sqrt(Math.abs(a[1] / a[0]));

        // apply beta scale and denormalize using estimated focal length
        final var finalV = ArrayUtils.multiplyByScalarAndReturnNew(v, beta);
        denormalizeV(finalV, focalLength);

        var finalControlCameraPoints = controlPointsFromV(finalV);

        Solution solution;
        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(finalControlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }

        // add solution with opposite beta sign
        ArrayUtils.multiplyByScalar(v, -beta, finalV);
        denormalizeV(finalV, focalLength);

        finalControlCameraPoints = controlPointsFromV(finalV);

        try {
            solution = computePossibleSolutionWithPoseAndReprojectionError(finalControlCameraPoints, focalLength);
            solutions.add(solution);
        } catch (final GeometryException ignore) {
            // if it fails, solution is not added
        }
    }

    /**
     * Denormalizes v array containing the null-space of M, which contains the
     * control points in camera coordinates in consecutive order but having z
     * coordinates normalized by focal length.
     * After execution of this method, z coordinates will be denormalized.
     *
     * @param v           array containing the null-space of M with normalized z
     *                    coordinates.
     * @param focalLength focal length to use for de-normalization.
     */
    private static void denormalizeV(final double[] v, final double focalLength) {
        for (int i = 0, j = 1; i < v.length; i++, j++) {
            if (j % Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH == 0) {
                v[i] *= focalLength;
            }
        }
    }

    /**
     * Fills constraint matrix to solve beta and focal length using control
     * points (with normalized z coordinates by an unknown focal length) from
     * the last column of v (the null-space).
     * The solution obtained with this constraint matrix and rhos will be
     * control points in camera coordinates and estimated focal length.
     *
     * @param controlCameraPoints control points of last column of v.
     * @return constraint matrix to solve a linear system of equations.
     * @throws AlgebraException never happens.
     */
    private static Matrix constraintMatrixSolution1(final List<Point3D> controlCameraPoints) throws AlgebraException {

        final var numControl = controlCameraPoints.size();
        final var numEquations = numEquations(numControl);

        final var c = new Matrix(numEquations, 2);
        var row = 0;
        for (var i = 0; i < numControl; i++) {
            final var vi = controlCameraPoints.get(i);

            for (var j = i + 1; j < numControl; j++) {
                final var vj = controlCameraPoints.get(j);

                fillRowConstraintMatrixSolution1(row, c, vi, vj);
                row++;
            }
        }

        return c;
    }

    /**
     * Fills a row of constraint matrix for solution 1.
     * The following constraint is imposed on the null-space of
     * v = [vx, vy, vz/f].
     * Constraint:
     * ||beta*vi - beta*vj||^2 = ||ci - cj||^2, i,j 1...4
     * This results in a linear system of 6 equations (when we have 4 control
     * points) and 2 unknowns.
     * The previous constraint can be expanded as follows:
     * (beta*vi - beta*vj)^2 = (ci - cj)^2
     * (beta*vix - beta*vjx)^2 + (beta*viy - beta*vjy)^2 + (beta*viz*f - beta*vjz*f)^2 = (cix - cjx)^2 +
     *     (ciy - cjy)^2 + (ciz - cjz)^2,     i,j 1...4
     * beta^2*(vix - vjx)^2 + beta^2*(viy - vjy)^2 + beta^2*f^2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
     *     (ciz - cjz)^2,      i,j 1...4
     * beta^2*((vix - vjx)^2 + (viy - vjy)^2) + beta^2*f^2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
     *     (ciz - cjz)^2,       i,j 1...4
     * <p>
     * The system is linearized assuming
     * alpha1 = beta^2
     * alpha2 = beta^2/f^2
     * <p>
     * alpha1*((vix - vjx)^2 + (viy - vjy)^2) + alpha2*(viz - vjz)^2 = (cix - cjx)^2 + (ciy - cjy)^2 +
     *     (ciz - cjz)^2,       i,j 1...4
     *
     * @param row row to be filled.
     * @param c   matrix to be filled.
     * @param vi  i-th control point in camera coordinates of last column of v
     *            (i.e. the null-space of m) where z coordinate is normalized by some
     *            unknown focal length.
     * @param vj  j-th control point in camera coordinates of last column of v
     *            (i.e. the nullspace of m) where z coordinate is normalized by some
     *            unknown focal length.
     */
    private static void fillRowConstraintMatrixSolution1(
            final int row, final Matrix c, final Point3D vi, final Point3D vj) {
        final var vix = vi.getInhomX();
        final var viy = vi.getInhomY();
        // normalized by unknown focal length
        final var viz = vi.getInhomZ();

        final var vjx = vj.getInhomX();
        final var vjy = vj.getInhomY();
        // normalized by unknown focal length
        final var vjz = vj.getInhomZ();

        // 1st column
        c.setElementAt(row, 0, Math.pow(vix - vjx, 2.0) + Math.pow(viy - vjy, 2.0));

        // 2nd column
        c.setElementAt(row, 1, Math.pow(viz - vjz, 2.0));
    }

    /**
     * Computes a possible solution with camera, transformation, re-projection
     * error and control points in camera coordinates.
     *
     * @param controlCameraPoints control points in camera coordinates.
     * @param focalLength         estimated focal length.
     * @return a possible solution.
     * @throws LockedException           never happens.
     * @throws NotReadyException         never happens.
     * @throws CoincidentPointsException if a point degeneracy has occurred.
     */
    private Solution computePossibleSolutionWithPoseAndReprojectionError(
            final List<Point3D> controlCameraPoints, final double focalLength) throws LockedException,
            NotReadyException, CoincidentPointsException {

        final var worldToCameraTransformation = worldToCameraTransformationMetric(controlCameraPoints);

        final var rotation = worldToCameraTransformation.getRotation();
        final var t = worldToCameraTransformation.getTranslation();
        final var scale = worldToCameraTransformation.getScale();

        // Camera center is C = -1/s*R'*t
        final var center = new InhomogeneousPoint3D(-t[0] / scale, -t[1] / scale, -t[2] / scale);
        final var invRotation = rotation.inverseRotationAndReturnNew();
        invRotation.rotate(center, center);

        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, horizontalPrincipalPoint,
                verticalPrincipalPoint, skewness);

        final var camera = new PinholeCamera(intrinsic, rotation, center);

        final var solution = new Solution();
        solution.camera = camera;

        // compute projection error
        solution.reprojectionError = reprojectionError(camera);

        return solution;
    }

    /**
     * In order to find control points in camera coordinates, an homogeneous
     * linear system of equations must be solved having the form M*x = 0, where
     * x contains the coordinates of all control points in the form [x1, y1,
     * z1/f, x2, y2, z2/f, ... ] where f is an unknown focal length normalizing
     * z terms.
     * For general configuration there are 4 control points, hence x has length
     * 12 (3 coordinates * 4 control points).
     * For a planar configuration there are 3 control points, hence x has length
     * 9 (3 coordinates * 3 control points).
     * This method builds M matrix required to solve such linear system of
     * equations, where M has size 2*n x 12 (general configuration) or 2*n x 9
     * (planar configuration), where n is the number of provided 2D observed
     * points.
     *
     * @throws AlgebraException if numerical instabilities occur.
     */
    private void buildM() throws AlgebraException {
        final var n = points2D.size();
        final var numControlPoints = alphas.getColumns();

        m = new Matrix(2 * n, 3 * numControlPoints);

        for (var i = 0; i < n; i++) {
            final var p = points2D.get(i);
            final var pX = p.getInhomX();
            final var pY = p.getInhomY();

            final var row = i * 2;

            for (var j = 0; j < numControlPoints; j++) {
                final var col = j * 3;

                final var alpha = alphas.getElementAt(i, j);

                m.setElementAt(row, col, alpha);
                m.setElementAt(row, col + 1, alpha * skewnessRatio);
                m.setElementAt(row, col + 2, alpha * (horizontalPrincipalPoint - pX));

                m.setElementAt(row + 1, col, 0.0);
                m.setElementAt(row + 1, col + 1, alpha);
                m.setElementAt(row + 1, col + 2, alpha * (verticalPrincipalPoint - pY));
            }
        }
    }

}
