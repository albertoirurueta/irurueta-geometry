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
package com.irurueta.geometry.refiners;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.GradientEstimator;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.robust.InliersData;

import java.util.BitSet;
import java.util.List;

/**
 * Refines a 3D rotation (about the origin) by taking into account an initial estimation, inlier point matches and
 * their residuals.
 * This class finds the rotation (parameterized as a quaternion) that minimizes the error of inliers in LMSE terms.
 * Note that, for point correspondences, the closed form solution of the rotation estimator is already the least
 * squares optimum. This refiner exists for API symmetry with the rest of transformations and to provide the covariance
 * of the estimated quaternion.
 * Typically, a refiner is used by a robust estimator, however it can also be useful in some other situations.
 * The initial estimation is never modified: its quaternion is copied before being normalized.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a
 * single thread for performance reasons.
 */
@SuppressWarnings("DuplicatedCode")
public class PointCorrespondenceRotation3DRefiner extends
        PairMatchesAndInliersDataRefiner<Rotation3D, Point3D, Point3D> {

    /**
     * Number of coordinates (x, y and z) of the signed differences fitted for each inlier.
     */
    private static final int COMPONENTS = 3;

    /**
     * Tolerance used by the Levenberg-Marquardt fitter to stop iterating.
     */
    private static final double FITTER_TOLERANCE = 1e-6;

    /**
     * Point to be reused when computing residuals.
     */
    private final Point3D residualTestPoint = Point3D.create(CoordinatesType.HOMOGENEOUS_COORDINATES);

    /**
     * Standard deviation used for Levenberg-Marquardt fitting during refinement.
     * Returned value gives an indication of how much variance each residual has.
     * Typically, this value is related to the threshold used on each robust estimation, since residuals of found
     * inliers are within the range of such threshold.
     */
    private double refinementStandardDeviation;

    /**
     * Constructor.
     */
    public PointCorrespondenceRotation3DRefiner() {
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after refinement, false
     *                                    otherwise.
     * @param inliers                     set indicating which of the provided matches are inliers.
     * @param residuals                   residuals for matched samples.
     * @param numInliers                  number of inliers on initial estimation.
     * @param samples1                    1st set of paired samples.
     * @param samples2                    2nd set of paired samples.
     * @param refinementStandardDeviation standard deviation used for Levenberg-Marquardt fitting.
     */
    public PointCorrespondenceRotation3DRefiner(
            final Rotation3D initialEstimation, final boolean keepCovariance, final BitSet inliers,
            final double[] residuals, final int numInliers, final List<Point3D> samples1, final List<Point3D> samples2,
            final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliers, residuals, numInliers, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after refinement, false
     *                                    otherwise.
     * @param inliersData                 inlier data, typically obtained from a robust estimator.
     * @param samples1                    1st set of paired samples.
     * @param samples2                    2nd set of paired samples.
     * @param refinementStandardDeviation standard deviation used for Levenberg-Marquardt fitting.
     */
    public PointCorrespondenceRotation3DRefiner(
            final Rotation3D initialEstimation, final boolean keepCovariance, final InliersData inliersData,
            final List<Point3D> samples1, final List<Point3D> samples2, final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliersData, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Gets standard deviation used for Levenberg-Marquardt fitting during refinement.
     * Returned value gives an indication of how much variance each residual has.
     *
     * @return standard deviation used for refinement.
     */
    public double getRefinementStandardDeviation() {
        return refinementStandardDeviation;
    }

    /**
     * Sets standard deviation used for Levenberg-Marquardt fitting during refinement.
     *
     * @param refinementStandardDeviation standard deviation used for refinement.
     * @throws LockedException if refiner is locked.
     */
    public void setRefinementStandardDeviation(final double refinementStandardDeviation) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Refines provided initial estimation.
     *
     * @return refined estimation, expressed as a quaternion.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable to converge to a result).
     */
    @Override
    public Rotation3D refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new Quaternion();
        refine(result);
        return result;
    }

    /**
     * Refines provided initial estimation.
     * This method always sets a value into provided result instance regardless of the fact that error has actually
     * improved in LMSE terms or not. The initial estimation is never modified.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if result improves (error decreases) in LMSE terms respect to initial estimation, false if no
     * improvement has been achieved.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable to converge to a result). Unchecked
     *                           numerical failures are also reported this way, so they never escape this method.
     */
    @Override
    public boolean refine(final Rotation3D result) throws NotReadyException, LockedException, RefinerException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;

        try {
            if (listener != null) {
                listener.onRefineStart(this, initialEstimation);
            }

            final var initialTotalResidual = totalResidual(initialEstimation);

            // always work on a copy so that the caller's rotation is never modified
            final var initialQuaternion = new Quaternion();
            initialEstimation.toQuaternion(initialQuaternion);
            initialQuaternion.normalize();

            final var initParams = new double[]{initialQuaternion.getA(), initialQuaternion.getB(),
                    initialQuaternion.getC(), initialQuaternion.getD()};

            // fitted outputs are the signed coordinate differences between each rotated input point and its
            // matched output point, whose ideal value is zero
            // an additional output (component == COMPONENTS) constrains the quaternion norm to one, since the
            // rotation is invariant to the quaternion scale, which would otherwise make the normal equations of the
            // Levenberg-Marquardt fitter singular (zero gradient along the radial direction)
            final var nOutputs = COMPONENTS * numInliers + 1;
            final var y = new double[nOutputs];
            // input values contain the input and output point plus the component (0 = x, 1 = y, 2 = z)
            final var nDims = 7;
            final var x = new Matrix(nOutputs, nDims);
            final var nSamples = inliers.length();
            var pos = 0;
            for (var i = 0; i < nSamples; i++) {
                if (inliers.get(i)) {
                    final var inputPoint = samples1.get(i);
                    final var outputPoint = samples2.get(i);
                    inputPoint.normalize();
                    outputPoint.normalize();
                    for (var component = 0; component < COMPONENTS; component++) {
                        final var row = COMPONENTS * pos + component;
                        x.setElementAt(row, 0, inputPoint.getInhomX());
                        x.setElementAt(row, 1, inputPoint.getInhomY());
                        x.setElementAt(row, 2, inputPoint.getInhomZ());
                        x.setElementAt(row, 3, outputPoint.getInhomX());
                        x.setElementAt(row, 4, outputPoint.getInhomY());
                        x.setElementAt(row, 5, outputPoint.getInhomZ());
                        x.setElementAt(row, 6, component);
                    }
                    pos++;
                }
            }
            // last row corresponds to the quaternion norm constraint, whose ideal value is zero
            x.setElementAt(nOutputs - 1, nDims - 1, COMPONENTS);

            final var evaluator = new LevenbergMarquardtMultiDimensionFunctionEvaluator() {

                private final Point3D inputPoint = Point3D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);

                private final Point3D rotatedPoint = Point3D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);

                private final Quaternion quaternion = new Quaternion();

                private final double[] target = new double[COMPONENTS];

                private int component;

                private final GradientEstimator gradientEstimator = new GradientEstimator(
                        this::signedDifference);

                @Override
                public int getNumberOfDimensions() {
                    return nDims;
                }

                @Override
                public double[] createInitialParametersArray() {
                    return initParams;
                }

                @Override
                public double evaluate(final int i, final double[] point, final double[] params,
                                       final double[] derivatives) throws EvaluationException {
                    inputPoint.setInhomogeneousCoordinates(point[0], point[1], point[2]);
                    target[0] = point[3];
                    target[1] = point[4];
                    target[2] = point[5];
                    component = (int) point[6];

                    final var value = signedDifference(params);
                    gradientEstimator.gradient(params, derivatives);
                    return value;
                }

                private double signedDifference(final double[] params) {
                    // the quaternion is normalized so that any parameters represent a valid rotation
                    final var norm = Math.sqrt(params[0] * params[0] + params[1] * params[1]
                            + params[2] * params[2] + params[3] * params[3]);
                    if (component == COMPONENTS) {
                        // unit norm constraint
                        return norm - 1.0;
                    }
                    quaternion.setA(params[0] / norm);
                    quaternion.setB(params[1] / norm);
                    quaternion.setC(params[2] / norm);
                    quaternion.setD(params[3] / norm);
                    quaternion.rotate(inputPoint, rotatedPoint);

                    final var rotated = switch (component) {
                        case 0 -> rotatedPoint.getInhomX();
                        case 1 -> rotatedPoint.getInhomY();
                        default -> rotatedPoint.getInhomZ();
                    };
                    return rotated - target[component];
                }
            };

            final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                    getRefinementStandardDeviation());
            fitter.setTol(FITTER_TOLERANCE);
            fitter.fit();

            final var params = fitter.getA();
            final var refined = new Quaternion(params[0], params[1], params[2], params[3]);
            refined.normalize();
            result.fromRotation(refined);

            if (keepCovariance) {
                covariance = fitter.getCovar();
            }

            final var finalTotalResidual = totalResidual(result);
            final var errorDecreased = finalTotalResidual < initialTotalResidual;

            if (listener != null) {
                listener.onRefineEnd(this, initialEstimation, result, errorDecreased);
            }

            return errorDecreased;
        } catch (final WrongSizeException | FittingException | com.irurueta.numerical.NotReadyException
                       | RuntimeException e) {
            throw new RefinerException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Computes total residual among all provided inlier samples.
     *
     * @param rotation a rotation.
     * @return total residual.
     */
    private double totalResidual(final Rotation3D rotation) {
        var result = 0.0;

        final var nSamples = inliers.length();
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                final var inputPoint = samples1.get(i);
                final var outputPoint = samples2.get(i);
                inputPoint.normalize();
                outputPoint.normalize();
                rotation.rotate(inputPoint, residualTestPoint);
                result += residualTestPoint.distanceTo(outputPoint);
            }
        }

        return result;
    }
}
