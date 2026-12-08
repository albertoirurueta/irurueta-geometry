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
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.robust.InliersData;

import java.util.BitSet;
import java.util.List;

/**
 * Refines a 2D rotation (about the origin) by taking into account an initial estimation, inlier point matches and
 * their residuals.
 * This class finds the rotation angle that minimizes the error of inliers in LMSE terms.
 * Note that, for point correspondences, the closed form solution of the rotation estimator is already the least
 * squares optimum. This refiner exists for API symmetry with the rest of transformations and to provide the covariance
 * of the estimated angle.
 * Typically, a refiner is used by a robust estimator, however it can also be useful in some other situations.
 * The initial estimation is never modified.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a
 * single thread for performance reasons.
 */
@SuppressWarnings("DuplicatedCode")
public class PointCorrespondenceRotation2DRefiner extends
        PairMatchesAndInliersDataRefiner<Rotation2D, Point2D, Point2D> {

    /**
     * Number of coordinates (x and y) of the signed differences fitted for each inlier.
     */
    private static final int COMPONENTS = 2;

    /**
     * Tolerance used by the Levenberg-Marquardt fitter to stop iterating.
     */
    private static final double FITTER_TOLERANCE = 1e-6;

    /**
     * Point to be reused when computing residuals.
     */
    private final Point2D residualTestPoint = Point2D.create(CoordinatesType.HOMOGENEOUS_COORDINATES);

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
    public PointCorrespondenceRotation2DRefiner() {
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
    public PointCorrespondenceRotation2DRefiner(
            final Rotation2D initialEstimation, final boolean keepCovariance, final BitSet inliers,
            final double[] residuals, final int numInliers, final List<Point2D> samples1, final List<Point2D> samples2,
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
    public PointCorrespondenceRotation2DRefiner(
            final Rotation2D initialEstimation, final boolean keepCovariance, final InliersData inliersData,
            final List<Point2D> samples1, final List<Point2D> samples2, final double refinementStandardDeviation) {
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
     * @return refined estimation.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable to converge to a result).
     */
    @Override
    public Rotation2D refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new Rotation2D();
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
    public boolean refine(final Rotation2D result) throws NotReadyException, LockedException, RefinerException {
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

            // single parameter: rotation angle
            final var initParams = new double[]{initialEstimation.getTheta()};

            // fitted outputs are the signed coordinate differences between each rotated input point and its
            // matched output point, whose ideal value is zero
            final var nOutputs = COMPONENTS * numInliers;
            final var y = new double[nOutputs];
            // input values contain the input and output point plus the component (0 = x, 1 = y) of each output
            final var nDims = 5;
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
                        x.setElementAt(row, 2, outputPoint.getInhomX());
                        x.setElementAt(row, 3, outputPoint.getInhomY());
                        x.setElementAt(row, 4, component);
                    }
                    pos++;
                }
            }

            final var evaluator = new LevenbergMarquardtMultiDimensionFunctionEvaluator() {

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
                                       final double[] derivatives) {
                    final var px = point[0];
                    final var py = point[1];
                    final var sin = Math.sin(params[0]);
                    final var cos = Math.cos(params[0]);

                    if (point[4] == 0.0) {
                        derivatives[0] = -sin * px - cos * py;
                        return cos * px - sin * py - point[2];
                    } else {
                        derivatives[0] = cos * px - sin * py;
                        return sin * px + cos * py - point[3];
                    }
                }
            };

            final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                    getRefinementStandardDeviation());
            fitter.setTol(FITTER_TOLERANCE);
            fitter.fit();

            result.setTheta(fitter.getA()[0]);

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
    private double totalResidual(final Rotation2D rotation) {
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
