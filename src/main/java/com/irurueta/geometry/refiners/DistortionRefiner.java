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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.distortion.estimators.DistortionEstimatorException;
import com.irurueta.geometry.distortion.estimators.LMSEDistortionEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;
import com.irurueta.numerical.robust.InliersData;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * Refiner of lens distortions of {@link NormalizedDistortion} kinds (Brown-Conrady, rational, Kannala-Brandt, field
 * of view, thin prism fisheye and division), using matches of undistorted and distorted points in normalized
 * coordinates.
 * This class takes into account an initial estimation and the inlier matches to find the parameters of the same
 * kind of distortion that minimize the sum of squared distances between the measured distorted points and the
 * distorted points predicted from the undistorted ones. The undistorted points are the first set of samples
 * ({@link #getSamples1()}) and the distorted points are the second one ({@link #getSamples2()}).
 * <p>
 * The inliers are fitted with {@link LMSEDistortionEstimator}, which does not use the initial estimation except for
 * its kind, and which requires at least its minimum number of points
 * ({@link LMSEDistortionEstimator#getMinNumberOfPoints()}). Refinement returns whether the total squared residual
 * of the result is smaller than the one of the initial estimation, where points that the initial estimation cannot
 * distort count as an infinite error.
 * <p>
 * When the covariance is kept, it is computed as {@code sigma^2 (J^T J)^-1}, where {@code sigma} is the refinement
 * standard deviation and {@code J} the Jacobian of the distorted coordinates of the inliers with respect to the
 * parameters, estimated with finite differences at the refined solution. When it cannot be computed (for example
 * with a field of view distortion with {@code omega = 0}, where the derivative with respect to {@code omega} is
 * zero), the covariance is left as {@code null} and the refined result is kept. The covariance of
 * {@code RationalDistortion} can be very large, because different parameters give the same mapping.
 * <p>
 * Typically, a refiner is used by a robust estimator, however it can also be useful in some other situations.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-robust.html">Distortion estimators: robust estimators and refiners</a>.
 */
public class DistortionRefiner extends PairMatchesAndInliersDataRefiner<NormalizedDistortion, Point2D, Point2D> {

    /**
     * Default standard deviation used for the refinement, which only scales the obtained covariance.
     */
    public static final double DEFAULT_REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Standard deviation used for the refinement, which only scales the obtained covariance.
     */
    private double refinementStandardDeviation = DEFAULT_REFINEMENT_STANDARD_DEVIATION;

    /**
     * Constructor.
     * Uses {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION} as refinement standard deviation.
     */
    public DistortionRefiner() {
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
     * @param samples1                    undistorted points.
     * @param samples2                    distorted points.
     * @param refinementStandardDeviation standard deviation used for the refinement, which only scales the
     *                                    covariance.
     */
    public DistortionRefiner(
            final NormalizedDistortion initialEstimation, final boolean keepCovariance, final BitSet inliers,
            final double[] residuals, final int numInliers, final List<Point2D> samples1,
            final List<Point2D> samples2, final double refinementStandardDeviation) {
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
     * @param samples1                    undistorted points.
     * @param samples2                    distorted points.
     * @param refinementStandardDeviation standard deviation used for the refinement, which only scales the
     *                                    covariance.
     */
    public DistortionRefiner(
            final NormalizedDistortion initialEstimation, final boolean keepCovariance,
            final InliersData inliersData, final List<Point2D> samples1, final List<Point2D> samples2,
            final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliersData, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Gets standard deviation used for the refinement, which only scales the obtained covariance.
     * By default, this is {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION}.
     *
     * @return standard deviation used for the refinement.
     */
    public double getRefinementStandardDeviation() {
        return refinementStandardDeviation;
    }

    /**
     * Sets standard deviation used for the refinement, which only scales the obtained covariance.
     *
     * @param refinementStandardDeviation standard deviation used for the refinement.
     * @throws LockedException if this refiner is locked.
     */
    public void setRefinementStandardDeviation(final double refinementStandardDeviation) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Refines provided initial estimation.
     * This method always sets a value into provided result instance regardless of the fact that error has actually
     * improved or not.
     *
     * @param result instance where refined estimation will be stored. It must be of the same kind as the initial
     *               estimation.
     * @return true if the total squared residual decreases respect to the initial estimation, false otherwise.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if this refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. the result is of a different kind than
     *                           the initial estimation, there are fewer inliers than the minimum number of points
     *                           of the kind, or the points are degenerate).
     */
    @Override
    public boolean refine(final NormalizedDistortion result) throws NotReadyException, LockedException,
            RefinerException {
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

            final var kind = initialEstimation.getKind();
            if (result.getKind() != kind) {
                throw new RefinerException("Result and initial estimation are of different kinds");
            }

            // data of inliers (points of the caller are not modified)
            final var undistorted = new ArrayList<Point2D>();
            final var distorted = new ArrayList<Point2D>();
            for (var i = inliers.nextSetBit(0); i >= 0; i = inliers.nextSetBit(i + 1)) {
                undistorted.add(samples1.get(i));
                distorted.add(samples2.get(i));
            }

            final var initialTotalResidual = totalResidual(initialEstimation, undistorted, distorted);

            final var estimator = new LMSEDistortionEstimator(kind, distorted, undistorted);
            final var refined = estimator.estimate();
            final var parameters = refined.getParameters();

            // the initial estimation may be the same instance as result, so it is evaluated before
            result.setParameters(parameters);

            covariance = null;
            if (keepCovariance) {
                covariance = computeCovariance(kind, parameters, undistorted);
            }

            final var finalTotalResidual = totalResidual(result, undistorted, distorted);
            final var errorDecreased = finalTotalResidual < initialTotalResidual;

            if (listener != null) {
                listener.onRefineEnd(this, initialEstimation, result, errorDecreased);
            }

            return errorDecreased;
        } catch (final DistortionEstimatorException | RuntimeException e) {
            throw new RefinerException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Refines the initial estimation and returns the result.
     *
     * @return refined estimation, of the same kind as the initial estimation.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if this refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason.
     */
    @Override
    public NormalizedDistortion refine() throws NotReadyException, LockedException, RefinerException {
        if (!isReady()) {
            throw new NotReadyException();
        }
        final var result = (NormalizedDistortion) Distortion.create(initialEstimation.getKind(),
                initialEstimation.getParameters());
        refine(result);
        return result;
    }

    /**
     * Computes the sum of squared distances between measured and predicted distorted points.
     * Points that the distortion cannot distort count as an infinite error.
     *
     * @param distortion distortion to be evaluated.
     * @param undistorted undistorted points.
     * @param distorted   measured distorted points.
     * @return total squared residual.
     */
    private static double totalResidual(
            final NormalizedDistortion distortion, final List<Point2D> undistorted, final List<Point2D> distorted) {
        final var predicted = new InhomogeneousPoint2D();
        var result = 0.0;
        for (var i = 0; i < undistorted.size(); i++) {
            try {
                distortion.distort(undistorted.get(i), predicted);
            } catch (final DistortionException | NotSupportedException e) {
                return Double.POSITIVE_INFINITY;
            }
            final var errX = predicted.getInhomX() - distorted.get(i).getInhomX();
            final var errY = predicted.getInhomY() - distorted.get(i).getInhomY();
            result += errX * errX + errY * errY;
        }
        return Double.isNaN(result) ? Double.POSITIVE_INFINITY : result;
    }

    /**
     * Computes {@code sigma^2 (J^T J)^-1}, where J is the Jacobian of the distorted coordinates of the points with
     * respect to the parameters.
     *
     * @param kind        kind of distortion.
     * @param parameters  refined parameters.
     * @param undistorted undistorted inlier points.
     * @return covariance, or null if it cannot be computed.
     */
    private Matrix computeCovariance(
            final DistortionKind kind, final double[] parameters,
            final List<Point2D> undistorted) {
        try {
            final var predicted = new InhomogeneousPoint2D();
            final var listenerJacobian = new MultiVariateFunctionEvaluatorListener() {
                @Override
                public void evaluate(final double[] point, final double[] result) throws EvaluationException {
                    try {
                        final var distortion = (NormalizedDistortion) Distortion.create(kind, point);
                        for (var i = 0; i < undistorted.size(); i++) {
                            distortion.distort(undistorted.get(i), predicted);
                            result[2 * i] = predicted.getInhomX();
                            result[2 * i + 1] = predicted.getInhomY();
                        }
                    } catch (final DistortionException | NotSupportedException | IllegalArgumentException e) {
                        throw new EvaluationException(e);
                    }
                }

                @Override
                public int getNumberOfVariables() {
                    return 2 * undistorted.size();
                }
            };

            final var jacobian = new JacobianEstimator(listenerJacobian).jacobian(parameters);
            final var jtj = jacobian.transposeAndReturnNew().multiplyAndReturnNew(jacobian);
            final var result = Utils.inverse(jtj);
            result.multiplyByScalar(refinementStandardDeviation * refinementStandardDeviation);

            for (var i = 0; i < result.getRows(); i++) {
                for (var j = 0; j < result.getColumns(); j++) {
                    if (!Double.isFinite(result.getElementAt(i, j))) {
                        return null;
                    }
                }
            }
            return result;
        } catch (final AlgebraException | EvaluationException | RuntimeException e) {
            return null;
        }
    }
}
