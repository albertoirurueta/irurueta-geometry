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
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LinearFitterMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.fitting.SvdMultiDimensionLinearFitter;
import com.irurueta.numerical.robust.InliersData;

import java.util.BitSet;
import java.util.List;

/**
 * Radial distortion refiner using matches of undistorted and distorted points.
 * This class takes into account an initial estimation and the inlier matches to find the radial distortion
 * coefficients that minimize the sum of squared distances between the measured distorted points and the distorted
 * points predicted from the undistorted ones. The undistorted points are the first set of samples
 * ({@link #getSamples1()}) and the distorted points are the second one ({@link #getSamples2()}).
 * <p>
 * Being {@code (x_u, y_u)} an undistorted point, {@code c} the distortion center (the origin when it is not set),
 * and {@code r} the norm of {@code K^-1 (x_u, y_u, 1)} (being {@code K} the intrinsic parameters of the initial
 * estimation), the distorted point is
 * {@code x_d = x_u + (x_u - c_x) (k_1 r^2 + k_2 r^4 + ... + k_n r^2n)}, and the same for the y coordinate.
 * The cost function is the sum, for each inlier, of {@code (x_d - x_d')^2 + (y_d - y_d')^2}, where
 * {@code (x_d', y_d')} is the measured distorted point.
 * <p>
 * Keeping the center and the intrinsic parameters fixed, the distorted coordinates are linear in the coefficients
 * {@code k_i}, so the problem is a linear least squares one that is solved in closed form (two rows per point and
 * no weights) with {@link SvdMultiDimensionLinearFitter}, and no iterations nor a good initial estimation are
 * needed (the initial estimation is only used to obtain the number of coefficients, the center and the
 * intrinsic parameters, and to determine whether the error has decreased). For conditioning, {@code r^2} is divided
 * by its maximum value {@code R2} over the inliers during the fit, and the coefficients and their covariance are
 * scaled back afterwards.
 * <p>
 * {@code LMSERadialDistortionEstimator} minimizes the same cost function, but this refiner has its own fit because
 * it uses only the inliers and also provides the covariance of the estimated coefficients.
 * <p>
 * Typically, a refiner is used by a robust estimator, however it can also be useful in some other situations.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-robust.html">Distortion estimators: robust estimators and refiners</a>.
 */
public class RadialDistortionRefiner extends PairMatchesAndInliersDataRefiner<RadialDistortion, Point2D, Point2D> {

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
    public RadialDistortionRefiner() {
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
    public RadialDistortionRefiner(
            final RadialDistortion initialEstimation, final boolean keepCovariance, final BitSet inliers,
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
    public RadialDistortionRefiner(
            final RadialDistortion initialEstimation, final boolean keepCovariance, final InliersData inliersData,
            final List<Point2D> samples1, final List<Point2D> samples2, final double refinementStandardDeviation) {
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
     * improved or not. The center and intrinsic parameters of the initial estimation are kept.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if the total squared residual decreases respect to the initial estimation, false otherwise.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if this refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. the initial estimation has no
     *                           coefficients, there are fewer inlier points than coefficients, all the inliers are
     *                           at the distortion center or a coefficient is not finite).
     */
    @Override
    public boolean refine(final RadialDistortion result) throws NotReadyException, LockedException,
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

            final var initialKParams = initialEstimation.getKParams();
            if (initialKParams == null || initialKParams.length == 0) {
                throw new RefinerException("No coefficients to refine");
            }
            final var nParams = initialKParams.length;

            final var center = initialEstimation.getCenter();
            final var centerX = center != null ? center.getInhomX() : 0.0;
            final var centerY = center != null ? center.getInhomY() : 0.0;
            final var fx = initialEstimation.getHorizontalFocalLength();
            final var fy = initialEstimation.getVerticalFocalLength();
            final var skew = initialEstimation.getSkew();

            // inverse of intrinsic parameters is computed only once
            final var k = new Matrix(3, 3);
            k.setElementAt(0, 0, fx);
            k.setElementAt(0, 1, skew);
            k.setElementAt(0, 2, centerX);
            k.setElementAt(1, 1, fy);
            k.setElementAt(1, 2, centerY);
            k.setElementAt(2, 2, 1.0);
            final var kInv = Utils.inverse(k);

            // data of inliers (points of the caller are not modified)
            final var nInliers = inliers.cardinality();
            if (nInliers < nParams) {
                throw new RefinerException("Not enough inliers to refine all coefficients");
            }
            final var ux = new double[nInliers];
            final var uy = new double[nInliers];
            final var dx = new double[nInliers];
            final var dy = new double[nInliers];
            final var r2 = new double[nInliers];
            var maxR2 = 0.0;
            var pos = 0;
            for (var i = inliers.nextSetBit(0); i >= 0; i = inliers.nextSetBit(i + 1)) {
                final var undistorted = samples1.get(i);
                final var distorted = samples2.get(i);
                final var x = undistorted.getInhomX();
                final var y = undistorted.getInhomY();
                ux[pos] = x;
                uy[pos] = y;
                dx[pos] = distorted.getInhomX();
                dy[pos] = distorted.getInhomY();

                final var w = kInv.getElementAt(2, 0) * x + kInv.getElementAt(2, 1) * y + kInv.getElementAt(2, 2);
                final var nx = (kInv.getElementAt(0, 0) * x + kInv.getElementAt(0, 1) * y
                        + kInv.getElementAt(0, 2)) / w;
                final var ny = (kInv.getElementAt(1, 0) * x + kInv.getElementAt(1, 1) * y
                        + kInv.getElementAt(1, 2)) / w;
                r2[pos] = nx * nx + ny * ny;
                maxR2 = Math.max(maxR2, r2[pos]);
                pos++;
            }

            if (Double.isNaN(maxR2) || maxR2 <= 0.0 || Double.isInfinite(maxR2)) {
                throw new RefinerException("All inliers are at the distortion center or are not finite");
            }

            final var initialTotalResidual = totalResidual(initialKParams, centerX, centerY, ux, uy, dx, dy, r2);

            // rows: (x_u - c_x) (r^2 / R2)^i, target: x_d - x_u (same for y)
            final var nRows = 2 * nInliers;
            final var x = new Matrix(nRows, 2);
            final var y = new double[nRows];
            for (var i = 0; i < nInliers; i++) {
                final var t = r2[i] / maxR2;
                final var row = 2 * i;
                x.setElementAt(row, 0, ux[i] - centerX);
                x.setElementAt(row, 1, t);
                y[row] = dx[i] - ux[i];
                x.setElementAt(row + 1, 0, uy[i] - centerY);
                x.setElementAt(row + 1, 1, t);
                y[row + 1] = dy[i] - uy[i];
            }

            final var evaluator = new LinearFitterMultiDimensionFunctionEvaluator() {
                @Override
                public int getNumberOfDimensions() {
                    return 2;
                }

                @Override
                public double[] createResultArray() {
                    return new double[nParams];
                }

                @Override
                public void evaluate(final double[] point, final double[] result) throws EvaluationException {
                    var term = point[0];
                    for (var i = 0; i < nParams; i++) {
                        term *= point[1];
                        result[i] = term;
                    }
                }
            };

            final var fitter = new SvdMultiDimensionLinearFitter(evaluator, x, y, refinementStandardDeviation);
            fitter.fit();

            // coefficients and covariance are scaled back: k_i = a_i / R2^i
            final var a = fitter.getA();
            final var kParams = new double[nParams];
            for (var i = 0; i < nParams; i++) {
                kParams[i] = a[i] / Math.pow(maxR2, i + 1.0);
                if (!Double.isFinite(kParams[i])) {
                    throw new RefinerException("Non finite coefficient");
                }
            }

            if (!result.equals(initialEstimation)) {
                result.setIntrinsic(center, fx, fy, skew);
            }
            result.setKParams(kParams);

            if (keepCovariance) {
                final var covar = fitter.getCovar();
                final var scaled = new Matrix(nParams, nParams);
                for (var i = 0; i < nParams; i++) {
                    for (var j = 0; j < nParams; j++) {
                        scaled.setElementAt(i, j, covar.getElementAt(i, j) / Math.pow(maxR2, i + j + 2.0));
                    }
                }
                covariance = scaled;
            }

            final var finalTotalResidual = totalResidual(kParams, centerX, centerY, ux, uy, dx, dy, r2);
            final var errorDecreased = finalTotalResidual < initialTotalResidual;

            if (listener != null) {
                listener.onRefineEnd(this, initialEstimation, result, errorDecreased);
            }

            return errorDecreased;
        } catch (final AlgebraException | FittingException | com.irurueta.numerical.NotReadyException
                       | RadialDistortionException | RuntimeException e) {
            throw new RefinerException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Refines the initial estimation and returns the result.
     *
     * @return refined estimation.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if this refiner is locked because refinement is already in progress.
     * @throws RefinerException  if refinement fails for some reason.
     */
    @Override
    public RadialDistortion refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new RadialDistortion();
        refine(result);
        return result;
    }

    /**
     * Computes the sum of squared distances between measured and predicted distorted points.
     *
     * @param kParams radial distortion coefficients.
     * @param centerX x coordinate of distortion center.
     * @param centerY y coordinate of distortion center.
     * @param ux      x coordinates of undistorted points.
     * @param uy      y coordinates of undistorted points.
     * @param dx      x coordinates of measured distorted points.
     * @param dy      y coordinates of measured distorted points.
     * @param r2      squared normalized radius of each undistorted point.
     * @return total squared residual.
     */
    private static double totalResidual(
            final double[] kParams, final double centerX, final double centerY, final double[] ux,
            final double[] uy, final double[] dx, final double[] dy, final double[] r2) {
        var result = 0.0;
        for (var i = 0; i < ux.length; i++) {
            var r = r2[i];
            var sum = 0.0;
            for (final var kParam : kParams) {
                sum += kParam * r;
                r *= r2[i];
            }
            final var errX = ux[i] + (ux[i] - centerX) * sum - dx[i];
            final var errY = uy[i] + (uy[i] - centerY) * sum - dy[i];
            result += errX * errX + errY * errY;
        }
        return result;
    }
}
