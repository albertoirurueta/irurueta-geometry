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
import com.irurueta.geometry.Plane;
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
 * Refines a 3D rotation by taking into account an initial estimation, inlier
 * plane matches and their residuals.
 * This class can be used to find a solution that minimizes error of inliers in
 * LMSE terms.
 * Refinement is done using a Levenberg-Marquardt fitter over the quaternion
 * parameters {@code [qa, qb, qc, qd]} of the rotation, and minimizes the
 * algebraic residual {@code 1 - |outputPlane · R(inputPlane)|} computed on
 * normalized planes (the same residual used by
 * {@link PlaneCorrespondenceMetricTransformation3DRefiner} with no translation
 * and unit scale).
 * The initial estimation is converted into a new quaternion before being
 * normalized, hence it is never modified.
 * When covariance is kept, it is expressed over the 4 quaternion parameters,
 * but it is propagated through the quaternion normalization, so that it has no
 * variance along the (unobservable) quaternion norm and its rank is at most 3.
 * Provided planes are never modified: residuals are computed on normalized
 * copies.
 * If refinement fails for any reason (e.g. the fitter does not converge or a
 * numerical failure occurs), a {@link RefinerException} is thrown, as done by
 * the other refiners of this package.
 * The refined rotation is returned as a {@link com.irurueta.geometry.Quaternion}
 * when calling {@link #refine()}.
 * Typically, a refiner is used by a robust estimator, however it can also be
 * useful in some other situations.
 * Instances of this class are not thread-safe: they are meant to be configured
 * and executed from a single thread for performance reasons.
 */
@SuppressWarnings("DuplicatedCode")
public class PlaneCorrespondenceRotation3DRefiner extends
        PairMatchesAndInliersDataRefiner<Rotation3D, Plane, Plane> {

    /**
     * Default standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * It matches the default threshold used by plane correspondence robust
     * estimators, since residuals of found inliers are within the range of such
     * threshold.
     */
    public static final double DEFAULT_REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Number of parameters being refined (quaternion).
     */
    private static final int N_PARAMS = Quaternion.N_PARAMS;

    /**
     * Copy of the input plane to be reused when computing residuals.
     */
    private final Plane residualInputPlane = new Plane();

    /**
     * Copy of the output plane to be reused when computing residuals.
     */
    private final Plane residualOutputPlane = new Plane();

    /**
     * Plane to be reused when computing residuals, containing the rotated
     * input plane.
     */
    private final Plane residualTestPlane = new Plane();

    /**
     * Standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of
     * such threshold.
     */
    private double refinementStandardDeviation = DEFAULT_REFINEMENT_STANDARD_DEVIATION;

    /**
     * Constructor.
     * Uses {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION} as refinement
     * standard deviation.
     */
    public PlaneCorrespondenceRotation3DRefiner() {
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after
     *                                    refinement, false otherwise.
     * @param inliers                     set indicating which of the provided matches are inliers.
     * @param residuals                   residuals for matched samples.
     * @param numInliers                  number of inliers on initial estimation.
     * @param samples1                    1st set of paired samples (input planes).
     * @param samples2                    2nd set of paired samples (output planes).
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    public PlaneCorrespondenceRotation3DRefiner(
            final Rotation3D initialEstimation, final boolean keepCovariance,
            final BitSet inliers, final double[] residuals, final int numInliers,
            final List<Plane> samples1, final List<Plane> samples2, final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliers, residuals, numInliers, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after
     *                                    refinement, false otherwise.
     * @param inliersData                 inlier data, typically obtained from a robust
     *                                    estimator.
     * @param samples1                    1st set of paired samples (input planes).
     * @param samples2                    2nd set of paired samples (output planes).
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    public PlaneCorrespondenceRotation3DRefiner(
            final Rotation3D initialEstimation, final boolean keepCovariance,
            final InliersData inliersData, final List<Plane> samples1, final List<Plane> samples2,
            final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliersData, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Gets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of
     * such threshold.
     * By default, this is {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION}.
     *
     * @return standard deviation used for refinement.
     */
    public double getRefinementStandardDeviation() {
        return refinementStandardDeviation;
    }

    /**
     * Sets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Provided value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of such
     * threshold.
     *
     * @param refinementStandardDeviation standard deviation used for
     *                                    refinement.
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
     * @return refined estimation, or a copy of the initial estimation if
     * refinement failed.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is
     *                           already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable
     *                           to converge to a result or a numerical failure).
     */
    @Override
    public Rotation3D refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new Quaternion();
        refine(result);
        return result;
    }

    /**
     * Refines provided initial estimation.
     * This method always sets a value into provided result instance regardless
     * of the fact that error has actually improved in LMSE terms or not.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if result improves (error decreases) in LMSE terms respect
     * to initial estimation, false if no improvement has been achieved.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is
     *                           already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable
     *                           to converge to a result or a numerical failure).
     */
    @Override
    public boolean refine(final Rotation3D result) throws NotReadyException, LockedException,
            RefinerException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;

        if (listener != null) {
            listener.onRefineStart(this, initialEstimation);
        }

        try {
            final var errorDecreased = internalRefine(result);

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
     * Internally refines initial estimation using Levenberg-Marquardt.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if result improves (error decreases) in LMSE terms respect
     * to initial estimation, false otherwise.
     * @throws WrongSizeException                         never thrown (sizes are always consistent).
     * @throws FittingException                           if Levenberg-Marquardt fitting fails.
     * @throws com.irurueta.numerical.NotReadyException if fitter is not ready.
     */
    private boolean internalRefine(final Rotation3D result) throws WrongSizeException,
            FittingException, com.irurueta.numerical.NotReadyException {
        final var initialTotalResidual = totalResidual(initialEstimation);

        // parameters: quaternion (toQuaternion() returns a new instance, so that the initial
        // estimation is not modified when normalizing)
        final var initParams = new double[N_PARAMS];
        final var initQuaternion = initialEstimation.toQuaternion();
        initQuaternion.normalize();

        initParams[0] = initQuaternion.getA();
        initParams[1] = initQuaternion.getB();
        initParams[2] = initQuaternion.getC();
        initParams[3] = initQuaternion.getD();

        // output values to be fitted/optimized are the residuals of each inlier, whose
        // ideal value is zero
        // an additional output constrains the quaternion norm to one, since residuals are invariant to the
        // quaternion scale, which would otherwise make the normal equations of the Levenberg-Marquardt
        // fitter singular (zero gradient along the radial direction)
        final var y = new double[numInliers + 1];
        // input values will contain 2 sets of planes to compute residuals, plus a flag that is one only for
        // the quaternion norm constraint
        final var nDims = 2 * Plane.PLANE_NUMBER_PARAMS + 1;
        final var x = new Matrix(numInliers + 1, nDims);
        final var nSamples = inliers.length();
        var pos = 0;
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                // sample is inlier, normalize copies so that provided planes are not modified
                copyAndNormalize(samples1.get(i), residualInputPlane);
                copyAndNormalize(samples2.get(i), residualOutputPlane);
                x.setElementAt(pos, 0, residualInputPlane.getA());
                x.setElementAt(pos, 1, residualInputPlane.getB());
                x.setElementAt(pos, 2, residualInputPlane.getC());
                x.setElementAt(pos, 3, residualInputPlane.getD());
                x.setElementAt(pos, 4, residualOutputPlane.getA());
                x.setElementAt(pos, 5, residualOutputPlane.getB());
                x.setElementAt(pos, 6, residualOutputPlane.getC());
                x.setElementAt(pos, 7, residualOutputPlane.getD());

                y[pos] = 0.0;
                pos++;
            }
        }
        // last row corresponds to the quaternion norm constraint
        x.setElementAt(numInliers, nDims - 1, 1.0);

        final var evaluator = new LevenbergMarquardtMultiDimensionFunctionEvaluator() {

            /**
             * Input 3D plane being evaluated.
             */
            private final Plane inputPlane = new Plane();

            /**
             * Output 3D plane being evaluated.
             */
            private final Plane outputPlane = new Plane();

            /**
             * Rotation being evaluated.
             */
            private final Rotation3D rotation = new Quaternion();

            /**
             * Numerical estimator of residual gradient respect to parameters.
             */
            private final GradientEstimator gradientEstimator = new GradientEstimator(params -> {
                setRotationParams(params, rotation);
                return residual(rotation, inputPlane, outputPlane);
            });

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
                if (point[nDims - 1] > 0.5) {
                    // unit norm constraint
                    final var norm = Math.sqrt(params[0] * params[0] + params[1] * params[1]
                            + params[2] * params[2] + params[3] * params[3]);
                    for (var j = 0; j < N_PARAMS; j++) {
                        derivatives[j] = params[j] / norm;
                    }
                    return norm - 1.0;
                }

                inputPlane.setParameters(point[0], point[1], point[2], point[3]);
                outputPlane.setParameters(point[4], point[5], point[6], point[7]);

                setRotationParams(params, rotation);

                final var value = residual(rotation, inputPlane, outputPlane);
                gradientEstimator.gradient(params, derivatives);

                return value;
            }
        };

        final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                getRefinementStandardDeviation());

        fitter.fit();

        // obtain estimated params and update rotation
        final var params = fitter.getA();
        setRotationParams(params, result);

        if (keepCovariance) {
            // keep covariance of the parameters actually stored into result
            // (with normalized quaternion)
            covariance = propagateCovariance(fitter.getCovar(), params);
        }

        final var finalTotalResidual = totalResidual(result);
        return finalTotalResidual < initialTotalResidual;
    }

    /**
     * Propagates the covariance of the fitted quaternion parameters
     * {@code [qa, qb, qc, qd]} through the quaternion normalization
     * {@code q -> q / |q|} applied when parameters are stored into a rotation.
     * Since residuals are invariant to the quaternion norm, the fitted
     * covariance has an undefined variance along that direction. Propagating
     * it with the Jacobian of the normalization {@code (I - q̂*q̂^T) / |q|}
     * removes that direction, so that the returned covariance describes the
     * parameters of the stored unit quaternion, with rank at most 3 (the
     * degrees of freedom of a 3D rotation).
     *
     * @param covariance covariance of fitted parameters.
     * @param params     fitted parameters.
     * @return propagated covariance.
     * @throws WrongSizeException never thrown (sizes are always consistent).
     */
    private static Matrix propagateCovariance(final Matrix covariance, final double[] params)
            throws WrongSizeException {
        final var jacobian = new Matrix(N_PARAMS, N_PARAMS);

        var sqrNorm = 0.0;
        for (var i = 0; i < N_PARAMS; i++) {
            sqrNorm += params[i] * params[i];
        }
        final var norm = Math.sqrt(sqrNorm);

        for (var i = 0; i < N_PARAMS; i++) {
            for (var j = 0; j < N_PARAMS; j++) {
                final var delta = i == j ? 1.0 : 0.0;
                jacobian.setElementAt(i, j, (delta - params[i] * params[j] / sqrNorm) / norm);
            }
        }

        final var result = jacobian.multiplyAndReturnNew(covariance);
        result.multiply(jacobian.transposeAndReturnNew());
        return result;
    }

    /**
     * Sets provided parameters {@code [qa, qb, qc, qd]} into provided
     * rotation.
     * The quaternion is normalized so that the result is always a proper
     * rotation.
     *
     * @param params   parameters to be set.
     * @param rotation rotation where parameters will be set.
     */
    private static void setRotationParams(final double[] params, final Rotation3D rotation) {
        final var quaternion = new Quaternion(params[0], params[1], params[2], params[3]);
        quaternion.normalize();
        rotation.fromRotation(quaternion);
    }

    /**
     * Copies source plane into destination plane and normalizes the
     * destination, leaving source plane untouched.
     *
     * @param source      plane to be copied.
     * @param destination plane where normalized copy will be stored.
     */
    private static void copyAndNormalize(final Plane source, final Plane destination) {
        destination.setParameters(source.getA(), source.getB(), source.getC(), source.getD());
        destination.normalize();
    }

    /**
     * Computes the algebraic residual between the rotation and a
     * pair of matched planes.
     * Provided planes are not modified, since residual is computed on
     * normalized copies.
     *
     * @param rotation a rotation.
     * @param inputPlane     input 3D plane.
     * @param outputPlane    output 3D plane.
     * @return residual.
     */
    private double residual(final Rotation3D rotation, final Plane inputPlane,
                            final Plane outputPlane) {
        copyAndNormalize(inputPlane, residualInputPlane);
        copyAndNormalize(outputPlane, residualOutputPlane);

        rotation.rotate(residualInputPlane, residualTestPlane);
        return 1.0 - Math.abs(residualOutputPlane.dotProduct(residualTestPlane));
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
                // sample is inlier
                result += residual(rotation, samples1.get(i), samples2.get(i));
            }
        }

        return result;
    }
}
