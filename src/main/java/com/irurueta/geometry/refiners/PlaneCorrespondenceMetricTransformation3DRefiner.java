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
import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Quaternion;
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
 * Refines a 3D metric transformation by taking into account an initial
 * estimation, inlier plane matches and their residuals.
 * This class can be used to find a solution that minimizes error of inliers in
 * LMSE terms.
 * Refinement is done using a Levenberg-Marquardt fitter over the parameters
 * {@code [s, qa, qb, qc, qd, tx, ty, tz]}, where {@code s} is the scale,
 * {@code (qa, qb, qc, qd)} is the quaternion of the rotation and
 * {@code (tx, ty, tz)} is the translation, and minimizes the algebraic residual
 * {@code 1 - |outputPlane · T(inputPlane)|} computed on normalized planes (the
 * same residual used by {@link PlaneCorrespondenceAffineTransformation3DRefiner}).
 * When covariance is kept, it is expressed over the same 8 parameters, but it
 * is propagated through the quaternion normalization, so that it has no
 * variance along the (unobservable) quaternion norm and its rank is at most 7.
 * Provided planes are never modified: residuals are computed on normalized
 * copies.
 * If refinement fails for any reason (e.g. the fitter does not converge or a
 * numerical failure occurs), a {@link RefinerException} is thrown, as done by
 * the other refiners of this package.
 * Typically, a refiner is used by a robust estimator, however it can also be
 * useful in some other situations.
 * Instances of this class are not thread-safe: they are meant to be configured
 * and executed from a single thread for performance reasons.
 */
@SuppressWarnings("DuplicatedCode")
public class PlaneCorrespondenceMetricTransformation3DRefiner extends
        PairMatchesAndInliersDataRefiner<MetricTransformation3D, Plane, Plane> {

    /**
     * Default standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * It matches the default threshold used by plane correspondence robust
     * estimators, since residuals of found inliers are within the range of such
     * threshold.
     */
    public static final double DEFAULT_REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Number of parameters being refined (scale, quaternion and translation).
     */
    private static final int N_PARAMS = 1 + Quaternion.N_PARAMS + EuclideanTransformation3D.NUM_TRANSLATION_COORDS;

    /**
     * Position of the first translation coordinate within the parameters
     * array.
     */
    private static final int TRANSLATION_POS = 1 + Quaternion.N_PARAMS;

    /**
     * Copy of the input plane to be reused when computing residuals.
     */
    private final Plane residualInputPlane = new Plane();

    /**
     * Copy of the output plane to be reused when computing residuals.
     */
    private final Plane residualOutputPlane = new Plane();

    /**
     * Plane to be reused when computing residuals, containing the transformed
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
    public PlaneCorrespondenceMetricTransformation3DRefiner() {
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
    public PlaneCorrespondenceMetricTransformation3DRefiner(
            final MetricTransformation3D initialEstimation, final boolean keepCovariance,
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
    public PlaneCorrespondenceMetricTransformation3DRefiner(
            final MetricTransformation3D initialEstimation, final boolean keepCovariance,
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
    public MetricTransformation3D refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new MetricTransformation3D();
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
    public boolean refine(final MetricTransformation3D result) throws NotReadyException, LockedException,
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
    private boolean internalRefine(final MetricTransformation3D result) throws WrongSizeException,
            FittingException, com.irurueta.numerical.NotReadyException {
        final var initialTotalResidual = totalResidual(initialEstimation);

        // parameters: scale + quaternion + translation
        final var initParams = new double[N_PARAMS];
        final var initQuaternion = initialEstimation.getRotation().toQuaternion();
        initQuaternion.normalize();

        initParams[0] = initialEstimation.getScale();
        initParams[1] = initQuaternion.getA();
        initParams[2] = initQuaternion.getB();
        initParams[3] = initQuaternion.getC();
        initParams[4] = initQuaternion.getD();
        System.arraycopy(initialEstimation.getTranslation(), 0, initParams, TRANSLATION_POS,
                EuclideanTransformation3D.NUM_TRANSLATION_COORDS);

        // output values to be fitted/optimized are the residuals of each inlier, whose
        // ideal value is zero
        final var y = new double[numInliers];
        // input values will contain 2 sets of planes to compute residuals
        final var nDims = 2 * Plane.PLANE_NUMBER_PARAMS;
        final var x = new Matrix(numInliers, nDims);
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
             * Transformation being evaluated.
             */
            private final MetricTransformation3D transformation = new MetricTransformation3D();

            /**
             * Numerical estimator of residual gradient respect to parameters.
             */
            private final GradientEstimator gradientEstimator = new GradientEstimator(params -> {
                setTransformationParams(params, transformation);
                return residual(transformation, inputPlane, outputPlane);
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
                inputPlane.setParameters(point[0], point[1], point[2], point[3]);
                outputPlane.setParameters(point[4], point[5], point[6], point[7]);

                setTransformationParams(params, transformation);

                final var value = residual(transformation, inputPlane, outputPlane);
                gradientEstimator.gradient(params, derivatives);

                return value;
            }
        };

        final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                getRefinementStandardDeviation());

        fitter.fit();

        // obtain estimated params and update transformation
        final var params = fitter.getA();
        setTransformationParams(params, result);

        if (keepCovariance) {
            // keep covariance of the parameters actually stored into result
            // (with normalized quaternion)
            covariance = propagateCovariance(fitter.getCovar(), params);
        }

        final var finalTotalResidual = totalResidual(result);
        return finalTotalResidual < initialTotalResidual;
    }

    /**
     * Propagates the covariance of the fitted parameters
     * {@code [s, qa, qb, qc, qd, tx, ty, tz]} through the quaternion
     * normalization {@code q -> q / |q|} applied when parameters are stored
     * into a transformation.
     * Since residuals are invariant to the quaternion norm, the fitted
     * covariance has an undefined variance along that direction. Propagating
     * it with the Jacobian of the normalization {@code (I - q̂*q̂^T) / |q|}
     * removes that direction, so that the returned covariance describes the
     * parameters of the stored transformation (scale, unit quaternion and
     * translation), with rank at most 7 (the degrees of freedom of a metric
     * transformation).
     *
     * @param covariance covariance of fitted parameters.
     * @param params     fitted parameters.
     * @return propagated covariance.
     * @throws WrongSizeException never thrown (sizes are always consistent).
     */
    private static Matrix propagateCovariance(final Matrix covariance, final double[] params)
            throws WrongSizeException {
        final var jacobian = Matrix.identity(N_PARAMS, N_PARAMS);

        var sqrNorm = 0.0;
        for (var i = 1; i <= Quaternion.N_PARAMS; i++) {
            sqrNorm += params[i] * params[i];
        }
        final var norm = Math.sqrt(sqrNorm);

        for (var i = 1; i <= Quaternion.N_PARAMS; i++) {
            for (var j = 1; j <= Quaternion.N_PARAMS; j++) {
                final var delta = i == j ? 1.0 : 0.0;
                jacobian.setElementAt(i, j, (delta - params[i] * params[j] / sqrNorm) / norm);
            }
        }

        final var result = jacobian.multiplyAndReturnNew(covariance);
        result.multiply(jacobian.transposeAndReturnNew());
        return result;
    }

    /**
     * Sets provided parameters {@code [s, qa, qb, qc, qd, tx, ty, tz]} into
     * provided transformation.
     * A new quaternion is created so that the transformation does not share
     * its rotation with any other instance. The quaternion is normalized so
     * that the transformation is always a proper metric transformation (scale
     * times a pure rotation) and its norm does not affect the scale.
     *
     * @param params         parameters to be set.
     * @param transformation transformation where parameters will be set.
     */
    private static void setTransformationParams(final double[] params, final MetricTransformation3D transformation) {
        transformation.setScale(params[0]);
        final var quaternion = new Quaternion(params[1], params[2], params[3], params[4]);
        quaternion.normalize();
        transformation.setRotation(quaternion);
        System.arraycopy(params, TRANSLATION_POS, transformation.getTranslation(), 0,
                EuclideanTransformation3D.NUM_TRANSLATION_COORDS);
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
     * Computes the algebraic residual between the metric transformation and a
     * pair of matched planes.
     * Provided planes are not modified, since residual is computed on
     * normalized copies.
     *
     * @param transformation a transformation.
     * @param inputPlane     input 3D plane.
     * @param outputPlane    output 3D plane.
     * @return residual.
     */
    private double residual(final MetricTransformation3D transformation, final Plane inputPlane,
                            final Plane outputPlane) {
        copyAndNormalize(inputPlane, residualInputPlane);
        copyAndNormalize(outputPlane, residualOutputPlane);

        transformation.transform(residualInputPlane, residualTestPlane);
        return 1.0 - Math.abs(residualOutputPlane.dotProduct(residualTestPlane));
    }

    /**
     * Computes total residual among all provided inlier samples.
     *
     * @param transformation a transformation.
     * @return total residual.
     */
    private double totalResidual(final MetricTransformation3D transformation) {
        var result = 0.0;

        final var nSamples = inliers.length();
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                // sample is inlier
                result += residual(transformation, samples1.get(i), samples2.get(i));
            }
        }

        return result;
    }
}
