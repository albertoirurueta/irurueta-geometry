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
package com.irurueta.geometry.refiners;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.GradientEstimator;
import com.irurueta.numerical.MultiDimensionFunctionEvaluatorListener;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.optimization.PowellMultiOptimizer;

import java.util.function.Supplier;

/**
 * Package-private helper containing the refinement algorithm shared by decomposed
 * pinhole camera refiners (point correspondences and line/plane correspondences).
 * Refiners only differ in the kind of samples they use, which is abstracted by
 * {@link PowellResidual} and {@link SampleResidual}.
 * <p>
 * See PinholeCameraRefiner for the cost function. The mathematical details are explained in the documentation
 * page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/pinhole-camera-estimators.html">Pinhole
 * Camera Estimators</a>.
 */
final class DecomposedPinholeCameraRefinerHelper {

    /**
     * Default minimum weight for suggestions.
     */
    static final double DEFAULT_MIN_SUGGESTION_WEIGHT = 0.1;

    /**
     * Default maximum weight for suggestions.
     */
    static final double DEFAULT_MAX_SUGGESTION_WEIGHT = 2.0;

    /**
     * Default step for suggestion weights.
     */
    static final double DEFAULT_SUGGESTION_WEIGHT_STEP = 0.475;

    /**
     * Number of parameters to be refined.
     */
    private static final int REFINE_DIMS = 12;

    /**
     * Refiner owning this helper.
     */
    private final PinholeCameraRefiner<?, ?> refiner;

    /**
     * Computes residual for Powell optimization.
     */
    private final PowellResidual powellResidual;

    /**
     * Minimum weight for suggestions.
     */
    private double minSuggestionWeight = DEFAULT_MIN_SUGGESTION_WEIGHT;

    /**
     * Maximum weight for suggestions.
     */
    private double maxSuggestionWeight = DEFAULT_MAX_SUGGESTION_WEIGHT;

    /**
     * Step for suggestion weights.
     */
    private double suggestionWeightStep = DEFAULT_SUGGESTION_WEIGHT_STEP;

    /**
     * Camera being refined.
     */
    private PinholeCamera refineCamera;

    /**
     * Current weight of suggestions.
     */
    private double currentWeight;

    /**
     * Constructor.
     *
     * @param refiner        refiner owning this helper.
     * @param powellResidual function computing residuals.
     */
    DecomposedPinholeCameraRefinerHelper(
            final PinholeCameraRefiner<?, ?> refiner, final PowellResidual powellResidual) {
        this.refiner = refiner;
        this.powellResidual = powellResidual;
    }

    /**
     * Gets minimum weight for suggestions.
     *
     * @return minimum suggestion weight.
     */
    double getMinSuggestionWeight() {
        return minSuggestionWeight;
    }

    /**
     * Sets minimum weight for suggestions.
     *
     * @param minSuggestionWeight minimum suggestion weight.
     * @throws LockedException if refiner is locked.
     */
    void setMinSuggestionWeight(final double minSuggestionWeight) throws LockedException {
        checkLocked();
        this.minSuggestionWeight = minSuggestionWeight;
    }

    /**
     * Gets maximum weight for suggestions.
     *
     * @return maximum suggestion weight.
     */
    double getMaxSuggestionWeight() {
        return maxSuggestionWeight;
    }

    /**
     * Sets maximum weight for suggestions.
     *
     * @param maxSuggestionWeight maximum suggestion weight.
     * @throws LockedException if refiner is locked.
     */
    void setMaxSuggestionWeight(final double maxSuggestionWeight) throws LockedException {
        checkLocked();
        this.maxSuggestionWeight = maxSuggestionWeight;
    }

    /**
     * Sets minimum and maximum weights for suggestions.
     *
     * @param minSuggestionWeight minimum suggestion weight.
     * @param maxSuggestionWeight maximum suggestion weight.
     * @throws LockedException          if refiner is locked.
     * @throws IllegalArgumentException if minimum weight is greater than or equal to maximum weight.
     */
    void setMinMaxSuggestionWeight(final double minSuggestionWeight, final double maxSuggestionWeight)
            throws LockedException {
        checkLocked();
        if (minSuggestionWeight >= maxSuggestionWeight) {
            throw new IllegalArgumentException();
        }

        this.minSuggestionWeight = minSuggestionWeight;
        this.maxSuggestionWeight = maxSuggestionWeight;
    }

    /**
     * Gets step to increase suggestion weight.
     *
     * @return step to increase suggestion weight.
     */
    double getSuggestionWeightStep() {
        return suggestionWeightStep;
    }

    /**
     * Sets step to increase suggestion weight.
     *
     * @param suggestionWeightStep step to increase suggestion weight.
     * @throws LockedException          if refiner is locked.
     * @throws IllegalArgumentException if provided step is negative or zero.
     */
    void setSuggestionWeightStep(final double suggestionWeightStep) throws LockedException {
        checkLocked();
        if (suggestionWeightStep <= 0.0) {
            throw new IllegalArgumentException();
        }

        this.suggestionWeightStep = suggestionWeightStep;
    }

    /**
     * Refines the initial estimation of the owning refiner.
     *
     * @param result      instance where refined camera will be stored.
     * @param nDims       number of values per sample used in Levenberg-Marquardt fitting.
     * @param rowFiller   fills rows of sample matrix.
     * @param sampleSetup creates sample evaluators.
     * @return true if result improved, false otherwise.
     * @throws NotReadyException if refiner is not ready.
     * @throws LockedException   if refiner is locked.
     */
    boolean refine(final PinholeCamera result, final int nDims, final RowFiller rowFiller,
                   final Supplier<SampleResidual> sampleSetup)
            throws NotReadyException, LockedException {
        checkLocked();
        if (!refiner.isReady()) {
            throw new NotReadyException();
        }

        refiner.locked = true;
        try {
            final var initialEstimation = refiner.initialEstimation;
            if (refiner.listener != null) {
                refiner.listener.onRefineStart(refiner, initialEstimation);
            }

            final var improved = refinePowell(result);

            if (refiner.keepCovariance) {
                refiner.covariance = estimateCovarianceLevenbergMarquardt(improved ? result : initialEstimation,
                        currentWeight, nDims, rowFiller, sampleSetup);
            }

            if (refiner.listener != null) {
                refiner.listener.onRefineEnd(refiner, initialEstimation, result, improved);
            }

            return improved;
        } finally {
            refiner.locked = false;
        }
    }

    /**
     * Checks that the owning refiner is not locked.
     *
     * @throws LockedException if refiner is locked.
     */
    private void checkLocked() throws LockedException {
        if (refiner.isLocked()) {
            throw new LockedException();
        }
    }

    /**
     * Estimates covariance of camera parameters by using a Levenberg-Marquardt fitter.
     *
     * @param pinholeCamera camera to estimate covariance for. It is normalized by this method.
     * @param weight        weight of suggestions.
     * @param nDims         number of values per sample.
     * @param rowFiller     fills rows of sample matrix.
     * @param sampleSetup   creates sample evaluators.
     * @return estimated covariance, or null if estimation fails.
     */
    private Matrix estimateCovarianceLevenbergMarquardt(
            final PinholeCamera pinholeCamera, final double weight, final int nDims, final RowFiller rowFiller,
            final Supplier<SampleResidual> sampleSetup) {
        try {
            pinholeCamera.normalize();

            // output values to be fitted/optimized will contain residuals
            final var y = new double[refiner.numInliers];
            final var x = new Matrix(y.length, nDims);
            final var inliers = refiner.inliers;
            final var residuals = refiner.residuals;
            final var nSamples = inliers.length();
            var pos = 0;
            final var initParams = new double[REFINE_DIMS];
            refiner.cameraToParameters(pinholeCamera, initParams);

            final var suggestionResidual = refiner.hasSuggestions()
                    ? refiner.suggestionResidual(initParams, weight) : 0.0;
            for (var i = 0; i < nSamples; i++) {
                if (inliers.get(i)) {
                    // sample is inlier
                    rowFiller.fill(x, pos, i);
                    y[pos] = Math.pow(residuals[i], 2.0) + suggestionResidual;
                    pos++;
                }
            }

            final var evaluator = new LevenbergMarquardtMultiDimensionFunctionEvaluator() {

                private final SampleResidual sample = sampleSetup.get();

                private final PinholeCamera camera = new PinholeCamera();

                private final GradientEstimator gradientEstimator = new GradientEstimator(params -> {
                    refiner.parametersToCamera(params, camera);
                    return sample.residual(camera, params, weight);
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
                    sample.setSample(point);

                    refiner.parametersToCamera(params, camera);
                    final var y = sample.residual(camera, params, weight);
                    gradientEstimator.gradient(params, derivatives);

                    return y;
                }
            };

            final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                    refiner.getRefinementStandardDeviation());

            fitter.fit();

            // obtain covariance
            return fitter.getCovar();

        } catch (final WrongSizeException | CameraException | NotAvailableException | FittingException |
                com.irurueta.numerical.NotReadyException | RuntimeException ignore) {
            // estimation failed, so we return null
            return null;
        }
    }

    /**
     * Refines the initial estimation of the owning refiner by using Powell optimization while the weight of
     * suggestions is progressively increased. Nothing is refined if the refiner has no suggestions.
     *
     * @param result instance where refined camera will be stored. It is only modified if there is an improvement.
     * @return true if result improved, false otherwise.
     */
    private boolean refinePowell(final PinholeCamera result) {
        var improvedAtLeastOnce = false;
        currentWeight = minSuggestionWeight;

        if (refiner.hasSuggestions()) {
            try {
                // copy camera into a new instance
                refineCamera = new PinholeCamera(new Matrix(refiner.initialEstimation.getInternalMatrix()));
                refineCamera.normalize();

                final var startPoint = new double[REFINE_DIMS];
                final var listener = new RefinementMultiDimensionFunctionEvaluatorListener();
                final var optimizer = new PowellMultiOptimizer(listener, PowellMultiOptimizer.DEFAULT_TOLERANCE);

                boolean improved;
                do {
                    improved = refinementStepPowell(optimizer, listener, startPoint, currentWeight);

                    if (improved) {
                        // update result
                        result.setInternalMatrix(new Matrix(refineCamera.getInternalMatrix()));
                        improvedAtLeastOnce = true;
                    }

                    currentWeight += suggestionWeightStep;
                } while (currentWeight < maxSuggestionWeight && improved);

                return improvedAtLeastOnce;
            } catch (final GeometryException | NumericalException | AlgebraException e) {
                // refinement failed, so we return input value
                return improvedAtLeastOnce;
            }
        }
        return false;
    }

    /**
     * Executes one step of Powell optimization on the camera being refined, using a fixed weight of suggestions.
     *
     * @param optimizer  optimizer to be used.
     * @param listener   listener evaluating the function minimized by the optimizer.
     * @param startPoint array where the parameters of the camera being refined are stored to start the optimization.
     * @param weight     weight of suggestions.
     * @return true if residual decreased, false otherwise.
     * @throws GeometryException  if camera parameters cannot be obtained or set.
     * @throws NumericalException if optimization fails.
     */
    private boolean refinementStepPowell(
            final PowellMultiOptimizer optimizer, final RefinementMultiDimensionFunctionEvaluatorListener listener,
            final double[] startPoint, final double weight) throws GeometryException, NumericalException {

        listener.weight = weight;
        refiner.cameraToParameters(refineCamera, startPoint);
        final var initResidual = powellResidual.residual(refineCamera, startPoint, weight);

        optimizer.setStartPoint(startPoint);
        optimizer.minimize();

        final var resultParams = optimizer.getResult();
        refiner.parametersToCamera(resultParams, refineCamera);

        final var finalResidual = powellResidual.residual(refineCamera, resultParams, weight);

        return finalResidual < initResidual;
    }

    /**
     * Computes residual for Powell optimization.
     */
    @FunctionalInterface
    interface PowellResidual {
        /**
         * Computes residual.
         *
         * @param camera camera to be evaluated.
         * @param params camera parameters.
         * @param weight weight of suggestions.
         * @return residual.
         */
        double residual(PinholeCamera camera, double[] params, double weight);
    }

    /**
     * Sample being evaluated during Levenberg-Marquardt fitting.
     */
    interface SampleResidual {
        /**
         * Sets sample data (in the same layout used by the row filler).
         *
         * @param point sample data.
         */
        void setSample(double[] point);

        /**
         * Computes residual for current sample.
         *
         * @param camera camera to be evaluated.
         * @param params camera parameters.
         * @param weight weight of suggestions.
         * @return residual.
         */
        double residual(PinholeCamera camera, double[] params, double weight);
    }

    /**
     * Fills a row of the input matrix with the data of a sample.
     */
    @FunctionalInterface
    interface RowFiller {
        /**
         * Fills row.
         *
         * @param x      matrix to be filled.
         * @param row    row to be filled.
         * @param sample index of sample.
         */
        void fill(Matrix x, int row, int sample);
    }

    /**
     * Evaluates the residual of the camera being refined for Powell optimization.
     */
    private final class RefinementMultiDimensionFunctionEvaluatorListener
            implements MultiDimensionFunctionEvaluatorListener {
        /**
         * Weight of suggestions.
         */
        private double weight;

        /**
         * Constructor.
         */
        private RefinementMultiDimensionFunctionEvaluatorListener() {
            // no action needed
        }

        @Override
        public double evaluate(final double[] point) {
            refiner.parametersToCamera(point, refineCamera);
            return powellResidual.residual(refineCamera, point, weight);
        }
    }
}
