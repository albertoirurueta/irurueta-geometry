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
import com.irurueta.geometry.EuclideanTransformation2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.MetricTransformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.GradientEstimator;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.robust.InliersData;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * Refines a 2D metric transformation (x' = s * R * x + t) using line
 * correspondences.
 * This class takes into account an initial estimation, inlier line matches
 * and their residuals to find a solution that minimizes the error of inliers
 * in LMSE terms.
 * Refinement is done with Levenberg-Marquardt over the parameters
 * [scale, rotation angle, translation x, translation y] (the same parameters
 * used by {@link MetricTransformation2DRefiner}), minimizing for each inlier
 * the algebraic residual {@code 1 - |l' · T(l)|} on normalized lines (the same
 * residual used by {@link LineCorrespondenceAffineTransformation2DRefiner}).
 * Provided lines are never modified: refinement works on normalized copies.
 * If refinement fails numerically, the provided result is set to the initial
 * estimation and no improvement is reported.
 * Typically, a refiner is used by a robust estimator, however it can also be
 * useful in some other situations.
 * Instances of this class are not thread-safe: they are meant to be configured
 * and executed from a single thread for performance reasons.
 */
@SuppressWarnings("DuplicatedCode")
public class LineCorrespondenceMetricTransformation2DRefiner extends
        PairMatchesAndInliersDataRefiner<MetricTransformation2D, Line2D, Line2D> {

    /**
     * Default standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * It matches the default threshold of the robust estimators of line
     * correspondences (whose algebraic residuals are bounded in [0, 1]), since
     * residuals of found inliers are within the range of such threshold.
     */
    public static final double DEFAULT_REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Number of parameters being refined: scale, rotation angle and 2D
     * translation.
     */
    private static final int NUM_PARAMS = 2 + EuclideanTransformation2D.NUM_TRANSLATION_COORDS;

    /**
     * Position of scale within parameters array.
     */
    private static final int SCALE_POS = 0;

    /**
     * Position of rotation angle within parameters array.
     */
    private static final int THETA_POS = 1;

    /**
     * Position of translation within parameters array.
     */
    private static final int TRANSLATION_POS = 2;

    /**
     * Line to be reused when computing residuals.
     */
    private final Line2D residualTestLine = new Line2D();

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
     * Refinement standard deviation is set to
     * {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION}.
     */
    public LineCorrespondenceMetricTransformation2DRefiner() {
        // default values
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
     * @param samples1                    1st set of paired samples (input lines).
     * @param samples2                    2nd set of paired samples (output lines).
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    public LineCorrespondenceMetricTransformation2DRefiner(
            final MetricTransformation2D initialEstimation, final boolean keepCovariance,
            final BitSet inliers, final double[] residuals, final int numInliers,
            final List<Line2D> samples1, final List<Line2D> samples2, final double refinementStandardDeviation) {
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
     * @param samples1                    1st set of paired samples (input lines).
     * @param samples2                    2nd set of paired samples (output lines).
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    public LineCorrespondenceMetricTransformation2DRefiner(
            final MetricTransformation2D initialEstimation, final boolean keepCovariance,
            final InliersData inliersData, final List<Line2D> samples1, final List<Line2D> samples2,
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
     * By default, it is {@link #DEFAULT_REFINEMENT_STANDARD_DEVIATION}.
     *
     * @return standard deviation used for refinement.
     */
    public double getRefinementStandardDeviation() {
        return refinementStandardDeviation;
    }

    /**
     * Sets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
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
     * @throws RefinerException  never thrown by this implementation (numerical
     *                           failures fall back to the initial estimation), kept
     *                           for API compatibility.
     */
    @Override
    public MetricTransformation2D refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new MetricTransformation2D();
        refine(result);
        return result;
    }

    /**
     * Refines provided initial estimation.
     * This method always sets a value into provided result instance regardless
     * of the fact that error has actually improved in LMSE terms or not.
     * If refinement fails for any reason (fitting failure or any unchecked
     * exception), result is set to the initial estimation and false is
     * returned.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if result improves (error decreases) in LMSE terms respect
     * to initial estimation, false if no improvement has been achieved or
     * refinement failed.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if refiner is locked because refinement is
     *                           already in progress.
     * @throws RefinerException  never thrown by this implementation (numerical
     *                           failures fall back to the initial estimation), kept
     *                           for API compatibility.
     */
    @Override
    public boolean refine(final MetricTransformation2D result) throws NotReadyException, LockedException,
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

            var errorDecreased = false;
            try {
                errorDecreased = internalRefine(result);
            } catch (final WrongSizeException | FittingException | com.irurueta.numerical.NotReadyException
                           | RuntimeException e) {
                // refinement failed, so we return input value
                copy(initialEstimation, result);
            }

            if (listener != null) {
                listener.onRefineEnd(this, initialEstimation, result, errorDecreased);
            }

            return errorDecreased;
        } finally {
            locked = false;
        }
    }

    /**
     * Copies the parameters of a metric transformation into another one.
     *
     * @param source      transformation to copy from.
     * @param destination transformation where data is copied to.
     */
    private static void copy(final MetricTransformation2D source, final MetricTransformation2D destination) {
        destination.setScale(source.getScale());
        destination.getRotation().setTheta(source.getRotation().getTheta());
        System.arraycopy(source.getTranslation(), 0, destination.getTranslation(), 0,
                EuclideanTransformation2D.NUM_TRANSLATION_COORDS);
    }

    /**
     * Sets parameters being refined into provided transformation.
     *
     * @param params         parameters [scale, rotation angle, translation x,
     *                       translation y].
     * @param transformation transformation where parameters are set.
     */
    private static void setParams(final double[] params, final MetricTransformation2D transformation) {
        transformation.setScale(params[SCALE_POS]);
        transformation.getRotation().setTheta(params[THETA_POS]);
        System.arraycopy(params, TRANSLATION_POS, transformation.getTranslation(), 0,
                EuclideanTransformation2D.NUM_TRANSLATION_COORDS);
    }

    /**
     * Internally refines initial estimation using Levenberg-Marquardt.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if error decreased respect to initial estimation, false
     * otherwise.
     * @throws WrongSizeException                       if there are not enough inliers.
     * @throws FittingException                         if Levenberg-Marquardt fitting fails.
     * @throws com.irurueta.numerical.NotReadyException if fitter is not ready.
     */
    private boolean internalRefine(final MetricTransformation2D result) throws WrongSizeException,
            FittingException, com.irurueta.numerical.NotReadyException {
        // normalized copies of inlier lines, so that provided samples are not modified
        final var inputLines = new ArrayList<Line2D>(numInliers);
        final var outputLines = new ArrayList<Line2D>(numInliers);
        final var nSamples = inliers.length();
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                inputLines.add(normalizedCopy(samples1.get(i)));
                outputLines.add(normalizedCopy(samples2.get(i)));
            }
        }

        final var initialTotalResidual = totalResidual(initialEstimation, inputLines, outputLines);

        final var initParams = new double[NUM_PARAMS];
        initParams[SCALE_POS] = initialEstimation.getScale();
        initParams[THETA_POS] = initialEstimation.getRotation().getTheta();
        System.arraycopy(initialEstimation.getTranslation(), 0, initParams, TRANSLATION_POS,
                EuclideanTransformation2D.NUM_TRANSLATION_COORDS);

        // output values to be fitted/optimized are the residuals of each inlier, whose
        // ideal value is zero (the residuals of the initial estimation must not be used
        // as target, otherwise the fit is already at its minimum and nothing is refined)
        final var y = new double[numInliers];
        // input values contain the pair of matched lines to compute residuals
        final var nDims = 2 * Line2D.LINE_NUMBER_PARAMS;
        final var x = new Matrix(numInliers, nDims);
        var pos = 0;
        for (final var inputLine : inputLines) {
            final var outputLine = outputLines.get(pos);
            x.setElementAt(pos, 0, inputLine.getA());
            x.setElementAt(pos, 1, inputLine.getB());
            x.setElementAt(pos, 2, inputLine.getC());
            x.setElementAt(pos, 3, outputLine.getA());
            x.setElementAt(pos, 4, outputLine.getB());
            x.setElementAt(pos, 5, outputLine.getC());
            pos++;
        }

        final var evaluator = new LevenbergMarquardtMultiDimensionFunctionEvaluator() {

            /**
             * Input line being evaluated.
             */
            private final Line2D inputLine = new Line2D();

            /**
             * Output line being evaluated.
             */
            private final Line2D outputLine = new Line2D();

            /**
             * Transformation being evaluated.
             */
            private final MetricTransformation2D transformation = new MetricTransformation2D();

            /**
             * Numerical estimator of residual gradient respect to parameters.
             */
            private final GradientEstimator gradientEstimator = new GradientEstimator(params -> {
                setParams(params, transformation);
                return residual(transformation, inputLine, outputLine);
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
                inputLine.setParameters(point[0], point[1], point[2]);
                outputLine.setParameters(point[3], point[4], point[5]);

                setParams(params, transformation);

                final var residual = residual(transformation, inputLine, outputLine);
                gradientEstimator.gradient(params, derivatives);

                return residual;
            }
        };

        final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y,
                getRefinementStandardDeviation());

        fitter.fit();

        // obtain estimated params and update transformation
        setParams(fitter.getA(), result);

        if (keepCovariance) {
            // keep covariance
            covariance = fitter.getCovar();
        }

        final var finalTotalResidual = totalResidual(result, inputLines, outputLines);
        return finalTotalResidual < initialTotalResidual;
    }

    /**
     * Creates a normalized copy of provided line.
     *
     * @param line line to be copied.
     * @return normalized copy.
     */
    private static Line2D normalizedCopy(final Line2D line) {
        final var copy = new Line2D(line.getA(), line.getB(), line.getC());
        copy.normalize();
        return copy;
    }

    /**
     * Computes the algebraic residual between the metric transformation and a
     * pair of matched lines.
     * Both lines are normalized in place, hence they must be internal copies.
     *
     * @param transformation a transformation.
     * @param inputLine      input 2D line.
     * @param outputLine     output 2D line.
     * @return residual.
     */
    private double residual(final MetricTransformation2D transformation, final Line2D inputLine,
                            final Line2D outputLine) {
        transformation.transform(inputLine, residualTestLine);
        return 1.0 - Math.abs(outputLine.dotProduct(residualTestLine));
    }

    /**
     * Computes total residual among provided normalized inlier lines.
     *
     * @param transformation a transformation.
     * @param inputLines     normalized copies of input inlier lines.
     * @param outputLines    normalized copies of output inlier lines.
     * @return total residual.
     */
    private double totalResidual(final MetricTransformation2D transformation, final List<Line2D> inputLines,
                                 final List<Line2D> outputLines) {
        var result = 0.0;
        final var size = inputLines.size();
        for (var i = 0; i < size; i++) {
            result += residual(transformation, inputLines.get(i), outputLines.get(i));
        }
        return result;
    }
}
