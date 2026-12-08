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
package com.irurueta.geometry.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.EuclideanTransformation2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Rotation2D;

import java.util.List;

/**
 * Estimator of a 2D Euclidean (rigid) transformation based on line correspondences.
 * A Euclidean transformation maps points as {@code x' = R*x + t}, where R is a 2D rotation and t a translation.
 * Hence, a line with unit normal n and offset d (i.e. {@code n·x + d = 0}) is mapped to a line having normal
 * {@code n' = ±R*n} and offset {@code d' = ±(d - (R*n)·t)}, where the sign is unknown for each correspondence
 * because lines are expressed in homogeneous coordinates.
 * A minimum of 3 matched 2D input/output lines is required for estimation, which must be neither all parallel nor
 * all concurrent (i.e. all passing through the same point). If more lines are provided an LMSE (Least Mean Squared
 * Error) solution will be found.
 * The estimation is done in closed form and decoupled: first the rotation is estimated modulo π by averaging the
 * doubled angle differences of line normals (which is invariant to the unknown sign of each line), and then, for
 * each of the two candidate rotations {@code θ} and {@code θ + π}, the translation is obtained by solving a linear
 * least-squares system. The candidate with the smallest residual is kept.
 * Provided lines are never modified.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread for
 * performance reasons.
 */
public class LineCorrespondenceEuclideanTransformation2DEstimator {

    /**
     * Minimum required number of matched lines.
     */
    public static final int MINIMUM_SIZE = 3;

    /**
     * 2D input lines.
     */
    private List<Line2D> inputLines;

    /**
     * 2D output lines.
     */
    private List<Line2D> outputLines;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    private LineCorrespondenceEuclideanTransformation2DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being
     * computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public LineCorrespondenceEuclideanTransformation2DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputLines  2D input lines.
     * @param outputLines 2D output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    public LineCorrespondenceEuclideanTransformation2DEstimator(
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts or ends.
     */
    public LineCorrespondenceEuclideanTransformation2DEstimator(
            final LineCorrespondenceEuclideanTransformation2DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts or ends.
     * @param inputLines  2D input lines.
     * @param outputLines 2D output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    public LineCorrespondenceEuclideanTransformation2DEstimator(
            final LineCorrespondenceEuclideanTransformation2DEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this.listener = listener;
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns list of input lines to be used to estimate a Euclidean 2D
     * transformation.
     * Each line in the list of input lines must be matched with the
     * corresponding line in the list of output lines located at the same
     * position. Hence, both lists must have the same size, and their size must
     * be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of input lines to be used to estimate a Euclidean 2D
     * transformation.
     */
    public List<Line2D> getInputLines() {
        return inputLines;
    }

    /**
     * Returns list of output lines to be used to estimate a Euclidean 2D
     * transformation.
     * Each line in the list of output lines must be matched with the
     * corresponding line in the list of input lines located at the same
     * position. Hence, both lists must have the same size, and their size must
     * be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of output lines to be used to estimate a Euclidean 2D
     * transformation.
     */
    public List<Line2D> getOutputLines() {
        return outputLines;
    }

    /**
     * Sets lists of lines to be used to estimate a Euclidean 2D transformation.
     * Lines in the lists located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @param inputLines  list of input lines to be used to estimate a Euclidean 2D
     *                    transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public void setLines(final List<Line2D> inputLines, final List<Line2D> outputLines) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public LineCorrespondenceEuclideanTransformation2DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or
     * ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final LineCorrespondenceEuclideanTransformation2DEstimatorListener listener)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for
     * retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being
     * computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates if estimator is ready to start the Euclidean 2D transformation
     * estimation.
     * This is true when input data (i.e. lists of matched lines) are provided
     * and a minimum of {@link #MINIMUM_SIZE} lines are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputLines != null && outputLines != null && inputLines.size() == outputLines.size()
                && inputLines.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a Euclidean 2D transformation using the lists of matched input
     * and output 2D lines.
     * A minimum of 3 matched lines, neither all parallel nor all concurrent, is
     * required. If more lines are provided an LMSE (Least Mean Squared Error)
     * solution will be found.
     *
     * @return estimated Euclidean 2D transformation.
     * @throws LockedException          if estimator is locked.
     * @throws NotReadyException        if not enough data has been provided.
     * @throws CoincidentLinesException raised if transformation cannot be
     *                                  estimated because of a degenerate line configuration (parallel or
     *                                  concurrent lines, lines at infinity) or numerical instabilities.
     */
    public EuclideanTransformation2D estimate() throws LockedException, NotReadyException, CoincidentLinesException {
        final var result = new EuclideanTransformation2D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a Euclidean 2D transformation using the lists of matched input
     * and output 2D lines.
     * A minimum of 3 matched lines, neither all parallel nor all concurrent, is
     * required. If more lines are provided an LMSE (Least Mean Squared Error)
     * solution will be found.
     *
     * @param result instance where result will be stored.
     * @throws LockedException          if estimator is locked.
     * @throws NotReadyException        if not enough data has been provided.
     * @throws CoincidentLinesException raised if transformation cannot be
     *                                  estimated because of a degenerate line configuration (parallel or
     *                                  concurrent lines, lines at infinity) or numerical instabilities.
     */
    public void estimate(final EuclideanTransformation2D result) throws LockedException, NotReadyException,
            CoincidentLinesException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;

            if (listener != null) {
                listener.onEstimateStart(this);
            }

            internalEstimate(result);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
        } catch (final AlgebraException e) {
            throw new CoincidentLinesException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Internal method to estimate the transformation without checking whether
     * the estimator is locked or ready.
     *
     * @param result instance where result will be stored.
     * @throws CoincidentLinesException if line configuration is degenerate.
     * @throws AlgebraException         if linear system cannot be solved due to
     *                                  numerical instabilities.
     */
    private void internalEstimate(final EuclideanTransformation2D result) throws CoincidentLinesException,
            AlgebraException {
        final var n = inputLines.size();

        // normalized copies of line parameters (provided lines are never modified)
        final var inputParams = new double[n][];
        final var outputParams = new double[n][];
        var sqrSumD = 0.0;
        for (var i = 0; i < n; i++) {
            inputParams[i] = LineEstimationHelper.normalizedParameters(inputLines.get(i));
            outputParams[i] = LineEstimationHelper.normalizedParameters(outputLines.get(i));
            sqrSumD += inputParams[i][2] * inputParams[i][2];
        }

        // rotation modulo π from the average of doubled angle differences
        final var theta = LineEstimationHelper.averageRotationAngle(inputParams, outputParams);

        // offsets are scaled by their RMS to improve conditioning
        final var rmsD = Math.sqrt(sqrSumD / n);
        if (rmsD == 0.0) {
            // all input lines pass through the origin, hence they are concurrent
            throw new CoincidentLinesException();
        }

        // rank check of [d/rms, -n]: it is rank deficient when all lines are parallel or concurrent
        final var check = new Matrix(n, 3);
        for (var i = 0; i < n; i++) {
            final var in = inputParams[i];
            check.setElementAt(i, 0, in[2] / rmsD);
            check.setElementAt(i, 1, -in[0]);
            check.setElementAt(i, 2, -in[1]);
        }
        final var decomposer = new SingularValueDecomposer(check);
        decomposer.decompose();
        if (decomposer.getNullity() > 0) {
            throw new CoincidentLinesException();
        }

        // the two candidates differ by π, which negates R*n_i and the orientation sign of each line
        final var first = solveTranslation(inputParams, outputParams, theta);
        final var second = solveTranslation(inputParams, outputParams, theta + Math.PI);

        final var best = first[2] <= second[2] ? first : second;
        var bestTheta = first[2] <= second[2] ? theta : theta + Math.PI;
        if (bestTheta > Math.PI) {
            // keep angle within (-π, π]
            bestTheta -= 2.0 * Math.PI;
        }
        if (!Double.isFinite(best[0]) || !Double.isFinite(best[1])) {
            throw new CoincidentLinesException();
        }

        result.setRotation(new Rotation2D(bestTheta));
        result.setTranslation(best[0], best[1]);
    }

    /**
     * Solves translation for a given rotation angle by least squares on equations
     * {@code -(R*n_i)·t = λ_i*d'_i - d_i}, where {@code λ_i = sign(n'_i·R*n_i)} orients each output line.
     *
     * @param inputParams  normalized input line parameters.
     * @param outputParams normalized output line parameters.
     * @param theta        rotation angle.
     * @return array containing translation x, translation y and sum of squared residuals.
     * @throws AlgebraException if linear system cannot be solved.
     */
    private static double[] solveTranslation(final double[][] inputParams, final double[][] outputParams,
                                             final double theta) throws AlgebraException {
        final var n = inputParams.length;
        final var cosTheta = Math.cos(theta);
        final var sinTheta = Math.sin(theta);
        final var a = new Matrix(n, 2);
        final var b = new double[n];
        for (var i = 0; i < n; i++) {
            final var in = inputParams[i];
            final var out = outputParams[i];
            final var rnx = cosTheta * in[0] - sinTheta * in[1];
            final var rny = sinTheta * in[0] + cosTheta * in[1];
            final var lambda = out[0] * rnx + out[1] * rny >= 0.0 ? 1.0 : -1.0;
            a.setElementAt(i, 0, -rnx);
            a.setElementAt(i, 1, -rny);
            b[i] = lambda * out[2] - in[2];
        }

        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        final var x = decomposer.solve(b);

        var residual = 0.0;
        for (var i = 0; i < n; i++) {
            final var r = a.getElementAt(i, 0) * x[0] + a.getElementAt(i, 1) * x[1] - b[i];
            residual += r * r;
        }
        return new double[]{x[0], x[1], residual};
    }

    /**
     * Internal method to set lists of lines to be used to estimate a Euclidean 2D
     * transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputLines  list of input lines to be used to estimate a Euclidean 2D
     *                    transformation.
     * @param outputLines list of output lines to be used to estimate a Euclidean
     *                    2D transformation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than {@link #MINIMUM_SIZE}.
     */
    private void internalSetLines(final List<Line2D> inputLines, final List<Line2D> outputLines) {
        if (inputLines.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        if (inputLines.size() != outputLines.size()) {
            throw new IllegalArgumentException();
        }
        this.inputLines = inputLines;
        this.outputLines = outputLines;
    }
}
