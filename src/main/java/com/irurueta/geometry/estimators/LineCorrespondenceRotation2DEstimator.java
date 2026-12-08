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

import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Rotation2D;

import java.util.List;

/**
 * Estimator of a 2D rotation (around the origin) based on line correspondences.
 * A rotation maps a line with unit normal n and offset d (i.e. {@code n·x + d = 0}) to a line with normal
 * {@code n' = λ*R*n} and offset {@code d' = λ*d}, where {@code λ = ±1} is unknown for each correspondence because
 * lines are expressed in homogeneous coordinates.
 * A single line correspondence is enough ({@link #MINIMUM_SIZE}) as long as the line does not pass through the
 * origin: the angle is obtained modulo π by averaging doubled angle differences of normals (invariant to the sign
 * of each line), and the π ambiguity is resolved by choosing the candidate (θ or θ+π) minimizing the sum of
 * {@code (λ*d' - d)²}, where each λ is the sign of {@code n'·R*n}.
 * If all lines pass through the origin (all offsets are negligible) the π ambiguity cannot be resolved and a
 * {@link CoincidentLinesException} is raised.
 * Provided lines are never modified.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
public class LineCorrespondenceRotation2DEstimator {

    /**
     * Minimum required number of matched lines.
     */
    public static final int MINIMUM_SIZE = 1;

    /**
     * Relative tolerance used to decide whether the two candidate angles (θ and θ + π) can be told apart.
     * Both candidates explain line directions equally well, and only offsets distinguish them. When the
     * difference of their offset costs is below this fraction of the sum of both costs (which includes the case
     * where all offsets are zero), the configuration is degenerate. Comparing costs against each other, instead
     * of comparing offsets against an absolute threshold, makes the decision independent of the units of the
     * data.
     */
    private static final double RELATIVE_COST_TOLERANCE = 1e-10;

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
    private LineCorrespondenceRotation2DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public LineCorrespondenceRotation2DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputLines  2D input lines.
     * @param outputLines 2D output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public LineCorrespondenceRotation2DEstimator(final List<Line2D> inputLines, final List<Line2D> outputLines) {
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation starts or ends.
     */
    public LineCorrespondenceRotation2DEstimator(final LineCorrespondenceRotation2DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener    listener to be notified of events such as when estimation starts or ends.
     * @param inputLines  2D input lines.
     * @param outputLines 2D output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public LineCorrespondenceRotation2DEstimator(
            final LineCorrespondenceRotation2DEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this.listener = listener;
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns list of input lines to be used to estimate a 2D rotation.
     * Each input line is matched with the output line located at the same position.
     *
     * @return list of input lines.
     */
    public List<Line2D> getInputLines() {
        return inputLines;
    }

    /**
     * Returns list of output lines to be used to estimate a 2D rotation.
     * Each output line is matched with the input line located at the same position.
     *
     * @return list of output lines.
     */
    public List<Line2D> getOutputLines() {
        return outputLines;
    }

    /**
     * Sets lists of lines to be used to estimate a 2D rotation.
     * Lines located at the same position in both lists are considered to be matched.
     *
     * @param inputLines  list of input lines.
     * @param outputLines list of output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is already in progress.
     */
    public void setLines(final List<Line2D> inputLines, final List<Line2D> outputLines) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns listener to be notified of events such as when estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public LineCorrespondenceRotation2DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final LineCorrespondenceRotation2DEstimatorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates if estimator is ready to start the 2D rotation estimation.
     * This is true when lists of matched lines of the same size are provided and at least
     * {@link #MINIMUM_SIZE} lines are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputLines != null && outputLines != null && inputLines.size() == outputLines.size()
                && inputLines.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a 2D rotation using the lists of matched input and output 2D lines.
     * If more than one line is provided an LMSE solution is found.
     *
     * @return estimated 2D rotation.
     * @throws LockedException          if estimator is locked.
     * @throws NotReadyException        if not enough data has been provided.
     * @throws CoincidentLinesException if all lines pass through the origin (the π ambiguity cannot be resolved)
     *                                  or a line is located at infinity.
     */
    public Rotation2D estimate() throws LockedException, NotReadyException, CoincidentLinesException {
        final var result = new Rotation2D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a 2D rotation using the lists of matched input and output 2D lines.
     * If more than one line is provided an LMSE solution is found.
     *
     * @param result instance where result will be stored.
     * @throws LockedException          if estimator is locked.
     * @throws NotReadyException        if not enough data has been provided.
     * @throws CoincidentLinesException if all lines pass through the origin (the π ambiguity cannot be resolved)
     *                                  or a line is located at infinity.
     */
    public void estimate(final Rotation2D result) throws LockedException, NotReadyException,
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
        } finally {
            locked = false;
        }
    }

    /**
     * Internal method to estimate the rotation without checking whether the estimator is locked or ready.
     *
     * @param result instance where result will be stored.
     * @throws CoincidentLinesException if line configuration is degenerate.
     */
    private void internalEstimate(final Rotation2D result) throws CoincidentLinesException {
        final var n = inputLines.size();

        // normalized copies of line parameters (provided lines are never modified)
        final var inputParams = new double[n][];
        final var outputParams = new double[n][];
        for (var i = 0; i < n; i++) {
            inputParams[i] = LineEstimationHelper.normalizedParameters(inputLines.get(i));
            outputParams[i] = LineEstimationHelper.normalizedParameters(outputLines.get(i));
        }

        final var theta = LineEstimationHelper.averageRotationAngle(inputParams, outputParams);
        final var alternative = theta > 0.0 ? theta - Math.PI : theta + Math.PI;

        final var thetaCost = cost(theta, inputParams, outputParams);
        final var alternativeCost = cost(alternative, inputParams, outputParams);
        final var difference = Math.abs(alternativeCost - thetaCost);
        // NaN costs (e.g. lines containing NaN values) are also reported as degenerate
        if (Double.isNaN(difference) || difference <= RELATIVE_COST_TOLERANCE * (thetaCost + alternativeCost)) {
            // all lines pass through the origin, so θ and θ + π cannot be told apart
            throw new CoincidentLinesException();
        }

        result.setTheta(thetaCost <= alternativeCost ? theta : alternative);
    }

    /**
     * Computes the sum of squared offset residuals for a candidate angle.
     *
     * @param theta        candidate rotation angle in radians.
     * @param inputParams  normalized input line parameters.
     * @param outputParams normalized output line parameters.
     * @return sum of {@code (λ*d' - d)²}.
     */
    private static double cost(final double theta, final double[][] inputParams, final double[][] outputParams) {
        final var cosTheta = Math.cos(theta);
        final var sinTheta = Math.sin(theta);
        var sum = 0.0;
        for (var i = 0; i < inputParams.length; i++) {
            final var in = inputParams[i];
            final var out = outputParams[i];
            final var rnx = cosTheta * in[0] - sinTheta * in[1];
            final var rny = sinTheta * in[0] + cosTheta * in[1];
            final var lambda = out[0] * rnx + out[1] * rny >= 0.0 ? 1.0 : -1.0;
            final var diff = lambda * out[2] - in[2];
            sum += diff * diff;
        }
        return sum;
    }

    /**
     * Internal method to set lists of lines without checking whether estimator is locked.
     *
     * @param inputLines  list of input lines.
     * @param outputLines list of output lines.
     * @throws IllegalArgumentException if provided lists of lines don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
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
