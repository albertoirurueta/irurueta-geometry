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
import com.irurueta.geometry.refiners.LineCorrespondenceRotation2DRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best 2D rotation (about the origin)
 * for collections of matching 2D lines.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Residuals are computed algebraically as {@code 1 - |l'·R(l)|} on normalized lines, where {@code l} is an
 * input line, {@code l'} its matched output line and {@code R} the estimated rotation, so that a residual of 0
 * indicates equal lines (regardless of sign).
 * <p>
 * A minimum of {@link #MINIMUM_SIZE} line correspondence is required, provided the line does not pass through
 * the origin.
 * <p>
 * Provided lines are never modified.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and
 * executed from a single thread for performance reasons. The {@code locked} flag only
 * prevents changing settings while an estimation started from that same thread is in
 * progress; it does not provide any cross-thread visibility or synchronization.
 * <p>
 * Robust estimators of this hierarchy search for the best model among minimal samples picking the one with
 * the most support. Subclasses implement RANSAC (Fischler and Bolles, Random sample consensus, Communications
 * of the ACM 24(6), 1981), MSAC (Torr and Zisserman, MLESAC, Computer Vision and Image Understanding 78(1),
 * 2000), PROSAC (Chum and Matas, Matching with PROSAC, CVPR 2005), LMedS (least median of squares) and
 * PROMedS, by delegating to the robust estimators of irurueta-numerical. The mathematical details are
 * explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/estimators.html">Estimators</a>
 * (see also the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-fischler-bolles">bib-fischler-bolles</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-torr-zisserman-mlesac">bib-torr-zisserman-mlesac</a>
 * and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-chum-matas-prosac">bib-chum-matas-prosac</a>).
 */
public abstract class LineCorrespondenceRotation2DRobustEstimator extends Rotation2DRobustEstimator {

    /**
     * Minimum number of matched lines required to estimate a 2D
     * rotation.
     */
    public static final int MINIMUM_SIZE = LineCorrespondenceRotation2DEstimator.MINIMUM_SIZE;

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * List of lines to be used to estimate a 2D rotation.
     * Each line in the list of input lines must be matched with the
     * corresponding line in the list of output lines located at the same
     * position. Hence, both input lines and output lines must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Line2D> inputLines;

    /**
     * List of lines to be used to estimate a 2D rotation.
     * Each point in the list of output lines must be matched with the
     * corresponding line in the list of input lines located at the same
     * position. Hence, both input lines and output lines must have the
     * same size, and their size must be greater or equal than MINIMUM_SIZE.
     */
    protected List<Line2D> outputLines;

    /**
     * Constructor.
     */
    protected LineCorrespondenceRotation2DRobustEstimator() {
        super();
    }

    /**
     * Constructor with lists of lines to be used to estimate a 2D
     * rotation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines ot be used to estimate a 2D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected LineCorrespondenceRotation2DRobustEstimator(
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this();
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected LineCorrespondenceRotation2DRobustEstimator(
            final Rotation2DRobustEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor with listener and lists of lines to be used to estimate a
     * 2D rotation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines to be used to estimate a 2D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    protected LineCorrespondenceRotation2DRobustEstimator(
            final Rotation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        this(listener);
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Returns minimum number of matched lines required to start the
     * estimation, which is always {@link #MINIMUM_SIZE} (i.e. 1 lines), since
     * there is no weak minimum size for line correspondences.
     *
     * @return minimum number of matched lines required to start the estimation.
     */
    public int getMinimumLines() {
        return MINIMUM_SIZE;
    }

    /**
     * Returns list of input lines to be used to estimate a 2D
     * rotation.
     * Each line in the list of input lines must be matched with the
     * corresponding line in the list of output lines located at the same
     * position. Hence, both input lines and output lines must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of input lines to be used to estimate a 2D
     * rotation.
     */
    public List<Line2D> getInputLines() {
        return inputLines;
    }

    /**
     * Returns list of output lines to be used to estimate a 2D
     * rotation.
     * Each line in the list of output lines must be matched with the
     * corresponding line in the list of input lines located at the same
     * position. Hence, both input lines and output lines must have the same
     * size, and their size must be greater or equal than MINIMUM_SIZE.
     *
     * @return list of output lines to be used to estimate a 2D
     * rotation.
     */
    public List<Line2D> getOutputLines() {
        return outputLines;
    }

    /**
     * Sets lists of lines to be used to estimate a 2D rotation.
     * Lines in the list located at the same position are considered to be
     * matched. Hence, both lists must have the same size, and their size must
     * be greater or equal than MINIMUM_SIZE.
     *
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines to be used to estimate a 2D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     * @throws LockedException          if estimator is locked because a computation is
     *                                  already in progress.
     */
    public final void setLines(final List<Line2D> inputLines, final List<Line2D> outputLines) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetLines(inputLines, outputLines);
    }

    /**
     * Indicates if estimator is ready to start the 2D rotation
     * estimation.
     * This is true when input data (i.e. lists of matched lines) are provided
     * and a minimum of MINIMUM_SIZE lines are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputLines != null && outputLines != null && inputLines.size() == outputLines.size()
                && inputLines.size() >= MINIMUM_SIZE;
    }

    /**
     * Returns quality scores corresponding to each pair of matched lines.
     * The larger the score value the better the quality of the matching.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each pair of matched points.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each pair of matched lines.
     * The larger the score value the better the quality of the matching.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MINIMUM_SIZE (i.e. 3 samples).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate the
     *               best 2D rotation.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator();
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator();
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator();
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator();
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator();
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param inputLines  list of input lines to be used to estimate an
     *                    2D rotation.
     * @param outputLines list of output lines to be used to estimate an
     *                    2D rotation.
     * @param method      method of a robust estimator algorithm to estimate the
     *                    best 2D rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            case PROSAC ->
                    new PROSACLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            case PROMEDS ->
                    new PROMedSLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 2D rotation.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(listener);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(listener);
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator(listener);
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator(listener);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines to be used to estimate a 2D
     *                    rotation.
     * @param method      method of a robust estimator algorithm to estimate the best
     *                    2D rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      2D rotation.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator();
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator();
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator(qualityScores);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator();
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param inputLines    list of input lines to be used to estimate an
     *                      2D rotation.
     * @param outputLines   list of output lines to be used to estimate an
     *                      2D rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      2D rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator(
                    inputLines, outputLines, qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator(
                    inputLines, outputLines, qualityScores);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(inputLines, outputLines);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      2D rotation.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(listener);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(listener);
            case PROSAC ->
                    new PROSACLineCorrespondenceRotation2DRobustEstimator(listener, qualityScores);
            case PROMEDS ->
                    new PROMedSLineCorrespondenceRotation2DRobustEstimator(listener, qualityScores);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(listener);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using provided robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputLines    list of input lines to be used to estimate a 2D
     *                      rotation.
     * @param outputLines   list of output lines to be used to estimate a 2D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      2D rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case MSAC -> new MSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
            case PROSAC -> new PROSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines, qualityScores);
            case PROMEDS -> new PROMedSLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines, qualityScores);
            default -> new RANSACLineCorrespondenceRotation2DRobustEstimator(
                    listener, inputLines, outputLines);
        };
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param inputLines  list of input lines to be used to estimate an
     *                    2D rotation.
     * @param outputLines list of output lines to be used to estimate an
     *                    2D rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        return create(inputLines, outputLines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener    listener to be notified of events such as when estimation
     *                    starts, ends or its progress significantly changes.
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines to be used to estimate a 2D
     *                    rotation.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines) {
        return create(listener, inputLines, outputLines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param inputLines    list of input lines to be used to estimate a 2D
     *                      rotation.
     * @param outputLines   list of output lines to be used to estimate a 2D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores) {
        return create(inputLines, outputLines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      points.
     * @return an instance of 2D rotation estimator.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a 2D rotation estimator based on 2D line
     * correspondences and using default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param inputLines    list of input lines to be used to estimate a 2D
     *                      rotation.
     * @param outputLines   list of output lines to be used to estimate a 2D
     *                      rotation.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      lines.
     * @return an instance of 2D rotation estimator.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
     */
    public static LineCorrespondenceRotation2DRobustEstimator create(
            final Rotation2DRobustEstimatorListener listener,
            final List<Line2D> inputLines, final List<Line2D> outputLines, final double[] qualityScores) {
        return create(listener, inputLines, outputLines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Computes residual by comparing two lines algebraically by doing the
     * dot product of their parameters.
     * A residual of 0 indicates that dot product was 1 or -1 and lines were
     * equal.
     * A residual of 1 indicates that dot product was 0 and lines were
     * orthogonal.
     * If dot product was -1, then although their director vectors are opposed,
     * lines are considered equal, since sign changes are not taken into account.
     * Provided lines are not modified.
     *
     * @param line            originally sampled output line.
     * @param transformedLine estimated output line obtained after using
     *                        estimated rotation.
     * @return computed residual.
     */
    protected static double getResidual(final Line2D line, final Line2D transformedLine) {
        // lines are normalized on the fly (instead of calling Line2D#normalize)
        // so that provided instances are never modified
        final var a1 = line.getA();
        final var b1 = line.getB();
        final var c1 = line.getC();
        final var a2 = transformedLine.getA();
        final var b2 = transformedLine.getB();
        final var c2 = transformedLine.getC();
        final var norm1 = Math.sqrt(a1 * a1 + b1 * b1 + c1 * c1);
        final var norm2 = Math.sqrt(a2 * a2 + b2 * b2 + c2 * c2);

        final var dotProduct = Math.abs(a1 * a2 + b1 * b2 + c1 * c2) / (norm1 * norm2);
        return 1.0 - dotProduct;
    }

    /**
     * Attempts to refine provided solution if refinement is requested.
     * This method returns a refined solution of the same provided solution
     * if refinement is not requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this
     * method will also keep covariance of refined rotation. If
     * refinement fails, or covariance is not kept, covariance is reset to null,
     * so that a covariance of a previous estimation is never reported.
     *
     * @param rotation rotation estimated by a robust estimator
     *                       without refinement.
     * @return solution after refinement (if requested) or the provided
     * non-refined solution if not requested or refinement failed.
     */
    protected Rotation2D attemptRefine(final Rotation2D rotation) {
        if (refineResult) {
            try {
                final var refiner = new LineCorrespondenceRotation2DRefiner(rotation,
                        keepCovariance, getInliersData(), inputLines, outputLines,
                        getRefinementStandardDeviation());
                final var result = new Rotation2D();
                final var improved = refiner.refine(result);

                // keep covariance (when the error does not decrease, the fitted
                // parameters are those of the returned rotation, since
                // Levenberg-Marquardt never accepts a step increasing the error)
                covariance = keepCovariance ? refiner.getCovariance() : null;

                return improved ? result : rotation;
            } catch (final LockedException | NotReadyException | RefinerException | RuntimeException ignore) {
                // refinement failed, so we return input value, which has no
                // covariance (and any covariance of a previous estimation must
                // not be reported for it)
                covariance = null;
                return rotation;
            }
        } else {
            return rotation;
        }
    }

    /**
     * Internal method to set lists of lines to be used to estimate a 2D
     * rotation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputLines  list of input lines to be used to estimate a 2D
     *                    rotation.
     * @param outputLines list of output lines to be used to estimate a 2D
     *                    rotation.
     * @throws IllegalArgumentException if provided lists of lines don't have
     *                                  the same size or their size is smaller than MINIMUM_SIZE.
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

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<Rotation2D>,
            MSACRobustEstimatorListener<Rotation2D> {

        /**
         * Copy of the input line being evaluated, so that provided input lines
         * are not modified when they are transformed (transforming a line
         * normalizes it in place).
         */
        private final Line2D testInputLine = new Line2D();

        /**
         * Line to be reused when computing residuals.
         */
        private final Line2D testLine = new Line2D();

        /**
         * Input lines of each sample used to estimate preliminar solutions.
         */
        private final List<Line2D> sampleInputLines = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Output lines of each sample used to estimate preliminar solutions.
         */
        private final List<Line2D> sampleOutputLines = new ArrayList<>(MINIMUM_SIZE);

        /**
         * Non-robust estimator used to estimate preliminar solutions from
         * each sample. It works on normalized copies, so provided lines are
         * not modified.
         */
        private final LineCorrespondenceRotation2DEstimator nonRobustEstimator =
                new LineCorrespondenceRotation2DEstimator();

        /**
         * Constructor.
         */
        RobustListener() {
            // no action needed
        }

        @Override
        public int getTotalSamples() {
            return inputLines.size();
        }

        @Override
        public int getSubsetSize() {
            return MINIMUM_SIZE;
        }

        @Override
        public void estimatePreliminarSolutions(
                final int[] samplesIndices, final List<Rotation2D> solutions) {
            sampleInputLines.clear();
            sampleOutputLines.clear();
            for (final var index : samplesIndices) {
                sampleInputLines.add(inputLines.get(index));
                sampleOutputLines.add(outputLines.get(index));
            }

            try {
                nonRobustEstimator.setLines(sampleInputLines, sampleOutputLines);
                solutions.add(nonRobustEstimator.estimate());
            } catch (final CoincidentLinesException | LockedException | NotReadyException e) {
                // if lines are coincident, no solution is added
            }
        }

        @Override
        public double computeResidual(final Rotation2D currentEstimation, final int i) {
            final var inputLine = inputLines.get(i);
            final var outputLine = outputLines.get(i);

            // transform a copy of input line (rotating normalizes it in
            // place) and store result in testLine
            testInputLine.setParameters(inputLine.getA(), inputLine.getB(), inputLine.getC());
            currentEstimation.rotate(testInputLine, testLine);

            return getResidual(outputLine, testLine);
        }

        @Override
        public boolean isReady() {
            return LineCorrespondenceRotation2DRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<Rotation2D> estimator) {
            if (listener != null) {
                listener.onEstimateStart(
                        LineCorrespondenceRotation2DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<Rotation2D> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(
                        LineCorrespondenceRotation2DRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(
                final RobustEstimator<Rotation2D> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(
                        LineCorrespondenceRotation2DRobustEstimator.this,
                        iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(
                final RobustEstimator<Rotation2D> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(
                        LineCorrespondenceRotation2DRobustEstimator.this,
                        progress);
            }
        }

        @Override
        public double getThreshold() {
            return 0.0;
        }

        @Override
        public double[] getQualityScores() {
            return null;
        }
    }
}
