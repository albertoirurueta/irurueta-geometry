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

import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.MetricTransformation2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.geometry.Transformation2D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PROSACLineCorrespondenceMetricTransformation2DRobustEstimator}.
 * Randomized tests use a fixed seed, so that results are reproducible.
 * Inliers are exact line correspondences (their residual is at round-off
 * level), whereas outliers are built explicitly far away from the true output
 * lines (their residual is checked to be at least {@link #MIN_OUTLIER_RESIDUAL},
 * i.e. three orders of magnitude above the default threshold), so that inliers
 * and outliers can never be confused and tests are not flaky.
 * The test class implements the estimator listener to count notified events
 * and check that the estimator is locked while estimating (as other tests of
 * this project do, since no mocking library is available).
 */
class PROSACLineCorrespondenceMetricTransformation2DRobustEstimatorTest implements LineCorrespondenceMetricTransformation2DRobustEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    private static final long SEED = 7405L;

    // last-ulp differences between interpreted and JIT compiled floating point code
    private static final double SEED_TOLERANCE = 1e-12;

    /**
     * Number of times randomized estimations are repeated.
     */
    private static final int TIMES = 10;

    /**
     * Number of line correspondences used in randomized estimations.
     */
    private static final int NUM_LINES = 100;

    /**
     * Percentage of outliers in randomized estimations.
     */
    private static final int PERCENTAGE_OUTLIER = 20;

    /**
     * Total percentage.
     */
    private static final int PERCENT = 100;

    /**
     * Minimum translation coordinate.
     * Translations and line offsets are kept moderate because the algebraic
     * residual {@code 1 - |l'·T(l)|} of normalized lines becomes less
     * discriminative as lines get far from the origin (their normalized
     * parameters tend to (0, 0, ±1)).
     */
    private static final double MIN_TRANSLATION = -10.0;

    /**
     * Maximum translation coordinate.
     */
    private static final double MAX_TRANSLATION = 10.0;

    /**
     * Minimum scale.
     */
    private static final double MIN_SCALE = 0.5;

    /**
     * Maximum scale.
     */
    private static final double MAX_SCALE = 2.0;

    /**
     * Minimum offset (signed distance to origin) of random lines.
     */
    private static final double MIN_OFFSET = -5.0;

    /**
     * Maximum offset (signed distance to origin) of random lines.
     */
    private static final double MAX_OFFSET = 5.0;

    /**
     * Minimum angle, in radians, that the normal of an outlier line is rotated
     * respect to its true output line.
     */
    private static final double MIN_OUTLIER_ANGLE = 0.5;

    /**
     * Maximum absolute offset of outlier lines (respect to their unit normal).
     * Outliers are kept close to the origin, so that their normalized
     * parameters clearly differ from those of true output lines regardless of
     * how far true output lines are from the origin.
     */
    private static final double MAX_OUTLIER_OFFSET = 1.0;

    /**
     * Minimum residual that every generated outlier has respect to the true
     * transformation. It is three orders of magnitude larger than the default
     * threshold (1e-6), so outliers are never accepted as inliers.
     */
    private static final double MIN_OUTLIER_RESIDUAL = 1e-3;

    /**
     * Relative error allowed for the estimated scale and absolute error, in
     * radians, allowed for the estimated rotation angle.
     * Inliers are exact and are randomly oriented, so the estimation from
     * them is well-conditioned and errors stay at round-off level (much
     * smaller than this value).
     */
    private static final double ERROR = 1e-6;

    /**
     * Absolute error allowed for the estimated translation, whose magnitude is
     * up to ~15 units (errors stay several orders of magnitude below this
     * value for exact, well-conditioned inliers).
     */
    private static final double TRANSLATION_ERROR = 1e-4;

    /**
     * Number of parameters of a metric 2D transformation (scale, rotation
     * angle and two translation coordinates), which is the size of the
     * covariance matrix.
     */
    private static final int NUM_PARAMS = 4;

    /**
     * Valid threshold to be set.
     */
    private static final double VALID_THRESHOLD = 0.5;

    /**
     * Valid progress delta to be set.
     */
    private static final float VALID_PROGRESS_DELTA = 0.5f;

    /**
     * Valid confidence to be set.
     */
    private static final double VALID_CONFIDENCE = 0.5;

    /**
     * Valid maximum number of iterations to be set.
     */
    private static final int VALID_MAX_ITERATIONS = 10;

    // seeded estimation checks
    private static final long SEED_CHECK_DATA_SEED = 7405L;

    private static final long SEED_CHECK_ESTIMATOR_SEED = 1234L;

    private static final int SEED_CHECK_SAMPLES = 200;

    private static final int SEED_CHECK_SENSITIVITY_RUNS = 5;

    private static final double SEED_CHECK_NOISE_STD = 1e-3;

    private static final double SEED_CHECK_THRESHOLD = 3e-3;

    /**
     * Number of events notified to the listener when estimation starts.
     */
    private int estimateStart;

    /**
     * Number of events notified to the listener when estimation ends.
     */
    private int estimateEnd;

    /**
     * Number of events notified to the listener when estimation iterates.
     */
    private int estimateNextIteration;

    /**
     * Number of events notified to the listener when estimation progress
     * changes.
     */
    private int estimateProgressChange;

    /**
     * Counts estimation start events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final LineCorrespondenceMetricTransformation2DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACLineCorrespondenceMetricTransformation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation end events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final LineCorrespondenceMetricTransformation2DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACLineCorrespondenceMetricTransformation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation iteration events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final LineCorrespondenceMetricTransformation2DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACLineCorrespondenceMetricTransformation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation progress events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final LineCorrespondenceMetricTransformation2DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACLineCorrespondenceMetricTransformation2DRobustEstimator) estimator);
    }

    /**
     * Checks that constants have their expected values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(3, LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE);
        assertEquals(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE, LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, LineCorrespondenceMetricTransformation2DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, LineCorrespondenceMetricTransformation2DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, LineCorrespondenceMetricTransformation2DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, LineCorrespondenceMetricTransformation2DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, LineCorrespondenceMetricTransformation2DRobustEstimator.MIN_ITERATIONS);
        assertTrue(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(RobustEstimatorMethod.PROMEDS, LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertEquals(1e-6, PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    /**
     * Checks that constructor with no arguments creates an estimator where default values are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenNoArguments_setsExpectedValues() {

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with lines creates an estimator where lines are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenLines_setsExpectedValues() {
        final var inputLines = createLines();
        final var outputLines = createLines();

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(inputLines, outputLines);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listener creates an estimator where listener is set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndLines creates an estimator where listener and lines are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndLines_setsExpectedValues() {
        final var inputLines = createLines();
        final var outputLines = createLines();

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, inputLines, outputLines);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with qualityScores creates an estimator where quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenQualityScores_setsExpectedValues() {
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(qualityScores);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with linesAndQualityScores creates an estimator where lines and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenLinesAndQualityScores_setsExpectedValues() {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(inputLines, outputLines, qualityScores);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndQualityScores creates an estimator where listener and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndQualityScores_setsExpectedValues() {
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, qualityScores);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerLinesAndQualityScores creates an estimator where listener, lines and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerLinesAndQualityScores_setsExpectedValues() {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, inputLines, outputLines, qualityScores);

        assertEquals(PROSACLineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumLines());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructors with lists of lines having different sizes or
     * less than the minimum number of lines throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenInvalidLines_throwsIllegalArgumentException() {
        final var lines = createLines();
        final var emptyLines = new ArrayList<Line2D>();

        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(emptyLines, emptyLines));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(lines, emptyLines));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, emptyLines, emptyLines));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, lines, emptyLines));
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(emptyLines, emptyLines, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(lines, emptyLines, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, emptyLines, emptyLines, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, lines, emptyLines, qualityScores));
    }

    /**
     * Checks that constructors with quality scores shorter than the minimum
     * size throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenQualityScoresTooShort_throwsIllegalArgumentException() {
        final var lines = createLines();
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(lines, lines, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(this, lines, lines, shortScores));
    }

    /**
     * Checks that a valid threshold is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setThreshold(VALID_THRESHOLD);

        assertEquals(VALID_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that setting a non-positive threshold throws an
     * IllegalArgumentException.
     */
    @Test
    void setThreshold_whenNotPositive_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that a valid progress delta is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setProgressDelta(VALID_PROGRESS_DELTA);

        assertEquals(VALID_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    /**
     * Checks that a progress delta out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks that a valid confidence is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setConfidence(VALID_CONFIDENCE);

        assertEquals(VALID_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a confidence out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks that a valid maximum number of iterations is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setMaxIterations(VALID_MAX_ITERATIONS);

        assertEquals(VALID_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a maximum number of iterations smaller than the minimum
     * throws an IllegalArgumentException.
     */
    @Test
    void setMaxIterations_whenLessThanMinimum_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that valid lists of lines are stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setLines_whenValid_updatesLines() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();
        final var inputLines = createLines();
        final var outputLines = createLines();

        estimator.setLines(inputLines, outputLines);

        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertEquals(false, estimator.isReady());
    }

    /**
     * Checks that lists of lines having different sizes or less than the
     * minimum number of lines throw an IllegalArgumentException.
     */
    @Test
    void setLines_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();
        final var lines = createLines();
        final var emptyLines = new ArrayList<Line2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(emptyLines, emptyLines));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(lines, emptyLines));
    }

    /**
     * Checks that result refinement flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setResultRefined_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setResultRefined(false);

        assertFalse(estimator.isResultRefined());
    }

    /**
     * Checks that covariance keeping flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setCovarianceKept(true);

        assertTrue(estimator.isCovarianceKept());
    }

    /**
     * Checks that the flag to compute and keep inliers is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepInliersEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setComputeAndKeepInliersEnabled(true);

        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that the flag to compute and keep residuals is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepResidualsEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        estimator.setComputeAndKeepResidualsEnabled(true);

        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that valid quality scores are stored and make the estimator
     * ready when lines are available.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setQualityScores_whenValid_updatesValueAndReadiness() throws LockedException {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(inputLines, outputLines);
        final var qualityScores = new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE];
        assertFalse(estimator.isReady());

        estimator.setQualityScores(qualityScores);

        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that quality scores shorter than the minimum size throw an
     * IllegalArgumentException.
     */
    @Test
    void setQualityScores_whenTooShort_throwsIllegalArgumentException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(shortScores));
    }

    /**
     * Checks that estimator is not ready when the number of quality scores
     * does not match the number of lines.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void isReady_whenQualityScoresSizeDiffersFromLines_returnsFalse() throws LockedException {
        final var inputLines = createLines();
        inputLines.add(new Line2D());
        final var outputLines = createLines();
        outputLines.add(new Line2D());
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(inputLines, outputLines);

        estimator.setQualityScores(new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE]);

        assertFalse(estimator.isReady());
    }

    /**
     * Checks that estimating without input data throws a NotReadyException.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks that, without refinement, the estimated transformation matches
     * the true one despite the outliers, and that every outlier is
     * discarded and inliers and residuals are kept.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenOutliersAndNoRefinement_returnsExpectedTransformationAndDiscardsOutliers() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(false);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            final var result = estimator.estimate();

            assertTransformation(data.transformation(), result);
            assertNull(estimator.getCovariance());
            final var inliersData = estimator.getInliersData();
            assertNotNull(inliersData);
            final var inliers = inliersData.getInliers();
            final var residuals = inliersData.getResiduals();
            for (var i = 0; i < NUM_LINES; i++) {
                final var isOutlier = data.outliers().contains(i);
                assertEquals(!isOutlier, inliers.get(i));
                if (isOutlier) {
                    assertTrue(residuals[i] >= MIN_OUTLIER_RESIDUAL);
                } else {
                    assertTrue(residuals[i] <= estimator.getThreshold());
                }
            }
            assertEquals(NUM_LINES - data.outliers().size(), inliersData.getNumInliers());
        }
    }

    /**
     * Checks that, with refinement and covariance kept, the estimated
     * transformation matches the true one and a covariance matrix of the
     * transformation parameters is available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceKept_returnsExpectedTransformationAndCovariance() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            final var result = estimator.estimate();

            assertTransformation(data.transformation(), result);
            assertNotNull(estimator.getInliersData());
            final var covariance = estimator.getCovariance();
            assertNotNull(covariance);
            assertEquals(NUM_PARAMS, covariance.getRows());
            assertEquals(NUM_PARAMS, covariance.getColumns());
        }
    }

    /**
     * Checks that, with refinement and without keeping covariance, the
     * estimated transformation matches the true one and no covariance is
     * available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceNotKept_returnsExpectedTransformationWithoutCovariance()
            throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(false);

            final var result = estimator.estimate();

            assertTransformation(data.transformation(), result);
            assertNotNull(estimator.getInliersData());
            assertNull(estimator.getCovariance());
        }
    }

    /**
     * Checks that estimation does not modify provided lines.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenCalled_doesNotModifyProvidedLines() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var inputParams = toParams(data.inputLines());
        final var outputParams = toParams(data.outputLines());
        final var estimator = createEstimator(data);

        estimator.estimate();

        assertEquals(inputParams, toParams(data.inputLines()));
        assertEquals(outputParams, toParams(data.outputLines()));
    }

    /**
     * Checks that listener is notified of estimation start and end, and that
     * the estimator is locked while estimating and unlocked afterwards.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenListenerProvided_notifiesEventsAndLocksEstimator() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var estimator = createEstimator(data);
        estimator.setListener(this);
        reset();

        final var result = estimator.estimate();

        assertTransformation(data.transformation(), result);
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimateNextIteration > 0);
        assertTrue(estimateProgressChange >= 0);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that the seed is null by default and that provided values are stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator();

        assertNull(estimator.getSeed());

        estimator.setSeed(1234L);

        assertEquals(1234L, estimator.getSeed());

        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that estimators having the same seed and data obtain exactly the same result,
     * and that repeating the estimation with the same estimator gives the same result too.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenSeeded_returnsSameResult() throws Exception {
        final var random = new Random(SEED_CHECK_DATA_SEED);
        final var transformation = new MetricTransformation2D(new Rotation2D(0.3), new double[]{10.0, -5.0}, 1.2);
        final var inputItems = new ArrayList<Line2D>(SEED_CHECK_SAMPLES);
        final var outputItems = new ArrayList<Line2D>(SEED_CHECK_SAMPLES);
        final var qualityScores = new double[SEED_CHECK_SAMPLES];
        for (var i = 0; i < SEED_CHECK_SAMPLES; i++) {
            final var outlier = i % 5 == 0;
            final var phi = (2.0 * random.nextDouble() - 1.0) * Math.PI;
            final var inputItem = new Line2D(Math.cos(phi), Math.sin(phi), random.nextDouble() * 10.0 - 5.0);
            final var expected = transformation.transformAndReturnNew(inputItem);
            expected.normalize();
            final var errorA = outlier ? (0.5 + 0.5 * random.nextDouble())
                    : SEED_CHECK_NOISE_STD * random.nextGaussian();
            final var errorB = outlier ? -(0.5 + 0.5 * random.nextDouble())
                    : SEED_CHECK_NOISE_STD * random.nextGaussian();
            final var errorC = outlier ? (0.5 + 0.5 * random.nextDouble())
                    : SEED_CHECK_NOISE_STD * random.nextGaussian();
            inputItems.add(inputItem);
            outputItems.add(new Line2D(expected.getA() + errorA, expected.getB() + errorB,
                    expected.getC() + errorC));
            // noisy scores: top ranked samples include outliers, so the sampled subsets matter
            qualityScores[i] = outlier ? 0.2 + 0.7 * random.nextDouble() : 0.5 + 0.5 * random.nextDouble();
        }

        // refinement normalizes provided samples in place, so they are normalized up front to make
        // every estimation see exactly the same data
        for (final var item : inputItems) {
            item.normalize();
        }
        for (final var item : outputItems) {
            item.normalize();
        }

        final var estimatorA = createSeededEstimator(
                inputItems, outputItems, qualityScores, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result1 = toParams(estimatorA.estimate());
        final var inliers1 = estimatorA.getInliersData().getInliers();
        final var result2 = toParams(estimatorA.estimate());
        final var inliers2 = estimatorA.getInliersData().getInliers();

        final var estimatorB = createSeededEstimator(
                inputItems, outputItems, qualityScores, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result3 = toParams(estimatorB.estimate());
        final var inliers3 = estimatorB.getInliersData().getInliers();

        assertArrayEquals(result1, result2, 0.0);
        assertArrayEquals(result1, result3, 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement the result depends on the sampled subsets, so different seeds must
        // (at least once) give a different result, proving that the seed reaches the sampler
        final var unrefined = toParams(createSeededEstimator(inputItems, outputItems, qualityScores,
                SEED_CHECK_ESTIMATOR_SEED, false).estimate());
        var anyDifferent = false;
        for (var k = 1; k <= SEED_CHECK_SENSITIVITY_RUNS; k++) {
            final var other = toParams(createSeededEstimator(inputItems, outputItems, qualityScores,
                    SEED_CHECK_ESTIMATOR_SEED + k, false).estimate());
            if (!Arrays.equals(unrefined, other)) {
                anyDifferent = true;
            }
        }
        assertTrue(anyDifferent);
    }

    private static PROSACLineCorrespondenceMetricTransformation2DRobustEstimator createSeededEstimator(
            final List<Line2D> inputItems, final List<Line2D> outputItems,
            final double[] qualityScores,
            final long seed, final boolean refined) throws LockedException {
        final var estimator = new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(
                inputItems, outputItems, qualityScores);
        estimator.setThreshold(SEED_CHECK_THRESHOLD);
        estimator.setSeed(seed);
        estimator.setResultRefined(refined);
        estimator.setComputeAndKeepInliersEnabled(true);
        return estimator;
    }

    private static double[] toParams(final Transformation2D result) {
        return result.asMatrix().getBuffer();
    }

    /**
     * Resets counters of listener events.
     */
    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
        estimateNextIteration = 0;
        estimateProgressChange = 0;
    }

    /**
     * Checks that every setter and the estimation method throw a
     * LockedException while provided estimator is estimating.
     *
     * @param estimator estimator being checked.
     */
    private void checkLocked(final PROSACLineCorrespondenceMetricTransformation2DRobustEstimator estimator) {
        assertTrue(estimator.isLocked());
        final var lines = createLines();
        assertThrows(LockedException.class, () -> estimator.setThreshold(VALID_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(VALID_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setConfidence(VALID_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(VALID_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setLines(lines, lines));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertThrows(LockedException.class,
                () -> estimator.setQualityScores(new double[LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE]));
        assertThrows(LockedException.class, estimator::estimate);
    }

    /**
     * Asserts that two transformations have exactly the same parameters.
     *
     * @param expected expected transformation.
     * @param actual   actual transformation.
     */
    private static void assertSameTransformation(
            final MetricTransformation2D expected, final MetricTransformation2D actual) {
        assertEquals(expected.getScale(), actual.getScale(), SEED_TOLERANCE);
        assertEquals(expected.getRotation().getTheta(), actual.getRotation().getTheta(), SEED_TOLERANCE);
        assertArrayEquals(expected.getTranslation(), actual.getTranslation(), SEED_TOLERANCE);
    }

    /**
     * Creates an estimator for provided data.
     *
     * @param data data to estimate a transformation from.
     * @return estimator ready to start the estimation.
     */
    private static PROSACLineCorrespondenceMetricTransformation2DRobustEstimator createEstimator(final TestData data) {
        final var qualityScores = new double[NUM_LINES];
        for (var i = 0; i < NUM_LINES; i++) {
            // quality scores are unrelated to inliers/outliers, so that
            // estimation must rely on residuals to discard outliers
            qualityScores[i] = 1.0 + (i % PERCENTAGE_OUTLIER);
        }
        return new PROSACLineCorrespondenceMetricTransformation2DRobustEstimator(data.inputLines(), data.outputLines(), qualityScores);
    }

    /**
     * Creates a list containing the minimum number of (empty) lines.
     *
     * @return list of lines.
     */
    private static List<Line2D> createLines() {
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < LineCorrespondenceMetricTransformation2DRobustEstimator.MINIMUM_SIZE; i++) {
            lines.add(new Line2D());
        }
        return lines;
    }

    /**
     * Generates a random metric transformation and random line
     * correspondences, {@link #PERCENTAGE_OUTLIER} percent of them being
     * outliers.
     *
     * @param random random generator.
     * @return generated data.
     */
    private static TestData generateData(final Random random) {
        final var theta = uniform(random, -Math.PI, Math.PI);
        final var scale = uniform(random, MIN_SCALE, MAX_SCALE);
        final var translation = new double[]{
                uniform(random, MIN_TRANSLATION, MAX_TRANSLATION),
                uniform(random, MIN_TRANSLATION, MAX_TRANSLATION)};
        final var transformation = new MetricTransformation2D(new Rotation2D(theta), translation, scale);

        final var inputLines = new ArrayList<Line2D>(NUM_LINES);
        final var outputLines = new ArrayList<Line2D>(NUM_LINES);
        final var outliers = new HashSet<Integer>();
        for (var i = 0; i < NUM_LINES; i++) {
            final var phi = uniform(random, -Math.PI, Math.PI);
            final var offset = uniform(random, MIN_OFFSET, MAX_OFFSET);
            final var inputLine = new Line2D(Math.cos(phi), Math.sin(phi), offset);
            final var expectedOutputLine = new Line2D();
            // a copy is transformed, since transformation normalizes input line
            transformation.transform(new Line2D(inputLine.getA(), inputLine.getB(), inputLine.getC()),
                    expectedOutputLine);

            inputLines.add(inputLine);
            if (random.nextInt(PERCENT) < PERCENTAGE_OUTLIER) {
                outputLines.add(createOutlier(random, expectedOutputLine));
                outliers.add(i);
            } else {
                outputLines.add(expectedOutputLine);
            }
        }

        return new TestData(transformation, inputLines, outputLines, outliers);
    }

    /**
     * Creates an outlier line far away from provided expected line: its normal
     * is rotated by an angle in [{@link #MIN_OUTLIER_ANGLE}, π - {@link #MIN_OUTLIER_ANGLE}]
     * and its offset is a random value in
     * [-{@link #MAX_OUTLIER_OFFSET}, {@link #MAX_OUTLIER_OFFSET}], and it is
     * regenerated until its residual is at least
     * {@link #MIN_OUTLIER_RESIDUAL}.
     *
     * @param random       random generator.
     * @param expectedLine true output line.
     * @return outlier line.
     */
    private static Line2D createOutlier(final Random random, final Line2D expectedLine) {
        final var norm = Math.sqrt(expectedLine.getA() * expectedLine.getA()
                + expectedLine.getB() * expectedLine.getB());
        final var a = expectedLine.getA() / norm;
        final var b = expectedLine.getB() / norm;
        Line2D outlier;
        do {
            final var angle = uniform(random, MIN_OUTLIER_ANGLE, Math.PI - MIN_OUTLIER_ANGLE);
            final var cosAngle = Math.cos(angle);
            final var sinAngle = Math.sin(angle);
            final var offset = uniform(random, -MAX_OUTLIER_OFFSET, MAX_OUTLIER_OFFSET);
            outlier = new Line2D(a * cosAngle - b * sinAngle, a * sinAngle + b * cosAngle, offset);
        } while (LineCorrespondenceMetricTransformation2DRobustEstimator.getResidual(expectedLine, outlier) < MIN_OUTLIER_RESIDUAL);
        return outlier;
    }

    /**
     * Asserts that estimated transformation matches expected one.
     *
     * @param expected expected transformation.
     * @param estimated estimated transformation.
     */
    private static void assertTransformation(
            final MetricTransformation2D expected, final MetricTransformation2D estimated) {
        assertEquals(expected.getScale(), estimated.getScale(), ERROR * expected.getScale());
        final var angleDiff = estimated.getRotation().getTheta() - expected.getRotation().getTheta();
        assertEquals(0.0, Math.atan2(Math.sin(angleDiff), Math.cos(angleDiff)), ERROR);
        final var expectedTranslation = expected.getTranslation();
        final var estimatedTranslation = estimated.getTranslation();
        assertEquals(expectedTranslation[0], estimatedTranslation[0], TRANSLATION_ERROR);
        assertEquals(expectedTranslation[1], estimatedTranslation[1], TRANSLATION_ERROR);
    }

    /**
     * Copies the parameters of provided lines, so that they can be compared
     * after estimation.
     *
     * @param lines lines to be copied.
     * @return list containing the parameters of each line.
     */
    private static List<List<Double>> toParams(final List<Line2D> lines) {
        final var result = new ArrayList<List<Double>>(lines.size());
        for (final var line : lines) {
            result.add(List.of(line.getA(), line.getB(), line.getC()));
        }
        return result;
    }

    /**
     * Generates a uniformly distributed random value.
     *
     * @param random random generator.
     * @param min    minimum value (inclusive).
     * @param max    maximum value (exclusive).
     * @return random value.
     */
    private static double uniform(final Random random, final double min, final double max) {
        return min + (max - min) * random.nextDouble();
    }

    /**
     * Randomly generated data for estimation tests.
     *
     * @param transformation true transformation.
     * @param inputLines     input lines.
     * @param outputLines    output lines (true transformed lines for inliers).
     * @param outliers       indices of the line correspondences that are outliers.
     */
    private record TestData(MetricTransformation2D transformation, List<Line2D> inputLines,
                            List<Line2D> outputLines, Set<Integer> outliers) {

        /**
         * Constructor making defensive copies of collections.
         *
         * @param transformation true transformation.
         * @param inputLines     input lines.
         * @param outputLines    output lines.
         * @param outliers       indices of outliers.
         */
        private TestData {
            inputLines = List.copyOf(inputLines);
            outputLines = List.copyOf(outputLines);
            outliers = Set.copyOf(outliers);
        }
    }
}
