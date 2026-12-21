/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.Circle;
import com.irurueta.geometry.DualConicNotAvailableException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

class RANSACDualConicRobustEstimatorTest implements DualConicRobustEstimatorListener {

    private static final long SEED = 1234L;

    // last-ulp differences between interpreted and JIT compiled floating point code
    private static final double SEED_TOLERANCE = 1e-12;

    private static final int MIN_LINES = 500;
    private static final int MAX_LINES = 1000;

    private static final double MIN_RANDOM_POINT_VALUE = -1.0;
    private static final double MAX_RANDOM_POINT_VALUE = 1.0;

    private static final double STD_ERROR = 1.0;
    private static final int PERCENTAGE_OUTLIER = 20;

    private static final double THRESHOLD = 1e-7;
    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final int TIMES = 100;

    private int estimateStart;
    private int estimateEnd;
    private int estimateNextIteration;
    private int estimateProgressChange;

    @Override
    public void onEstimateStart(final DualConicRobustEstimator estimator) {
        estimateStart++;
        checkLocked((RANSACDualConicRobustEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final DualConicRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((RANSACDualConicRobustEstimator) estimator);
    }

    @Override
    public void onEstimateNextIteration(final DualConicRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((RANSACDualConicRobustEstimator) estimator);
    }

    @Override
    public void onEstimateProgressChange(final DualConicRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((RANSACDualConicRobustEstimator) estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(1e-7, RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, RANSACDualConicRobustEstimator.MIN_THRESHOLD, 0.0);
        assertEquals(5, RANSACDualConicRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, RANSACDualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, RANSACDualConicRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, RANSACDualConicRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, RANSACDualConicRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, RANSACDualConicRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, RANSACDualConicRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, RANSACDualConicRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, RANSACDualConicRobustEstimator.MIN_ITERATIONS);
        assertEquals(RobustEstimatorMethod.PROMEDS, RANSACDualConicRobustEstimator.DEFAULT_ROBUST_METHOD);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesStateOrThrowsIllegalArgumentException() {
        // test constructor without arguments
        var estimator = new RANSACDualConicRobustEstimator();

        // check correctness
        assertEquals(RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(DualConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getLines());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());

        // test constructor with lines
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < DualConicRobustEstimator.MINIMUM_SIZE; i++) {
            lines.add(new Line2D());
        }

        estimator = new RANSACDualConicRobustEstimator(lines);

        // check correctness
        assertEquals(RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(DualConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(lines, estimator.getLines());
        assertNull(estimator.getQualityScores());

        // Force IllegalArgumentException
        final var emptyLines = new ArrayList<Line2D>();
        assertThrows(IllegalArgumentException.class, () -> new RANSACDualConicRobustEstimator(emptyLines));

        // test constructor with listener
        final var listener = new DualConicRobustEstimatorListener() {

            @Override
            public void onEstimateStart(final DualConicRobustEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimateEnd(final DualConicRobustEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimateNextIteration(final DualConicRobustEstimator estimator, final int iteration) {
                // no action needed
            }

            @Override
            public void onEstimateProgressChange(final DualConicRobustEstimator estimator, final float progress) {
                // no action needed
            }
        };

        estimator = new RANSACDualConicRobustEstimator(listener);

        // check correctness
        assertEquals(RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(DualConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getLines());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());

        // test constructor with listener and points
        estimator = new RANSACDualConicRobustEstimator(listener, lines);

        // check correctness
        assertEquals(RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(DualConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(lines, estimator.getLines());
        assertTrue(estimator.isReady());
        assertNull(estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new RANSACDualConicRobustEstimator(listener, emptyLines));
    }

    @Test
    void setThreshold_whenValid_getThresholdReturnsSameValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertEquals(RANSACDualConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);

        // set new value
        estimator.setThreshold(0.5);

        // check correctness
        assertEquals(0.5, estimator.getThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    @Test
    void setListener_whenValid_getListenerReturnsSameListenerAndIsListenerAvailableReturnsTrue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());

        // set listener
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setProgressDelta_whenValid_getProgressDeltaReturnsSameValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertEquals(DualConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());

        // set new value
        estimator.setProgressDelta(0.5f);

        // check correctness
        assertEquals(0.5f, estimator.getProgressDelta(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    @Test
    void setConfidence_whenValid_getConfidenceReturnsSameValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertEquals(DualConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);

        // set new value
        estimator.setConfidence(0.5);

        // check correctness
        assertEquals(0.5, estimator.getConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    @Test
    void setMaxIterations_whenValid_getMaxIterationsReturnsSameValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertEquals(DualConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());

        // set new value
        estimator.setMaxIterations(1);

        // check correctness
        assertEquals(1, estimator.getMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    @Test
    void setLines_whenValid_getLinesReturnsSameValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertNull(estimator.getLines());
        assertFalse(estimator.isReady());

        // set new value
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < DualConicRobustEstimator.MINIMUM_SIZE; i++) {
            lines.add(new Line2D());
        }
        estimator.setLines(lines);

        // check correctness
        assertSame(lines, estimator.getLines());
        assertTrue(estimator.isReady());

        // clearing list makes instance not ready
        lines.clear();

        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        final var emptyLines = new ArrayList<Line2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(emptyLines));
    }

    @Test
    void setQualityScores_whenEstimatorIgnoresQualityScores_getQualityScoresReturnsNull() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        assertNull(estimator.getQualityScores());

        final var qualityScores = new double[DualConicRobustEstimator.MINIMUM_SIZE];
        estimator.setQualityScores(qualityScores);

        // check correctness
        assertNull(estimator.getQualityScores());
    }

    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new RANSACDualConicRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, estimator.getSeed());

        // reset to no seed
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    @Test
    void estimate_whenInputHasOutliers_returnsAccurateEstimate() throws LockedException, NotReadyException, RobustEstimatorException,
            DualConicNotAvailableException {

        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            // instantiate a random circle
            final var center = new HomogeneousPoint2D(
                    randomizer.nextDouble(MIN_RANDOM_POINT_VALUE, MAX_RANDOM_POINT_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_POINT_VALUE, MAX_RANDOM_POINT_VALUE), 1.0);
            final var radius = Math.abs(randomizer.nextDouble(MAX_RANDOM_POINT_VALUE / 2.0, MAX_RANDOM_POINT_VALUE));

            final var circle = new Circle(center, radius);
            final var conic = circle.toConic();
            final var dualConic = conic.getDualConic();

            // compute lines in the dual conic locus
            final var nLines = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var theta = (double) nLines / 360.0 * Math.PI / 180.0;
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var lines = new ArrayList<Line2D>();
            final var linesWithError = new ArrayList<Line2D>();
            final var directorVector = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            for (var i = 0; i < nLines; i++) {
                final var angle = theta * (double) i;
                final var point = new HomogeneousPoint2D(
                        center.getInhomX() + radius * Math.cos(angle),
                        center.getInhomY() + radius * Math.sin(angle), 1.0);
                directorVector[0] = point.getInhomX() - center.getInhomX();
                directorVector[1] = point.getInhomY() - center.getInhomY();

                final var line = new Line2D(point, directorVector);

                Line2D lineWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // point is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    lineWithError = new Line2D(line.getA() + errorA, line.getB() + errorB, line.getC());
                } else {
                    // inlier line
                    lineWithError = line;
                }

                lines.add(line);
                linesWithError.add(lineWithError);

                // check that point without error is within conic locus
                assertTrue(circle.isLocus(point, ABSOLUTE_ERROR));
                assertTrue(conic.isLocus(point, ABSOLUTE_ERROR));
                assertTrue(dualConic.isLocus(line, ABSOLUTE_ERROR));
            }

            final var estimator = new RANSACDualConicRobustEstimator(this, linesWithError);

            estimator.setThreshold(THRESHOLD);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var dualConic2 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by checking that all lines
            // are within the estimated conic locus
            for (final var l : lines) {
                assertTrue(dualConic2.isLocus(l, ABSOLUTE_ERROR));
            }
        }
    }

    @Test
    void estimate_whenSeeded_returnsSameResult() throws LockedException, NotReadyException, RobustEstimatorException,
            DualConicNotAvailableException {

        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            // instantiate a random circle
            final var center = new HomogeneousPoint2D(
                    randomizer.nextDouble(MIN_RANDOM_POINT_VALUE, MAX_RANDOM_POINT_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_POINT_VALUE, MAX_RANDOM_POINT_VALUE), 1.0);
            final var radius = Math.abs(randomizer.nextDouble(MAX_RANDOM_POINT_VALUE / 2.0, MAX_RANDOM_POINT_VALUE));

            final var circle = new Circle(center, radius);
            final var conic = circle.toConic();
            final var dualConic = conic.getDualConic();

            // compute lines in the dual conic locus
            final var nLines = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var theta = (double) nLines / 360.0 * Math.PI / 180.0;
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var lines = new ArrayList<Line2D>();
            final var linesWithError = new ArrayList<Line2D>();
            final var directorVector = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            for (var i = 0; i < nLines; i++) {
                final var angle = theta * (double) i;
                final var point = new HomogeneousPoint2D(
                        center.getInhomX() + radius * Math.cos(angle),
                        center.getInhomY() + radius * Math.sin(angle), 1.0);
                directorVector[0] = point.getInhomX() - center.getInhomX();
                directorVector[1] = point.getInhomY() - center.getInhomY();

                final var line = new Line2D(point, directorVector);

                Line2D lineWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // point is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    lineWithError = new Line2D(line.getA() + errorA, line.getB() + errorB, line.getC());
                } else {
                    // inlier line
                    lineWithError = line;
                }

                lines.add(line);
                linesWithError.add(lineWithError);

                // check that point without error is within conic locus
                assertTrue(circle.isLocus(point, ABSOLUTE_ERROR));
                assertTrue(conic.isLocus(point, ABSOLUTE_ERROR));
                assertTrue(dualConic.isLocus(line, ABSOLUTE_ERROR));
            }

            final var estimator1 = new RANSACDualConicRobustEstimator(this, linesWithError);
            estimator1.setThreshold(THRESHOLD);
            estimator1.setSeed(SEED);

            final var estimator2 = new RANSACDualConicRobustEstimator(this, linesWithError);
            estimator2.setThreshold(THRESHOLD);
            estimator2.setSeed(SEED);

            assertEquals(SEED, estimator1.getSeed());
            assertEquals(SEED, estimator2.getSeed());

            final var result1 = estimator1.estimate();
            final var result2 = estimator1.estimate();
            final var result3 = estimator2.estimate();

            assertArrayEquals(result1.asMatrix().getBuffer(),
                    result2.asMatrix().getBuffer(), SEED_TOLERANCE);
            assertArrayEquals(result1.asMatrix().getBuffer(),
                    result3.asMatrix().getBuffer(), SEED_TOLERANCE);
        }
    }

    private void reset() {
        estimateStart = estimateEnd = estimateNextIteration = estimateProgressChange = 0;
    }

    private static void checkLocked(final RANSACDualConicRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setThreshold(0.5));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.5f));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(5));
        assertThrows(LockedException.class, () -> estimator.setLines(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }
}
