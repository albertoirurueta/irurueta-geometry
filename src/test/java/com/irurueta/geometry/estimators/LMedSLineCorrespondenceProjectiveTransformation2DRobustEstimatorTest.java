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

import com.irurueta.algebra.*;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.algebra.Matrix;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest
        implements ProjectiveTransformation2DRobustEstimatorListener {

    private static final double MIN_RANDOM_VALUE = -1000.0;
    private static final double MAX_RANDOM_VALUE = 1000.0;

    private static final double ABSOLUTE_ERROR = 1e-5;

    private static final int MIN_LINES = 500;
    private static final int MAX_LINES = 1000;

    private static final double STOP_THRESHOLD = 1e-6;

    private static final double STD_ERROR = 100.0;

    private static final int PERCENTAGE_OUTLIER = 20;

    private static final int TIMES = 10;

    // seeded estimation checks
    private static final long SEED_CHECK_DATA_SEED = 7405L;

    private static final long SEED_CHECK_ESTIMATOR_SEED = 1234L;

    private static final int SEED_CHECK_SAMPLES = 200;

    private static final int SEED_CHECK_SENSITIVITY_RUNS = 5;

    private static final double SEED_CHECK_NOISE_STD = 1e-3;

    private static final double SEED_CHECK_STOP_THRESHOLD = 1e-9;

    private int estimateStart;
    private int estimateEnd;
    private int estimateNextIteration;
    private int estimateProgressChange;

    @Override
    public void onEstimateStart(final ProjectiveTransformation2DRobustEstimator estimator) {
        estimateStart++;
        testLocked((LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final ProjectiveTransformation2DRobustEstimator estimator) {
        estimateEnd++;
        testLocked((LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateNextIteration(
            final ProjectiveTransformation2DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        testLocked((LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateProgressChange(
            final ProjectiveTransformation2DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        testLocked((LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator) estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(1e-6,
                LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD, 0.0);
        assertEquals(0.0,
                LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.MIN_STOP_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesEstimatorOrThrows() {
        // test constructor without arguments
        var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        assertEquals(LMedSLineCorrespondenceAffineTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);
        assertEquals(LMedSLineCorrespondenceAffineTransformation2DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(LMedSLineCorrespondenceAffineTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertNull(estimator.getInliersData());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());

        // test constructor with lines
        final var inputLines = new ArrayList<Line2D>();
        final var outputLines = new ArrayList<Line2D>();
        for (var i = 0; i < LineCorrespondenceProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE; i++) {
            inputLines.add(new Line2D());
            outputLines.add(new Line2D());
        }

        estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(inputLines, outputLines);

        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertNull(estimator.getInliersData());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());

        // Force IllegalArgumentException
        final var linesEmpty = new ArrayList<Line2D>();
        // not enough lines
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(linesEmpty, linesEmpty));
        // different sizes
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(inputLines, linesEmpty));

        // test constructor with listener
        estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this);

        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertNull(estimator.getInliersData());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());

        // test constructor with listener and points
        estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this, inputLines,
                outputLines);

        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertNull(estimator.getInliersData());
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());

        // Force IllegalArgumentException
        // not enough points
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this, linesEmpty,
                        linesEmpty));
        // different sizes
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this, inputLines,
                        linesEmpty));
    }

    @Test
    void setStopThreshold_whenValidAndInvalid_getStopThresholdReturnsSameValueAndInvalidThrows() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);

        // set new value
        estimator.setStopThreshold(0.5);

        // check correctness
        assertEquals(0.5, estimator.getStopThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(0.0));
    }

    @Test
    void setConfidence_whenValidAndInvalid_getConfidenceReturnsSameValueAndInvalidThrows() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);

        // set new value
        estimator.setConfidence(0.5);

        // check correctness
        assertEquals(0.5, estimator.getConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    @Test
    void setMaxIterations_whenValidAndInvalid_getMaxIterationsReturnsSameValueAndInvalidThrows() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertEquals(LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());

        // set new value
        estimator.setMaxIterations(10);

        // check correctness
        assertEquals(10, estimator.getMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    @Test
    void setLines_whenValidAndInvalid_updatesLinesAndReadinessOrThrows() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default values
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertFalse(estimator.isReady());

        // set new value
        final var inputLines = new ArrayList<Line2D>();
        final var outputLines = new ArrayList<Line2D>();
        for (var i = 0; i < LineCorrespondenceProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE; i++) {
            inputLines.add(new Line2D());
            outputLines.add(new Line2D());
        }

        estimator.setLines(inputLines, outputLines);

        // check correctness
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());

        // Force IllegalArgumentException
        final var linesEmpty = new ArrayList<Line2D>();
        // not enough lines
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(linesEmpty, linesEmpty));
        // different sizes
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(linesEmpty, linesEmpty));
    }

    @Test
    void setListener_whenSet_getListenerReturnsSameValueAndListenerAvailable() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());

        // set new value
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setProgressDelta_whenValidAndInvalid_getProgressDeltaReturnsSameValueAndInvalidThrows() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertEquals(ProjectiveTransformation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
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
    void setResultRefined_whenToggled_isResultRefinedReturnsSameValue() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        assertTrue(estimator.isResultRefined());

        // set new value
        estimator.setResultRefined(false);

        // check correctness
        assertFalse(estimator.isResultRefined());
    }

    @Test
    void setCovarianceKept_whenToggled_isCovarianceKeptReturnsSameValue() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        assertFalse(estimator.isCovarianceKept());

        // set new value
        estimator.setCovarianceKept(true);

        // check correctness
        assertTrue(estimator.isCovarianceKept());
    }

    @Test
    void estimate_whenResultNotRefined_returnsEstimatedTransformation() throws LockedException, NotReadyException, RobustEstimatorException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            // create an affine transformation
            Matrix a;
            do {
                // ensure A matrix is invertible
                a = Matrix.createWithUniformRandomValues(
                        ProjectiveTransformation2D.INHOM_COORDS,
                        ProjectiveTransformation2D.INHOM_COORDS, -1.0, 1.0);
                final var norm = Utils.normF(a);
                // normalize T to increase accuracy
                a.multiplyByScalar(1.0 / norm);
            } while (Utils.rank(a) < ProjectiveTransformation2D.INHOM_COORDS);

            final var translation = new double[ProjectiveTransformation2D.INHOM_COORDS];
            final var randomizer = new UniformRandomizer();
            randomizer.fill(translation, -1.0, 1.0);

            final var transformation1 = new ProjectiveTransformation2D(a, translation);

            // generate random lines
            final var nLines = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var inputLines = new ArrayList<Line2D>();
            final var outputLines = new ArrayList<Line2D>();
            final var outputLinesWithError = new ArrayList<Line2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < nLines; i++) {
                final var inputLine = new Line2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                final var outputLine = transformation1.transformAndReturnNew(inputLine);
                final Line2D outputLineWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // line is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    final var errorC = errorRandomizer.nextDouble();
                    outputLineWithError = new Line2D(outputLine.getA() + errorA,
                            outputLine.getB() + errorB,
                            outputLine.getC() + errorC);
                } else {
                    // inlier line (without error)
                    outputLineWithError = outputLine;
                }

                inputLines.add(inputLine);
                outputLines.add(outputLine);
                outputLinesWithError.add(outputLineWithError);
            }

            final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this,
                    inputLines, outputLinesWithError);

            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var transformation2 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by transforming input lines
            // using estimated transformation (transformation2) and checking
            // that output lines are equal to the original output lines without
            // error
            var validLines = true;
            for (var i = 0; i < nLines; i++) {
                final var l1 = outputLines.get(i);
                final var l2 = transformation2.transformAndReturnNew(inputLines.get(i));
                l1.normalize();
                l2.normalize();
                if (Math.abs(LineCorrespondenceProjectiveTransformation2DRobustEstimator.getResidual(l1, l2))
                        > ABSOLUTE_ERROR) {
                    validLines = false;
                    break;
                }
                assertEquals(0.0,
                        LineCorrespondenceProjectiveTransformation2DRobustEstimator.getResidual(l1, l2),
                        ABSOLUTE_ERROR);
                if (!l1.equals(l2, ABSOLUTE_ERROR)) {
                    validLines = false;
                    break;
                }
                assertTrue(l1.equals(l2, ABSOLUTE_ERROR));
            }

            if (!validLines) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenResultRefined_returnsEstimatedTransformation() throws LockedException, NotReadyException, RobustEstimatorException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            // create an affine transformation
            Matrix a;
            do {
                // ensure A matrix is invertible
                a = Matrix.createWithUniformRandomValues(
                        ProjectiveTransformation2D.INHOM_COORDS,
                        ProjectiveTransformation2D.INHOM_COORDS, -1.0, 1.0);
                final var norm = Utils.normF(a);
                // normalize T to increase accuracy
                a.multiplyByScalar(1.0 / norm);
            } while (Utils.rank(a) < ProjectiveTransformation2D.INHOM_COORDS);

            final var translation = new double[ProjectiveTransformation2D.INHOM_COORDS];
            final var randomizer = new UniformRandomizer();
            randomizer.fill(translation, -1.0, 1.0);

            final var transformation1 = new ProjectiveTransformation2D(a, translation);

            // generate random lines
            final var nLines = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var inputLines = new ArrayList<Line2D>();
            final var outputLines = new ArrayList<Line2D>();
            final var outputLinesWithError = new ArrayList<Line2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < nLines; i++) {
                final var inputLine = new Line2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                final var outputLine = transformation1.transformAndReturnNew(inputLine);
                final Line2D outputLineWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // line is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    final var errorC = errorRandomizer.nextDouble();
                    outputLineWithError = new Line2D(outputLine.getA() + errorA,
                            outputLine.getB() + errorB,
                            outputLine.getC() + errorC);
                } else {
                    // inlier line (without error)
                    outputLineWithError = outputLine;
                }

                inputLines.add(inputLine);
                outputLines.add(outputLine);
                outputLinesWithError.add(outputLineWithError);
            }

            final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(this,
                    inputLines, outputLinesWithError);

            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var transformation2 = estimator.estimate();

            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            if (estimator.getCovariance() != null) {
                assertEquals(estimator.getCovariance().getRows(),
                        ProjectiveTransformation2D.HOM_COORDS * ProjectiveTransformation2D.HOM_COORDS);
                assertEquals(estimator.getCovariance().getColumns(),
                        ProjectiveTransformation2D.HOM_COORDS * ProjectiveTransformation2D.HOM_COORDS);
            }

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by transforming input lines
            // using estimated transformation (transformation2) and checking
            // that output lines are equal to the original output lines without
            // error
            var validLines = true;
            for (var i = 0; i < nLines; i++) {
                final var l1 = outputLines.get(i);
                final var l2 = transformation2.transformAndReturnNew(inputLines.get(i));
                l1.normalize();
                l2.normalize();
                if (Math.abs(LineCorrespondenceProjectiveTransformation2DRobustEstimator.getResidual(l1, l2))
                        > ABSOLUTE_ERROR) {
                    validLines = false;
                    break;
                }
                assertEquals(0.0,
                        LineCorrespondenceProjectiveTransformation2DRobustEstimator.getResidual(l1, l2),
                        ABSOLUTE_ERROR);
                if (!l1.equals(l2, ABSOLUTE_ERROR)) {
                    validLines = false;
                    break;
                }
                assertTrue(l1.equals(l2, ABSOLUTE_ERROR));
            }

            if (!validLines) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(1234L);

        // check correctness
        assertEquals(1234L, estimator.getSeed());

        // restore unseeded sampling
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    @Test
    void estimate_whenSeeded_returnsSameResult() throws Exception {
        final var random = new Random(SEED_CHECK_DATA_SEED);
        final var matrix = new Matrix(3, 3);
        matrix.fromArray(new double[]{1.1, 0.2, 0.5, -0.1, 0.9, -0.3, 0.001, -0.002, 1.0}, false);
        final var transformation = new ProjectiveTransformation2D(matrix);
        final var inputItems = new ArrayList<Line2D>(SEED_CHECK_SAMPLES);
        final var outputItems = new ArrayList<Line2D>(SEED_CHECK_SAMPLES);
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
                inputItems, outputItems, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result1 = toParams(estimatorA.estimate());
        final var inliers1 = estimatorA.getInliersData().getInliers();
        final var result2 = toParams(estimatorA.estimate());
        final var inliers2 = estimatorA.getInliersData().getInliers();

        final var estimatorB = createSeededEstimator(
                inputItems, outputItems, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result3 = toParams(estimatorB.estimate());
        final var inliers3 = estimatorB.getInliersData().getInliers();

        assertArrayEquals(result1, result2, 0.0);
        assertArrayEquals(result1, result3, 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement the result depends on the sampled subsets, so different seeds must
        // (at least once) give a different result, proving that the seed reaches the sampler
        final var unrefined = toParams(createSeededEstimator(inputItems, outputItems,
                SEED_CHECK_ESTIMATOR_SEED, false).estimate());
        var anyDifferent = false;
        for (var k = 1; k <= SEED_CHECK_SENSITIVITY_RUNS; k++) {
            final var other = toParams(createSeededEstimator(inputItems, outputItems,
                    SEED_CHECK_ESTIMATOR_SEED + k, false).estimate());
            if (!Arrays.equals(unrefined, other)) {
                anyDifferent = true;
            }
        }
        assertTrue(anyDifferent);
    }

    private static LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator createSeededEstimator(
            final List<Line2D> inputItems, final List<Line2D> outputItems,
            final long seed, final boolean refined) throws LockedException {
        final var estimator = new LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator(
                inputItems, outputItems);
        // the default stop threshold is so large that the first subset would always be accepted
        estimator.setStopThreshold(SEED_CHECK_STOP_THRESHOLD);
        estimator.setSeed(seed);
        estimator.setResultRefined(refined);
        return estimator;
    }

    private static double[] toParams(final Transformation2D result) {
        return result.asMatrix().getBuffer();
    }

    private void reset() {
        estimateStart = estimateEnd = estimateNextIteration = estimateProgressChange = 0;
    }

    private static void testLocked(final LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimator estimator) {
        final var lines = new ArrayList<Line2D>();
        assertThrows(LockedException.class, () -> estimator.setLines(lines, lines));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.01f));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setStopThreshold(0.5));
        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(10));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }
}
