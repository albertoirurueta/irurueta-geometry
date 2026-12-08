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
import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.EuclideanTransformation2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link LineCorrespondenceEuclideanTransformation2DEstimator}.
 * Randomized tests use a fixed seed so that results are reproducible.
 */
class LineCorrespondenceEuclideanTransformation2DEstimatorTest
        implements LineCorrespondenceEuclideanTransformation2DEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    private static final long SEED = 80L;

    /**
     * Number of times randomized tests are repeated.
     */
    private static final int TIMES = 100;

    /**
     * Minimum translation coordinate.
     */
    private static final double MIN_TRANSLATION = -100.0;

    /**
     * Maximum translation coordinate.
     */
    private static final double MAX_TRANSLATION = 100.0;

    /**
     * Minimum offset of random lines.
     */
    private static final double MIN_OFFSET = -50.0;

    /**
     * Maximum offset of random lines.
     */
    private static final double MAX_OFFSET = 50.0;

    /**
     * Number of lines used in over-determined tests.
     */
    private static final int LMSE_LINES = 50;

    /**
     * Standard deviation of the noise added to output line parameters.
     */
    private static final double NOISE_STD = 1e-7;

    /**
     * Angle margin, in radians, used to generate rotations close to ±π.
     */
    private static final double NEAR_PI_MARGIN = 1e-6;

    /**
     * Rotation error (radians) allowed with exact data.
     */
    private static final double EXACT_ERROR = 1e-6;

    /**
     * Translation error allowed with exact data.
     */
    private static final double EXACT_TRANSLATION_ERROR = 1e-4;

    /**
     * Rotation error (radians) allowed with noisy data.
     */
    private static final double NOISY_ERROR = 1e-3;

    /**
     * Translation error allowed with noisy data.
     */
    private static final double NOISY_TRANSLATION_ERROR = 1e-2;

    /**
     * Number of estimation start events received.
     */
    private int estimateStart;

    /**
     * Number of estimation end events received.
     */
    private int estimateEnd;

    /**
     * Called when estimation starts. Counts the event and checks that the estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final LineCorrespondenceEuclideanTransformation2DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    /**
     * Called when estimation ends. Counts the event and checks that the estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final LineCorrespondenceEuclideanTransformation2DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    /**
     * Checks the minimum size constant.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(3, LineCorrespondenceEuclideanTransformation2DEstimator.MINIMUM_SIZE);
    }

    /**
     * Checks that every constructor sets the expected initial state.
     */
    @Test
    void constructor_whenVariousArguments_createsEstimatorWithExpectedState() {
        var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator();
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());

        estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(this);
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());

        final var inputLines = createLines(3);
        final var outputLines = createLines(3);
        estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertNull(estimator.getListener());
        assertTrue(estimator.isReady());

        estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(this, inputLines, outputLines);
        assertSame(this, estimator.getListener());
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that constructors reject too few lines or lists of different size.
     */
    @Test
    void constructor_whenInvalidLines_throwsIllegalArgumentException() {
        final var two = createLines(2);
        final var three = createLines(3);
        final var four = createLines(4);

        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceEuclideanTransformation2DEstimator(two, two));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceEuclideanTransformation2DEstimator(three, four));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceEuclideanTransformation2DEstimator(this, two, two));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceEuclideanTransformation2DEstimator(this, four, three));
    }

    /**
     * Checks that valid lines can be set.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setLines_whenValid_getLinesReturnsSameValue() throws LockedException {
        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator();
        final var inputLines = createLines(4);
        final var outputLines = createLines(4);

        estimator.setLines(inputLines, outputLines);

        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that two lines (or lists of different size) are rejected when setting lines.
     */
    @Test
    void setLines_whenInvalidLines_throwsIllegalArgumentException() {
        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(createLines(2), createLines(2)));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(createLines(3), createLines(4)));
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that the listener can be set.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that estimation fails when not ready.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(this);

        assertFalse(estimator.isReady());
        assertThrows(NotReadyException.class, estimator::estimate);
        assertThrows(NotReadyException.class, () -> estimator.estimate(new EuclideanTransformation2D()));
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a transformation is exactly recovered from the minimum number of lines with random signs,
     * and that listener events are notified.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenMinimumLinesWithRandomSigns_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer, randomizer.nextDouble(-Math.PI, Math.PI));
            final var inputLines = createRandomLines(randomizer,
                    LineCorrespondenceEuclideanTransformation2DEstimator.MINIMUM_SIZE);
            final var outputLines = transformLines(transformation, inputLines, randomizer, true);

            final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(this, inputLines,
                    outputLines);
            estimateStart = 0;
            estimateEnd = 0;

            final var result = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());
            assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that outputs whose homogeneous parameters are all negated (lambda = -1) are handled.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenOutputLinesAreFlipped_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer, randomizer.nextDouble(-Math.PI, Math.PI));
            final var inputLines = createRandomLines(randomizer, 4);
            final var outputLines = new ArrayList<Line2D>();
            for (final var line : inputLines) {
                final var transformed = transformation.transformAndReturnNew(
                        new Line2D(line.getA(), line.getB(), line.getC()));
                outputLines.add(new Line2D(-transformed.getA(), -transformed.getB(), -transformed.getC()));
            }

            final var result = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines)
                    .estimate();

            assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that rotations close to ±π are recovered and the angle is within (-π, π].
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenRotationNearPi_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var angles = new double[]{Math.PI, Math.PI - NEAR_PI_MARGIN, -Math.PI + NEAR_PI_MARGIN,
                -Math.PI / 2.0, Math.PI / 2.0, 0.0};
        for (final var theta : angles) {
            for (var t = 0; t < TIMES; t++) {
                final var transformation = createTransformation(randomizer, theta);
                final var inputLines = createRandomLines(randomizer, 3);
                final var outputLines = transformLines(transformation, inputLines, randomizer, true);

                final var result = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines,
                        outputLines).estimate();

                assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
            }
        }
    }

    /**
     * Checks that an LMSE solution is found for over-determined noisy data.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenOverDeterminedWithNoise_returnsApproximateTransformation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var noise = new GaussianRandomizer(random, 0.0, NOISE_STD);
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer, randomizer.nextDouble(-Math.PI, Math.PI));
            final var inputLines = createRandomLines(randomizer, LMSE_LINES);
            final var exact = transformLines(transformation, inputLines, randomizer, false);
            final var outputLines = new ArrayList<Line2D>();
            for (final var line : exact) {
                // noise is added to parameters normalized so that (a, b) has unit norm
                final var norm = Math.hypot(line.getA(), line.getB());
                outputLines.add(new Line2D(line.getA() / norm + noise.nextDouble(),
                        line.getB() / norm + noise.nextDouble(), line.getC() / norm + noise.nextDouble()));
            }

            final var result = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines)
                    .estimate();

            assertTransformation(transformation, result, NOISY_ERROR, NOISY_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that provided lines are never modified.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenLinesProvided_doesNotModifyLines() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var transformation = createTransformation(randomizer, 0.7);
        final var inputLines = createRandomLines(randomizer, 5);
        final var outputLines = transformLines(transformation, inputLines, randomizer, true);
        final var inputCopy = copy(inputLines);
        final var outputCopy = copy(outputLines);

        new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines).estimate();

        assertUnchanged(inputCopy, inputLines);
        assertUnchanged(outputCopy, outputLines);
    }

    /**
     * Checks that parallel lines are rejected as degenerate.
     */
    @Test
    void estimate_whenParallelLines_throwsCoincidentLinesException() {
        final var inputLines = List.of(new Line2D(1.0, 2.0, 3.0), new Line2D(2.0, 4.0, -1.0),
                new Line2D(-1.0, -2.0, 7.0), new Line2D(1.0, 2.0, 10.0));
        final var outputLines = List.of(new Line2D(2.0, -1.0, 3.0), new Line2D(2.0, -1.0, 5.0),
                new Line2D(-2.0, 1.0, 2.0), new Line2D(4.0, -2.0, 1.0));

        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that concurrent lines are rejected as degenerate.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void estimate_whenConcurrentLines_throwsCoincidentLinesException() throws AlgebraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var point = new InhomogeneousPoint2D(3.0, -2.0);
        final var inputLines = new ArrayList<Line2D>();
        for (var i = 0; i < 4; i++) {
            final var angle = randomizer.nextDouble(-Math.PI, Math.PI);
            inputLines.add(new Line2D(point, new double[]{Math.cos(angle), Math.sin(angle)}));
        }
        final var transformation = createTransformation(randomizer, 0.4);
        final var outputLines = transformLines(transformation, inputLines, randomizer, true);

        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that lines at infinity are rejected.
     */
    @Test
    void estimate_whenLineAtInfinity_throwsCoincidentLinesException() {
        final var inputLines = List.of(new Line2D(0.0, 0.0, 1.0), new Line2D(1.0, 0.0, 1.0),
                new Line2D(0.0, 1.0, 1.0));
        final var outputLines = List.of(new Line2D(1.0, 1.0, 1.0), new Line2D(1.0, 0.0, 1.0),
                new Line2D(0.0, 1.0, 1.0));

        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
    }

    /**
     * Checks that lines all passing through the origin are rejected as concurrent.
     */
    @Test
    void estimate_whenLinesThroughOrigin_throwsCoincidentLinesException() {
        final var inputLines = List.of(new Line2D(1.0, 0.0, 0.0), new Line2D(0.0, 1.0, 0.0),
                new Line2D(1.0, 1.0, 0.0));
        final var outputLines = List.of(new Line2D(1.0, 0.0, 1.0), new Line2D(0.0, 1.0, 1.0),
                new Line2D(1.0, 1.0, 1.0));

        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
    }

    /**
     * Checks that the estimator is locked while listener callbacks are executed.
     *
     * @param estimator estimator to be checked.
     */
    private void checkLocked(final LineCorrespondenceEuclideanTransformation2DEstimator estimator) {
        assertTrue(estimator.isLocked());
        assertThrows(LockedException.class, () -> estimator.setLines(null, null));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
    }

    /**
     * Creates a list of arbitrary lines.
     *
     * @param size number of lines.
     * @return created lines.
     */
    private static List<Line2D> createLines(final int size) {
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < size; i++) {
            lines.add(new Line2D());
        }
        return lines;
    }

    /**
     * Creates random lines having random normal orientation and offset.
     *
     * @param randomizer randomizer.
     * @param size       number of lines.
     * @return created lines.
     */
    private static List<Line2D> createRandomLines(final UniformRandomizer randomizer, final int size) {
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < size; i++) {
            final var angle = randomizer.nextDouble(-Math.PI, Math.PI);
            final var offset = randomizer.nextDouble(MIN_OFFSET, MAX_OFFSET);
            lines.add(new Line2D(Math.cos(angle), Math.sin(angle), offset));
        }
        return lines;
    }

    /**
     * Creates a random Euclidean transformation with provided rotation angle.
     *
     * @param randomizer randomizer.
     * @param theta      rotation angle expressed in radians.
     * @return created transformation.
     */
    private static EuclideanTransformation2D createTransformation(final UniformRandomizer randomizer,
                                                                  final double theta) {
        final var translation = new double[]{randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION),
                randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION)};
        return new EuclideanTransformation2D(new Rotation2D(theta), translation);
    }

    /**
     * Transforms provided lines, optionally multiplying the parameters of each resulting line by a random
     * factor with random sign.
     *
     * @param transformation transformation to be applied.
     * @param lines          lines to be transformed (not modified).
     * @param randomizer     randomizer.
     * @param randomFactor   true to apply a random factor.
     * @return transformed lines.
     * @throws AlgebraException if transformation fails.
     */
    private static List<Line2D> transformLines(final EuclideanTransformation2D transformation,
                                               final List<Line2D> lines, final UniformRandomizer randomizer,
                                               final boolean randomFactor) throws AlgebraException {
        final var result = new ArrayList<Line2D>();
        for (final var line : lines) {
            final var transformed = transformation.transformAndReturnNew(
                    new Line2D(line.getA(), line.getB(), line.getC()));
            var factor = 1.0;
            if (randomFactor) {
                factor = (randomizer.nextBoolean() ? 1.0 : -1.0) * randomizer.nextDouble(0.1, 10.0);
            }
            result.add(new Line2D(factor * transformed.getA(), factor * transformed.getB(),
                    factor * transformed.getC()));
        }
        return result;
    }

    /**
     * Copies provided lines.
     *
     * @param lines lines to be copied.
     * @return copies.
     */
    private static List<Line2D> copy(final List<Line2D> lines) {
        final var result = new ArrayList<Line2D>();
        for (final var line : lines) {
            result.add(new Line2D(line.getA(), line.getB(), line.getC()));
        }
        return result;
    }

    /**
     * Asserts that lines have exactly the same parameters as their expected copies.
     *
     * @param expected expected lines.
     * @param actual   actual lines.
     */
    private static void assertUnchanged(final List<Line2D> expected, final List<Line2D> actual) {
        for (var i = 0; i < expected.size(); i++) {
            final var e = expected.get(i);
            final var a = actual.get(i);
            assertEquals(e.getA(), a.getA(), 0.0);
            assertEquals(e.getB(), a.getB(), 0.0);
            assertEquals(e.getC(), a.getC(), 0.0);
            assertEquals(e.isNormalized(), a.isNormalized());
        }
    }

    /**
     * Asserts that an estimated transformation matches the expected one.
     *
     * @param expected         expected transformation.
     * @param actual           estimated transformation.
     * @param error            absolute rotation error in radians.
     * @param translationError absolute error allowed for translation.
     */
    private static void assertTransformation(final EuclideanTransformation2D expected,
                                             final EuclideanTransformation2D actual, final double error,
                                             final double translationError) {
        final var expectedTheta = expected.getRotation().getTheta();
        final var actualTheta = actual.getRotation().getTheta();
        final var angleDiff = Math.atan2(Math.sin(actualTheta - expectedTheta),
                Math.cos(actualTheta - expectedTheta));
        assertEquals(0.0, angleDiff, error);
        assertTrue(actualTheta > -Math.PI - error && actualTheta <= Math.PI + error);

        assertArrayEquals(expected.getTranslation(), actual.getTranslation(), translationError);
    }
}
