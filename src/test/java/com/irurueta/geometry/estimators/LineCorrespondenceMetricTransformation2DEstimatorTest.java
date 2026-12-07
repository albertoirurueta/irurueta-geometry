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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.MetricTransformation2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link LineCorrespondenceMetricTransformation2DEstimator}.
 * Randomized tests use a fixed seed so that results are reproducible and
 * tolerances, chosen according to the conditioning of the generated data, never
 * produce flaky failures.
 */
class LineCorrespondenceMetricTransformation2DEstimatorTest
        implements LineCorrespondenceMetricTransformation2DEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    private static final long SEED = 74L;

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
    private static final double MIN_OFFSET = -50.0;

    /**
     * Maximum offset (signed distance to origin) of random lines.
     */
    private static final double MAX_OFFSET = 50.0;

    /**
     * Minimum factor applied to output line parameters (to check that
     * the homogeneous scale of lines does not matter).
     */
    private static final double MIN_LINE_FACTOR = 0.1;

    /**
     * Maximum factor applied to output line parameters.
     */
    private static final double MAX_LINE_FACTOR = 10.0;

    /**
     * Angle margin, in radians, used to generate rotations close to ±π.
     */
    private static final double NEAR_PI_MARGIN = 1e-6;

    /**
     * Number of lines used in over-determined (LMSE) tests.
     */
    private static final int LMSE_LINES = 50;

    /**
     * Standard deviation of the noise added to normalized output line
     * parameters in the LMSE test.
     */
    private static final double NOISE_STD = 1e-7;

    /**
     * Relative error allowed for scale and absolute error, in radians, allowed
     * for rotation when exact data is used.
     * Data is double precision and lines are randomly oriented, so the linear
     * system keeps a moderate condition number: over 10000 random trials with 3
     * lines the worst relative scale error was ~6e-10 and the worst rotation
     * error ~1e-15 rad.
     */
    private static final double EXACT_ERROR = 1e-6;

    /**
     * Absolute error allowed for translation when exact data is used.
     * Translation magnitude is up to ~150 (worst error observed over 10000
     * random trials with 3 lines was ~3e-8).
     */
    private static final double EXACT_TRANSLATION_ERROR = 1e-4;

    /**
     * Relative error allowed for scale and absolute error, in radians, allowed
     * for rotation in the LMSE test with noisy data.
     * With {@link #LMSE_LINES} lines and noise of standard deviation
     * {@link #NOISE_STD}, the worst errors observed over 10000 random trials were
     * ~3e-5 (relative scale) and ~5e-6 rad (rotation).
     */
    private static final double NOISY_ERROR = 1e-3;

    /**
     * Absolute error allowed for translation in the LMSE test with noisy data
     * (worst error observed over 10000 random trials was ~1.3e-3).
     */
    private static final double NOISY_TRANSLATION_ERROR = 1e-2;

    /**
     * Point where concurrent lines meet.
     */
    private static final double CONCURRENT_POINT_X = 3.0;

    /**
     * Point where concurrent lines meet.
     */
    private static final double CONCURRENT_POINT_Y = -7.0;

    /**
     * Number of times the estimation start event has been notified.
     */
    private int estimateStart;

    /**
     * Number of times the estimation end event has been notified.
     */
    private int estimateEnd;

    /**
     * Called when estimation starts. Counts the event and checks that the
     * estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final LineCorrespondenceMetricTransformation2DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    /**
     * Called when estimation ends. Counts the event and checks that the
     * estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final LineCorrespondenceMetricTransformation2DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    /**
     * Checks the minimum size constant.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(3, LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
    }

    /**
     * Checks that every constructor sets the expected initial state.
     */
    @Test
    void constructor_whenVariousArguments_createsEstimatorWithExpectedState() {
        var estimator = new LineCorrespondenceMetricTransformation2DEstimator();
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());

        final var inputLines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
        final var outputLines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);

        estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());

        estimator = new LineCorrespondenceMetricTransformation2DEstimator(this);
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());

        estimator = new LineCorrespondenceMetricTransformation2DEstimator(this, inputLines, outputLines);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that constructors reject lists with too few or mismatched lines.
     */
    @Test
    void constructor_whenInvalidLines_throwsIllegalArgumentException() {
        final var lines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
        final var tooFew = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE - 1);
        final var more = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE + 1);

        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceMetricTransformation2DEstimator(tooFew, tooFew));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceMetricTransformation2DEstimator(lines, more));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceMetricTransformation2DEstimator(this, tooFew, tooFew));
        assertThrows(IllegalArgumentException.class,
                () -> new LineCorrespondenceMetricTransformation2DEstimator(this, more, lines));
    }

    /**
     * Checks that valid lines can be set and retrieved.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setLines_whenValid_getLinesReturnsSameValue() throws LockedException {
        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator();
        final var inputLines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
        final var outputLines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);

        estimator.setLines(inputLines, outputLines);

        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that setting too few or mismatched lines fails.
     */
    @Test
    void setLines_whenInvalidLines_throwsIllegalArgumentException() {
        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator();
        final var lines = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
        final var tooFew = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE - 1);
        final var more = createLines(LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE + 1);

        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(tooFew, tooFew));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(lines, more));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(more, lines));
        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that a listener can be set and retrieved.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that estimation fails when no lines have been provided.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
        assertThrows(NotReadyException.class, () -> estimator.estimate(new MetricTransformation2D()));
    }

    /**
     * Checks that a random metric transformation, with rotation angles across
     * (-π, π], is recovered from the minimum number of exact line
     * correspondences whose output lines have random sign and scale, and that
     * listener events are notified.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenMinimumLinesWithRandomSigns_returnsExpectedTransformation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        for (var t = 0; t < TIMES; t++) {
            final var theta = randomizer.nextDouble(-Math.PI, Math.PI);
            final var transformation = createTransformation(randomizer, theta);

            final var inputLines = createRandomLines(randomizer,
                    LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
            final var outputLines = transformLines(transformation, inputLines, randomizer);

            final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(this, inputLines,
                    outputLines);
            reset();

            final var result = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());
            assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that rotations whose angle is close to ±π (where the π ambiguity of
     * the doubled-angle rotation must be resolved by the sign of the scale) are
     * recovered.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenRotationNearPi_returnsExpectedTransformation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var angles = new double[]{Math.PI, Math.PI - NEAR_PI_MARGIN, -Math.PI + NEAR_PI_MARGIN,
                0.5 * Math.PI, -0.5 * Math.PI, 0.0};
        for (final var theta : angles) {
            final var transformation = createTransformation(randomizer, theta);
            final var inputLines = createRandomLines(randomizer,
                    LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
            final var outputLines = transformLines(transformation, inputLines, randomizer);

            final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);
            final var result = new MetricTransformation2D();
            estimator.estimate(result);

            assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that an LMSE solution close to the true transformation is found
     * when more lines than required are provided and output lines contain a
     * small amount of noise.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenOverDeterminedWithNoise_returnsApproximateTransformation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var noiseRandomizer = new GaussianRandomizer(random, 0.0, NOISE_STD);
        for (var t = 0; t < TIMES; t++) {
            final var theta = randomizer.nextDouble(-Math.PI, Math.PI);
            final var transformation = createTransformation(randomizer, theta);

            final var inputLines = createRandomLines(randomizer, LMSE_LINES);
            final var outputLines = new ArrayList<Line2D>();
            for (final var line : transformLines(transformation, inputLines, randomizer)) {
                line.normalize();
                outputLines.add(new Line2D(line.getA() + noiseRandomizer.nextDouble(),
                        line.getB() + noiseRandomizer.nextDouble(),
                        line.getC() + noiseRandomizer.nextDouble()));
            }

            final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);
            final var result = estimator.estimate();

            assertTransformation(transformation, result, NOISY_ERROR, NOISY_TRANSLATION_ERROR);
        }
    }

    /**
     * Checks that provided input and output lines are not modified (in
     * particular they are not normalized) by the estimation.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenLinesProvided_doesNotModifyLines() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var transformation = createTransformation(randomizer, randomizer.nextDouble(-Math.PI, Math.PI));
        final var inputLines = createRandomLines(randomizer,
                LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE);
        final var outputLines = transformLines(transformation, inputLines, randomizer);

        // un-normalize input lines
        final var scaledInputLines = new ArrayList<Line2D>();
        for (final var line : inputLines) {
            final var factor = randomizer.nextDouble(MIN_LINE_FACTOR, MAX_LINE_FACTOR);
            scaledInputLines.add(new Line2D(factor * line.getA(), factor * line.getB(), factor * line.getC()));
        }
        final var inputCopies = copy(scaledInputLines);
        final var outputCopies = copy(outputLines);

        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(scaledInputLines,
                outputLines);
        final var result = estimator.estimate();

        assertTransformation(transformation, result, EXACT_ERROR, EXACT_TRANSLATION_ERROR);
        assertUnchanged(inputCopies, scaledInputLines);
        assertUnchanged(outputCopies, outputLines);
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

        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that lines all passing through the same point are rejected as
     * degenerate, because the scale cannot be observed.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void estimate_whenConcurrentLines_throwsCoincidentLinesException() throws AlgebraException {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var point = new InhomogeneousPoint2D(CONCURRENT_POINT_X, CONCURRENT_POINT_Y);
        final var inputLines = new ArrayList<Line2D>();
        for (var i = 0; i < LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE + 1; i++) {
            final var angle = randomizer.nextDouble(-Math.PI, Math.PI);
            inputLines.add(new Line2D(point, new double[]{Math.cos(angle), Math.sin(angle)}));
        }
        final var transformation = createTransformation(randomizer, randomizer.nextDouble(-Math.PI, Math.PI));
        final var outputLines = transformLines(transformation, inputLines, randomizer);

        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that lines at infinity, which have no defined normal, are
     * rejected.
     */
    @Test
    void estimate_whenLineAtInfinity_throwsCoincidentLinesException() {
        final var inputLines = List.of(new Line2D(0.0, 0.0, 1.0), new Line2D(1.0, 0.0, 1.0),
                new Line2D(0.0, 1.0, 1.0));
        final var outputLines = List.of(new Line2D(1.0, 1.0, 1.0), new Line2D(1.0, 0.0, 1.0),
                new Line2D(0.0, 1.0, 1.0));

        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
    }

    /**
     * Checks that lines all passing through the origin are rejected as
     * concurrent.
     */
    @Test
    void estimate_whenLinesThroughOrigin_throwsCoincidentLinesException() {
        final var inputLines = List.of(new Line2D(1.0, 0.0, 0.0), new Line2D(0.0, 1.0, 0.0),
                new Line2D(1.0, 1.0, 0.0));
        final var outputLines = List.of(new Line2D(1.0, 0.0, 1.0), new Line2D(0.0, 1.0, 1.0),
                new Line2D(1.0, 1.0, 1.0));

        final var estimator = new LineCorrespondenceMetricTransformation2DEstimator(inputLines, outputLines);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
    }

    /**
     * Resets the counters of listener events.
     */
    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
    }

    /**
     * Checks that every setter and estimation method fails while the estimator
     * is locked.
     *
     * @param estimator estimator to be checked.
     */
    private void checkLocked(final LineCorrespondenceMetricTransformation2DEstimator estimator) {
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
     * Creates a random metric transformation with provided rotation angle.
     *
     * @param randomizer randomizer.
     * @param theta      rotation angle expressed in radians.
     * @return created transformation.
     */
    private static MetricTransformation2D createTransformation(final UniformRandomizer randomizer,
                                                               final double theta) {
        final var translation = new double[]{randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION),
                randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION)};
        final var scale = randomizer.nextDouble(MIN_SCALE, MAX_SCALE);
        return new MetricTransformation2D(new Rotation2D(theta), translation, scale);
    }

    /**
     * Transforms provided lines and multiplies the parameters of each resulting
     * line by a random factor with random sign.
     *
     * @param transformation transformation to be applied.
     * @param lines          lines to be transformed (not modified).
     * @param randomizer     randomizer.
     * @return transformed lines.
     * @throws AlgebraException if transformation fails.
     */
    private static List<Line2D> transformLines(final MetricTransformation2D transformation,
                                               final List<Line2D> lines, final UniformRandomizer randomizer)
            throws AlgebraException {
        final var result = new ArrayList<Line2D>();
        for (final var line : lines) {
            final var transformed = transformation.transformAndReturnNew(
                    new Line2D(line.getA(), line.getB(), line.getC()));
            final var sign = randomizer.nextBoolean() ? 1.0 : -1.0;
            final var factor = sign * randomizer.nextDouble(MIN_LINE_FACTOR, MAX_LINE_FACTOR);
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
     * Asserts that lines have exactly the same parameters and normalization
     * state as their expected copies.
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
     * @param error            relative error allowed for scale and absolute error,
     *                         in radians, allowed for rotation.
     * @param translationError absolute error allowed for translation.
     */
    private static void assertTransformation(final MetricTransformation2D expected,
                                             final MetricTransformation2D actual, final double error,
                                             final double translationError) {
        final var expectedTheta = expected.getRotation().getTheta();
        final var actualTheta = actual.getRotation().getTheta();
        final var angleDiff = Math.atan2(Math.sin(actualTheta - expectedTheta),
                Math.cos(actualTheta - expectedTheta));
        assertEquals(0.0, angleDiff, error);
        assertTrue(actualTheta > -Math.PI - error && actualTheta <= Math.PI + error);

        assertEquals(expected.getScale(), actual.getScale(), error * expected.getScale());
        assertTrue(actual.getScale() > 0.0);

        assertArrayEquals(expected.getTranslation(), actual.getTranslation(), translationError);
    }
}
