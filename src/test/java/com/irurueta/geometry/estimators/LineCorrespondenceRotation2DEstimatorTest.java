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
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link LineCorrespondenceRotation2DEstimator}.
 * Randomized tests use a fixed seed so that results are reproducible.
 */
class LineCorrespondenceRotation2DEstimatorTest implements LineCorrespondenceRotation2DEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    private static final long SEED = 80L;

    /**
     * Number of times randomized tests are repeated.
     */
    private static final int TIMES = 100;

    /**
     * Number of lines used in over-determined tests.
     */
    private static final int MANY_LINES = 30;

    /**
     * Maximum absolute offset of random lines.
     */
    private static final double MAX_OFFSET = 50.0;

    /**
     * Absolute error, in radians, allowed with exact data.
     */
    private static final double EXACT_ERROR = 1e-9;

    /**
     * Absolute error, in radians, allowed with noisy data.
     */
    private static final double NOISY_ERROR = 1e-4;

    /**
     * Standard deviation of noise added to line parameters.
     */
    private static final double NOISE = 1e-6;

    /**
     * Number of start events received.
     */
    private int startCount;

    /**
     * Number of end events received.
     */
    private int endCount;

    /**
     * Locked state observed during the last start event.
     */
    private boolean lockedOnStart;

    @Override
    public void onEstimateStart(final LineCorrespondenceRotation2DEstimator estimator) {
        startCount++;
        lockedOnStart = estimator.isLocked();
    }

    @Override
    public void onEstimateEnd(final LineCorrespondenceRotation2DEstimator estimator) {
        endCount++;
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(1, LineCorrespondenceRotation2DEstimator.MINIMUM_SIZE);
    }

    @Test
    void constructor_whenDefault_createsNotReadyEstimator() {
        final var estimator = new LineCorrespondenceRotation2DEstimator();

        assertNull(estimator.getInputLines());
        assertNull(estimator.getOutputLines());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenLinesAndListener_setsValues() {
        final var in = new ArrayList<Line2D>();
        in.add(new Line2D(1.0, 0.0, 1.0));
        final var out = new ArrayList<Line2D>();
        out.add(new Line2D(0.0, 1.0, 1.0));

        final var e1 = new LineCorrespondenceRotation2DEstimator(in, out);
        assertSame(in, e1.getInputLines());
        assertSame(out, e1.getOutputLines());
        assertTrue(e1.isReady());

        final var e2 = new LineCorrespondenceRotation2DEstimator(this);
        assertSame(this, e2.getListener());
        assertTrue(e2.isListenerAvailable());
        assertFalse(e2.isReady());

        final var e3 = new LineCorrespondenceRotation2DEstimator(this, in, out);
        assertSame(this, e3.getListener());
        assertTrue(e3.isReady());
    }

    @Test
    void constructor_whenInvalidSizes_throwsIllegalArgumentException() {
        final var empty = new ArrayList<Line2D>();
        final var one = List.of(new Line2D(1.0, 0.0, 1.0));
        final var two = List.of(new Line2D(1.0, 0.0, 1.0), new Line2D(0.0, 1.0, 1.0));

        assertThrows(IllegalArgumentException.class, () -> new LineCorrespondenceRotation2DEstimator(empty, empty));
        assertThrows(IllegalArgumentException.class, () -> new LineCorrespondenceRotation2DEstimator(one, two));
        assertThrows(IllegalArgumentException.class, () -> new LineCorrespondenceRotation2DEstimator(this, two, one));
    }

    @Test
    void setLines_whenValid_setsLists() throws LockedException {
        final var estimator = new LineCorrespondenceRotation2DEstimator();
        final var in = List.of(new Line2D(1.0, 0.0, 1.0));
        final var out = List.of(new Line2D(0.0, 1.0, 1.0));

        estimator.setLines(in, out);

        assertSame(in, estimator.getInputLines());
        assertSame(out, estimator.getOutputLines());
        assertThrows(IllegalArgumentException.class, () -> estimator.setLines(in, new ArrayList<>()));
    }

    @Test
    void setListener_whenNotLocked_setsListener() throws LockedException {
        final var estimator = new LineCorrespondenceRotation2DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
    }

    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new LineCorrespondenceRotation2DEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    @Test
    void estimate_whenListenerSet_notifiesAndLocksDuringEstimation() throws Exception {
        final var estimator = new LineCorrespondenceRotation2DEstimator(this,
                List.of(new Line2D(1.0, 0.0, 2.0)), List.of(new Line2D(0.0, 1.0, 2.0)));
        startCount = 0;
        endCount = 0;

        final var result = estimator.estimate();

        assertEquals(1, startCount);
        assertEquals(1, endCount);
        assertTrue(lockedOnStart);
        assertFalse(estimator.isLocked());
        assertEquals(Math.PI / 2.0, result.getTheta(), EXACT_ERROR);
    }

    @Test
    void estimate_whenLocked_throwsLockedException() throws Exception {
        final var estimator = new LineCorrespondenceRotation2DEstimator();
        estimator.setLines(List.of(new Line2D(1.0, 0.0, 2.0)), List.of(new Line2D(0.0, 1.0, 2.0)));
        estimator.setListener(new LineCorrespondenceRotation2DEstimatorListener() {
            @Override
            public void onEstimateStart(final LineCorrespondenceRotation2DEstimator e) {
                assertThrows(LockedException.class, e::estimate);
                assertThrows(LockedException.class, () -> e.setListener(null));
                assertThrows(LockedException.class, () -> e.setLines(List.of(), List.of()));
            }

            @Override
            public void onEstimateEnd(final LineCorrespondenceRotation2DEstimator e) {
                // no action needed
            }
        });

        estimator.estimate();

        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenSingleLineWithOffset_resolvesPiAmbiguity() throws Exception {
        final var random = new Random(SEED);
        for (var i = 0; i < TIMES; i++) {
            final var theta = (random.nextDouble() * 2.0 - 1.0) * Math.PI;
            final var line = randomLine(random);

            final var estimator = new LineCorrespondenceRotation2DEstimator(
                    List.of(line), List.of(new Rotation2D(theta).rotate(line)));
            final var result = estimator.estimate();

            assertAngleEquals(theta, result.getTheta(), EXACT_ERROR);
        }
    }

    @Test
    void estimate_whenOutputLineSignFlipped_returnsSameRotation() throws Exception {
        final var random = new Random(SEED);
        for (var i = 0; i < TIMES; i++) {
            final var theta = (random.nextDouble() * 2.0 - 1.0) * Math.PI;
            final var inputs = new ArrayList<Line2D>();
            final var outputs = new ArrayList<Line2D>();
            for (var j = 0; j < 3; j++) {
                final var line = randomLine(random);
                final var out = new Rotation2D(theta).rotate(line);
                final var lambda = j % 2 == 0 ? -1.0 : 1.0;
                inputs.add(line);
                outputs.add(new Line2D(lambda * out.getA(), lambda * out.getB(), lambda * out.getC()));
            }

            final var result = new LineCorrespondenceRotation2DEstimator(inputs, outputs).estimate();

            assertAngleEquals(theta, result.getTheta(), EXACT_ERROR);
        }
    }

    @Test
    void estimate_whenManyNoisyLines_returnsApproximateRotation() throws Exception {
        final var random = new Random(SEED);
        for (var i = 0; i < TIMES; i++) {
            final var theta = (random.nextDouble() * 2.0 - 1.0) * Math.PI;
            final var rotation = new Rotation2D(theta);
            final var inputs = new ArrayList<Line2D>();
            final var outputs = new ArrayList<Line2D>();
            for (var j = 0; j < MANY_LINES; j++) {
                final var line = randomLine(random);
                final var out = rotation.rotate(line);
                inputs.add(line);
                outputs.add(new Line2D(out.getA() + random.nextGaussian() * NOISE,
                        out.getB() + random.nextGaussian() * NOISE, out.getC() + random.nextGaussian() * NOISE));
            }

            final var result = new LineCorrespondenceRotation2DEstimator(inputs, outputs).estimate();

            assertAngleEquals(theta, result.getTheta(), NOISY_ERROR);
        }
    }

    @Test
    void estimate_whenResultProvided_storesResultAndDoesNotModifyLines() throws Exception {
        final var line = new Line2D(3.0, 4.0, 10.0);
        final var out = new Rotation2D(0.3).rotate(line);
        final var inCopy = new double[]{line.getA(), line.getB(), line.getC()};
        final var outCopy = new double[]{out.getA(), out.getB(), out.getC()};
        final var estimator = new LineCorrespondenceRotation2DEstimator(List.of(line), List.of(out));
        final var result = new Rotation2D();

        estimator.estimate(result);

        assertEquals(0.3, result.getTheta(), EXACT_ERROR);
        assertEquals(inCopy[0], line.getA(), 0.0);
        assertEquals(inCopy[1], line.getB(), 0.0);
        assertEquals(inCopy[2], line.getC(), 0.0);
        assertEquals(outCopy[0], out.getA(), 0.0);
        assertEquals(outCopy[1], out.getB(), 0.0);
        assertEquals(outCopy[2], out.getC(), 0.0);
    }

    @Test
    void estimate_whenOffsetsAreVerySmallInDataUnits_returnsExpectedRotation() throws Exception {
        // same configuration expressed in very large units, so that offsets are tiny but still meaningful
        final var rotation = new Rotation2D(2.5);
        final var inputs = List.of(new Line2D(3.0, 4.0, 1e-12), new Line2D(-1.0, 2.0, -3e-12));
        final var outputs = List.of(rotation.rotate(inputs.get(0)), rotation.rotate(inputs.get(1)));

        final var result = new LineCorrespondenceRotation2DEstimator(inputs, outputs).estimate();

        assertAngleEquals(2.5, result.getTheta(), EXACT_ERROR);
    }

    @Test
    void estimate_whenLinesThroughOrigin_throwsCoincidentLinesException() {
        final var inputs = List.of(new Line2D(1.0, 0.0, 0.0), new Line2D(1.0, 1.0, 0.0));
        final var outputs = List.of(new Line2D(0.0, 1.0, 0.0), new Line2D(-1.0, 1.0, 0.0));
        final var estimator = new LineCorrespondenceRotation2DEstimator(inputs, outputs);

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenLineAtInfinity_throwsCoincidentLinesException() {
        final var estimator = new LineCorrespondenceRotation2DEstimator(
                List.of(new Line2D(0.0, 0.0, 1.0)), List.of(new Line2D(1.0, 0.0, 1.0)));

        assertThrows(CoincidentLinesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    private static Line2D randomLine(final Random random) {
        final var angle = random.nextDouble() * 2.0 * Math.PI;
        var offset = (random.nextDouble() * 2.0 - 1.0) * MAX_OFFSET;
        if (Math.abs(offset) < 1.0) {
            offset += 5.0;
        }
        return new Line2D(Math.cos(angle), Math.sin(angle), offset);
    }

    private static void assertAngleEquals(final double expected, final double actual, final double error) {
        var diff = Math.abs(expected - actual) % (2.0 * Math.PI);
        if (diff > Math.PI) {
            diff = 2.0 * Math.PI - diff;
        }
        assertEquals(0.0, diff, error);
    }
}
