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

import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PointCorrespondenceRotation2DEstimator}.
 */
class PointCorrespondenceRotation2DEstimatorTest implements PointCorrespondenceRotation2DEstimatorListener {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final double NOISE_ERROR = 1e-2;

    private static final int TIMES = 50;

    private int estimateStart;
    private int estimateEnd;

    @Override
    public void onEstimateStart(final PointCorrespondenceRotation2DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    @Override
    public void onEstimateEnd(final PointCorrespondenceRotation2DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(1, PointCorrespondenceRotation2DEstimator.MINIMUM_SIZE);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesEstimatorOrThrows() {
        var estimator = new PointCorrespondenceRotation2DEstimator();
        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());

        final var input = points(2);
        final var output = points(2);

        estimator = new PointCorrespondenceRotation2DEstimator(input, output);
        assertSame(input, estimator.getInputPoints());
        assertSame(output, estimator.getOutputPoints());
        assertTrue(estimator.isReady());
        assertThrows(IllegalArgumentException.class, () -> new PointCorrespondenceRotation2DEstimator(
                new ArrayList<>(), new ArrayList<>()));
        final var shorter = points(1);
        assertThrows(IllegalArgumentException.class,
                () -> new PointCorrespondenceRotation2DEstimator(input, shorter));

        estimator = new PointCorrespondenceRotation2DEstimator(this);
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());

        estimator = new PointCorrespondenceRotation2DEstimator(this, input, output);
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isReady());
        assertThrows(IllegalArgumentException.class,
                () -> new PointCorrespondenceRotation2DEstimator(this, input, shorter));
    }

    @Test
    void setPoints_whenInvalidSizes_throwsIllegalArgumentException() throws LockedException {
        final var estimator = new PointCorrespondenceRotation2DEstimator();
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPoints(new ArrayList<>(), new ArrayList<>()));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(points(2), points(3)));
        assertFalse(estimator.isReady());

        final var input = points(3);
        final var output = points(3);
        estimator.setPoints(input, output);
        assertSame(input, estimator.getInputPoints());
        assertSame(output, estimator.getOutputPoints());
        assertTrue(estimator.isReady());
    }

    @Test
    void setListener_whenValid_setsListener() throws LockedException {
        final var estimator = new PointCorrespondenceRotation2DEstimator();
        estimator.setListener(this);
        assertSame(this, estimator.getListener());
        estimator.setListener(null);
        assertFalse(estimator.isListenerAvailable());
    }

    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PointCorrespondenceRotation2DEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenExactData_returnsExactRotation() throws LockedException, NotReadyException,
            CoincidentPointsException {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var theta = randomizer.nextDouble(-Math.PI + 0.01, Math.PI - 0.01);
            final var rotation = new Rotation2D(theta);
            final var input = new ArrayList<Point2D>();
            final var output = new ArrayList<Point2D>();
            for (var i = 0; i < 10; i++) {
                final var p = new InhomogeneousPoint2D(randomizer.nextDouble(-100.0, 100.0),
                        randomizer.nextDouble(-100.0, 100.0));
                input.add(p);
                output.add(rotation.rotate(p));
            }

            estimateStart = 0;
            estimateEnd = 0;
            final var estimator = new PointCorrespondenceRotation2DEstimator(this, input, output);
            final var result = estimator.estimate();
            assertEquals(theta, result.getTheta(), ABSOLUTE_ERROR);
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());

            final var other = new Rotation2D();
            estimator.estimate(other);
            assertEquals(theta, other.getTheta(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void estimate_whenSinglePoint_returnsExactRotation() throws LockedException, NotReadyException,
            CoincidentPointsException {
        final var theta = 0.7;
        final var input = new ArrayList<Point2D>();
        input.add(new InhomogeneousPoint2D(3.0, -2.0));
        final var output = new ArrayList<Point2D>();
        output.add(new Rotation2D(theta).rotate(input.get(0)));

        final var result = new PointCorrespondenceRotation2DEstimator(input, output).estimate();
        assertEquals(theta, result.getTheta(), ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenAngleNearPi_returnsAngleNearPi() throws LockedException, NotReadyException,
            CoincidentPointsException {
        for (final var theta : new double[]{Math.PI - 1e-3, -Math.PI + 1e-3}) {
            final var rotation = new Rotation2D(theta);
            final var input = new ArrayList<Point2D>();
            final var output = new ArrayList<Point2D>();
            input.add(new InhomogeneousPoint2D(1.0, 2.0));
            input.add(new InhomogeneousPoint2D(-3.0, 5.0));
            for (final var p : new ArrayList<>(input)) {
                output.add(rotation.rotate(p));
            }

            final var result = new PointCorrespondenceRotation2DEstimator(input, output).estimate();
            assertEquals(theta, result.getTheta(), 1e-8);
        }
    }

    @Test
    void estimate_whenNoisyData_returnsApproximateRotation() throws LockedException, NotReadyException,
            CoincidentPointsException {
        final var randomizer = new UniformRandomizer();
        final var theta = 1.1;
        final var rotation = new Rotation2D(theta);
        final var input = new ArrayList<Point2D>();
        final var output = new ArrayList<Point2D>();
        for (var i = 0; i < 500; i++) {
            final var p = new InhomogeneousPoint2D(randomizer.nextDouble(-100.0, 100.0),
                    randomizer.nextDouble(-100.0, 100.0));
            input.add(p);
            final var q = rotation.rotate(p);
            output.add(new InhomogeneousPoint2D(q.getInhomX() + randomizer.nextDouble(-0.5, 0.5),
                    q.getInhomY() + randomizer.nextDouble(-0.5, 0.5)));
        }

        final var result = new PointCorrespondenceRotation2DEstimator(input, output).estimate();
        assertEquals(theta, result.getTheta(), NOISE_ERROR);
    }

    @Test
    void estimate_whenPointsAtOrigin_throwsCoincidentPointsException() {
        final var input = new ArrayList<Point2D>();
        final var output = new ArrayList<Point2D>();
        for (var i = 0; i < 3; i++) {
            input.add(new InhomogeneousPoint2D(0.0, 0.0));
            output.add(new InhomogeneousPoint2D(0.0, 0.0));
        }

        final var estimator = new PointCorrespondenceRotation2DEstimator(input, output);
        assertThrows(CoincidentPointsException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    private static List<Point2D> points(final int n) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            result.add(new InhomogeneousPoint2D(i + 1.0, i + 2.0));
        }
        return result;
    }

    private void checkLocked(final PointCorrespondenceRotation2DEstimator estimator) {
        assertTrue(estimator.isLocked());
        assertThrows(LockedException.class, () -> estimator.setPoints(points(2), points(2)));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, estimator::estimate);
    }
}
