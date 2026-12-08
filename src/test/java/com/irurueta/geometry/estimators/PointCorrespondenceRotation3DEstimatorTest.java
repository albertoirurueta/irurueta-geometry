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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PointCorrespondenceRotation3DEstimator}.
 * The test implements the estimator listener to count events and check that the estimator is locked while
 * they are notified.
 */
class PointCorrespondenceRotation3DEstimatorTest implements PointCorrespondenceRotation3DEstimatorListener {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final double NOISY_ABSOLUTE_ERROR = 5e-2;

    private static final double NOISE_STD = 1e-3;

    private static final long SEED = 123456L;

    private static final int MANY_POINTS = 50;

    private int estimateStart;

    private int estimateEnd;

    @Override
    public void onEstimateStart(final PointCorrespondenceRotation3DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    @Override
    public void onEstimateEnd(final PointCorrespondenceRotation3DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, PointCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
    }

    @Test
    void constructor_whenEmpty_hasDefaultValues() {
        final var estimator = new PointCorrespondenceRotation3DEstimator();

        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenPoints_setsPoints() {
        final var random = new Random(SEED);
        final var input = randomPoints(random, 2);
        final var output = randomPoints(random, 2);

        final var estimator = new PointCorrespondenceRotation3DEstimator(input, output);

        assertSame(input, estimator.getInputPoints());
        assertSame(output, estimator.getOutputPoints());
        assertNull(estimator.getListener());
        assertTrue(estimator.isReady());
    }

    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new PointCorrespondenceRotation3DEstimator(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenListenerAndPoints_setsAll() {
        final var random = new Random(SEED);
        final var input = randomPoints(random, 3);
        final var output = randomPoints(random, 3);

        final var estimator = new PointCorrespondenceRotation3DEstimator(this, input, output);

        assertSame(this, estimator.getListener());
        assertSame(input, estimator.getInputPoints());
        assertSame(output, estimator.getOutputPoints());
        assertTrue(estimator.isReady());
    }

    @Test
    void constructor_whenInvalidPoints_throwsIllegalArgumentException() {
        final var random = new Random(SEED);
        final var one = randomPoints(random, 1);
        final var two = randomPoints(random, 2);
        final var three = randomPoints(random, 3);

        assertThrows(IllegalArgumentException.class, () -> new PointCorrespondenceRotation3DEstimator(one, one));
        assertThrows(IllegalArgumentException.class, () -> new PointCorrespondenceRotation3DEstimator(two, three));
        assertThrows(IllegalArgumentException.class,
                () -> new PointCorrespondenceRotation3DEstimator(this, one, one));
        assertThrows(IllegalArgumentException.class,
                () -> new PointCorrespondenceRotation3DEstimator(this, three, two));
    }

    @Test
    void setPoints_whenValidAndInvalid_setsPointsOrThrows() throws Exception {
        final var random = new Random(SEED);
        final var estimator = new PointCorrespondenceRotation3DEstimator();
        final var input = randomPoints(random, 4);
        final var output = randomPoints(random, 4);

        estimator.setPoints(input, output);

        assertSame(input, estimator.getInputPoints());
        assertSame(output, estimator.getOutputPoints());
        assertTrue(estimator.isReady());

        final var one = randomPoints(random, 1);
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(one, one));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(input, one));
    }

    @Test
    void setListener_whenNotLocked_setsListener() throws Exception {
        final var estimator = new PointCorrespondenceRotation3DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PointCorrespondenceRotation3DEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
        assertThrows(NotReadyException.class, () -> estimator.estimate(new MatrixRotation3D()));
    }

    @Test
    void estimate_whenTwoExactPoints_recoversRotation() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, 2);
        final var output = rotate(rotation, input);

        final var estimator = new PointCorrespondenceRotation3DEstimator(input, output);
        final var result = estimator.estimate();

        assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.det(result.asInhomogeneousMatrix()), ABSOLUTE_ERROR);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenManyExactPoints_recoversRotation() throws Exception {
        final var random = new Random(SEED);
        for (var i = 0; i < 20; i++) {
            final var rotation = randomRotation(random);
            final var input = randomPoints(random, MANY_POINTS);
            final var output = rotate(rotation, input);

            final var estimator = new PointCorrespondenceRotation3DEstimator(this, input, output);
            final var result = estimator.estimate();

            assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
        }
        assertEquals(20, estimateStart);
        assertEquals(20, estimateEnd);
    }

    @Test
    void estimate_whenNoisyPoints_approximatesRotation() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, MANY_POINTS);
        final var output = rotate(rotation, input);
        for (final var p : output) {
            p.setInhomogeneousCoordinates(p.getInhomX() + random.nextGaussian() * NOISE_STD,
                    p.getInhomY() + random.nextGaussian() * NOISE_STD,
                    p.getInhomZ() + random.nextGaussian() * NOISE_STD);
        }

        final var result = new PointCorrespondenceRotation3DEstimator(input, output).estimate();

        assertRotationsEqual(rotation, result, NOISY_ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.det(result.asInhomogeneousMatrix()), ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenPlanarPointsMappedByReflection_returnsProperRotation() throws Exception {
        // input points lie in the z = 0 plane and output points are their mirror image about the x-y plane
        // composed with nothing else, which is the same set of points as the input ones: the best fit by a proper
        // rotation must still have determinant +1
        final var random = new Random(SEED);
        final var input = new ArrayList<Point3D>();
        final var output = new ArrayList<Point3D>();
        for (var i = 0; i < MANY_POINTS; i++) {
            final var x = random.nextDouble() * 10.0 - 5.0;
            final var y = random.nextDouble() * 10.0 - 5.0;
            input.add(new InhomogeneousPoint3D(x, y, 0.0));
            output.add(new InhomogeneousPoint3D(x, y, 1e-3 * random.nextGaussian()));
        }

        final var result = new PointCorrespondenceRotation3DEstimator(input, output).estimate();

        final var m = result.asInhomogeneousMatrix();
        assertEquals(1.0, Utils.det(m), ABSOLUTE_ERROR);
        final var identity = Matrix.identity(3, 3);
        final var rtr = m.transposeAndReturnNew().multiplyAndReturnNew(m);
        assertTrue(rtr.equals(identity, ABSOLUTE_ERROR));
    }

    @Test
    void estimate_whenPlanarPointsRotated_recoversRotation() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = new ArrayList<Point3D>();
        for (var i = 0; i < MANY_POINTS; i++) {
            input.add(new InhomogeneousPoint3D(random.nextDouble() * 10.0 - 5.0, random.nextDouble() * 10.0 - 5.0,
                    0.0));
        }
        final var output = rotate(rotation, input);

        final var result = new PointCorrespondenceRotation3DEstimator(input, output).estimate();

        assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.det(result.asInhomogeneousMatrix()), ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenPointsCollinearWithOrigin_throwsCoincidentPointsException() throws Exception {
        final var input = new ArrayList<Point3D>();
        input.add(new InhomogeneousPoint3D(1.0, 2.0, 3.0));
        input.add(new InhomogeneousPoint3D(2.0, 4.0, 6.0));
        input.add(new InhomogeneousPoint3D(-3.0, -6.0, -9.0));
        final var output = new ArrayList<Point3D>();
        output.add(new InhomogeneousPoint3D(3.0, 2.0, 1.0));
        output.add(new InhomogeneousPoint3D(6.0, 4.0, 2.0));
        output.add(new InhomogeneousPoint3D(-9.0, -6.0, -3.0));

        final var estimator = new PointCorrespondenceRotation3DEstimator(input, output);

        assertThrows(CoincidentPointsException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenAllPointsAtOrigin_throwsCoincidentPointsException() {
        final var input = new ArrayList<Point3D>();
        input.add(new InhomogeneousPoint3D());
        input.add(new InhomogeneousPoint3D());

        final var estimator = new PointCorrespondenceRotation3DEstimator(input, input);

        assertThrows(CoincidentPointsException.class, estimator::estimate);
    }

    @Test
    void estimate_whenQuaternionResult_fillsQuaternion() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, MANY_POINTS);
        final var output = rotate(rotation, input);
        final var result = new Quaternion();

        new PointCorrespondenceRotation3DEstimator(input, output).estimate(result);

        assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenAxisRotationResult_fillsAxisRotation() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, MANY_POINTS);
        final var output = rotate(rotation, input);
        final var result = new AxisRotation3D();

        new PointCorrespondenceRotation3DEstimator(input, output).estimate(result);

        assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenMatrixRotationResult_fillsMatrixRotation() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, MANY_POINTS);
        final var output = rotate(rotation, input);
        final var result = new MatrixRotation3D();

        new PointCorrespondenceRotation3DEstimator(input, output).estimate(result);

        assertRotationsEqual(rotation, result, ABSOLUTE_ERROR);
    }

    @Test
    void estimate_whenListenerSet_notifiesStartAndEnd() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, 5);
        final var output = rotate(rotation, input);
        final var estimator = new PointCorrespondenceRotation3DEstimator(input, output);
        estimator.setListener(this);
        final var startBefore = estimateStart;
        final var endBefore = estimateEnd;

        assertNotNull(estimator.estimate());

        assertEquals(startBefore + 1, estimateStart);
        assertEquals(endBefore + 1, estimateEnd);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenListenerThrows_propagatesListenerException() throws Exception {
        final var random = new Random(SEED);
        final var rotation = randomRotation(random);
        final var input = randomPoints(random, 5);
        final var output = rotate(rotation, input);
        final var failure = new IllegalStateException();
        final var estimator = new PointCorrespondenceRotation3DEstimator(input, output);
        estimator.setListener(new PointCorrespondenceRotation3DEstimatorListener() {
            @Override
            public void onEstimateStart(final PointCorrespondenceRotation3DEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimateEnd(final PointCorrespondenceRotation3DEstimator estimator) {
                throw failure;
            }
        });

        final var thrown = assertThrows(IllegalStateException.class, estimator::estimate);
        assertSame(failure, thrown);
        assertFalse(estimator.isLocked());
    }

    private static Rotation3D randomRotation(final Random random) throws Exception {
        final var axis = new double[]{random.nextDouble() - 0.5, random.nextDouble() - 0.5,
                random.nextDouble() - 0.5};
        final var norm = Math.sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
        for (var i = 0; i < axis.length; i++) {
            axis[i] /= norm;
        }
        return new MatrixRotation3D(new AxisRotation3D(axis, (random.nextDouble() - 0.5) * Math.PI));
    }

    private static List<Point3D> randomPoints(final Random random, final int n) {
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < n; i++) {
            result.add(new InhomogeneousPoint3D(random.nextDouble() * 20.0 - 10.0, random.nextDouble() * 20.0 - 10.0,
                    random.nextDouble() * 20.0 - 10.0));
        }
        return result;
    }

    private static List<Point3D> rotate(final Rotation3D rotation, final List<Point3D> points) {
        final var result = new ArrayList<Point3D>();
        for (final var p : points) {
            result.add(rotation.rotate(p));
        }
        return result;
    }

    private static void assertRotationsEqual(
            final Rotation3D expected, final Rotation3D actual, final double error) {
        final var e = expected.asInhomogeneousMatrix();
        final var a = actual.asInhomogeneousMatrix();
        assertTrue(e.equals(a, error));
    }

    private void checkLocked(final PointCorrespondenceRotation3DEstimator estimator) {
        assertTrue(estimator.isLocked());
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
    }
}
