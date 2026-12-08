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
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.Utils;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PlaneCorrespondenceRotation3DEstimator}.
 * Randomized tests use a fixed seed so that they are deterministic.
 */
class PlaneCorrespondenceRotation3DEstimatorTest implements PlaneCorrespondenceRotation3DEstimatorListener {

    /**
     * Minimum roll and yaw angle, expressed in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -180.0;

    /**
     * Maximum roll and yaw angle, expressed in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 180.0;

    /**
     * Minimum pitch angle, expressed in degrees.
     */
    private static final double MIN_PITCH_DEGREES = -90.0;

    /**
     * Maximum pitch angle, expressed in degrees.
     */
    private static final double MAX_PITCH_DEGREES = 90.0;

    /**
     * Minimum value of generated plane normal components (before normalization).
     */
    private static final double MIN_NORMAL_COMPONENT = -1.0;

    /**
     * Maximum value of generated plane normal components (before normalization).
     */
    private static final double MAX_NORMAL_COMPONENT = 1.0;

    /**
     * Offset of a plane that almost passes through the origin, comparable to measurement noise.
     */
    private static final double NOISE_LEVEL_OFFSET = 1e-4;

    /**
     * Minimum norm of generated normals before normalization.
     */
    private static final double MIN_NORMAL_NORM = 0.1;

    /**
     * Minimum magnitude of the distance of generated planes to the origin (so that offsets are not negligible).
     */
    private static final double MIN_DISTANCE = 1.0;

    /**
     * Maximum magnitude of the distance of generated planes to the origin.
     */
    private static final double MAX_DISTANCE = 50.0;

    /**
     * Minimum magnitude of the arbitrary homogeneous factor applied to plane parameters.
     */
    private static final double MIN_FACTOR = 0.5;

    /**
     * Maximum magnitude of the arbitrary homogeneous factor applied to plane parameters.
     */
    private static final double MAX_FACTOR = 5.0;

    /**
     * Number of planes used in over-determined cases.
     */
    private static final int LMSE_SIZE = 50;

    /**
     * Standard deviation of the noise added to output plane parameters in the noisy case.
     */
    private static final double NOISE_STD = 1e-6;

    /**
     * Tolerance for noiseless data.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance for noisy data.
     */
    private static final double NOISY_ABSOLUTE_ERROR = 1e-3;

    /**
     * Number of random repetitions of each randomized test.
     */
    private static final int TIMES = 50;

    /**
     * Seed used for randomized tests so that they are deterministic.
     */
    private static final long SEED = 80L;

    /**
     * Number of times estimation start has been notified.
     */
    private int estimateStart;

    /**
     * Number of times estimation end has been notified.
     */
    private int estimateEnd;

    /**
     * Counts estimation start notifications and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final PlaneCorrespondenceRotation3DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    /**
     * Counts estimation end notifications and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final PlaneCorrespondenceRotation3DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    /**
     * Checks that the minimum size is 2 planes.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
    }

    /**
     * Checks state of an estimator created without arguments.
     */
    @Test
    void constructor_whenEmpty_hasDefaultValues() {
        final var estimator = new PlaneCorrespondenceRotation3DEstimator();

        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks state of an estimator created with lists of planes, and invalid arguments.
     */
    @Test
    void constructor_whenPlanes_setsPlanesOrFailsIfInvalid() {
        final var inputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);

        final var estimator = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getListener());
        assertTrue(estimator.isReady());

        final var tooFew = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE - 1);
        final var larger = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE + 1);
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceRotation3DEstimator(tooFew, tooFew));
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceRotation3DEstimator(inputPlanes, larger));
    }

    /**
     * Checks state of an estimator created with a listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new PlaneCorrespondenceRotation3DEstimator(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks state of an estimator created with a listener and lists of planes, and invalid arguments.
     */
    @Test
    void constructor_whenListenerAndPlanes_setsListenerAndPlanes() {
        final var inputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);

        final var estimator = new PlaneCorrespondenceRotation3DEstimator(this, inputPlanes, outputPlanes);

        assertSame(this, estimator.getListener());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertTrue(estimator.isReady());

        final var tooFew = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE - 1);
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceRotation3DEstimator(this, tooFew, tooFew));
    }

    /**
     * Checks that valid planes are stored and invalid ones rejected.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setPlanes_whenValidOrInvalid_storesOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PlaneCorrespondenceRotation3DEstimator();
        final var inputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE);
        final var tooFew = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE - 1);
        final var larger = createPlanes(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE + 1);

        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(tooFew, tooFew));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(inputPlanes, larger));
        assertNull(estimator.getInputPlanes());
        assertFalse(estimator.isReady());

        estimator.setPlanes(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new PlaneCorrespondenceRotation3DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that estimation fails when no planes have been provided.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PlaneCorrespondenceRotation3DEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
        assertThrows(NotReadyException.class, () -> estimator.estimate(new MatrixRotation3D()));
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a random rotation is recovered from 2 planes having non-zero offsets, and that the listener is
     * notified and the estimator is locked during estimation.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenTwoPlanesWithOffsets_returnsExpectedRotation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE,
                    true);
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var estimator = new PlaneCorrespondenceRotation3DEstimator(this, inputPlanes, outputPlanes);
            reset();

            final var result1 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());
            assertRotationEquals(rotation, result1, ABSOLUTE_ERROR);
            assertPlanesMatch(result1, inputPlanes, outputPlanes);

            reset();
            final var result2 = new MatrixRotation3D();
            estimator.estimate(result2);

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertRotationEquals(rotation, result2, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that estimation can fill any rotation subtype.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenResultIsOtherRotationType_fillsResult() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var rotation = createRotation(randomizer);
        final var inputPlanes = createPlanes(randomizer, 5, true);
        final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);
        final var estimator = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes);

        final var quaternion = new Quaternion();
        estimator.estimate(quaternion);
        final var axis = new AxisRotation3D();
        estimator.estimate(axis);

        assertRotationEquals(rotation, quaternion, ABSOLUTE_ERROR);
        assertRotationEquals(rotation, axis, ABSOLUTE_ERROR);
    }

    /**
     * Checks that the rotation is recovered for several planes with random homogeneous signs.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenSeveralPlanesWithOffsets_returnsExpectedRotation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, 3 + t % 5, true);
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

            assertRotationEquals(rotation, result, ABSOLUTE_ERROR);
            assertEquals(1.0, com.irurueta.algebra.Utils.det(result.getInternalMatrix()), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that an LMSE solution close to the true rotation is found for many noisy planes.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenNoisyOverDeterminedPlanes_returnsLmseRotation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var noise = new GaussianRandomizer(random, 0.0, NOISE_STD);
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, LMSE_SIZE, true);
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var noisyPlanes = new ArrayList<Plane>();
            for (final var plane : outputPlanes) {
                final var norm = normalNorm(plane);
                noisyPlanes.add(new Plane(plane.getA() / norm + noise.nextDouble(),
                        plane.getB() / norm + noise.nextDouble(), plane.getC() / norm + noise.nextDouble(),
                        plane.getD() / norm + noise.nextDouble()));
            }

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, noisyPlanes).estimate();

            assertRotationEquals(rotation, result, NOISY_ABSOLUTE_ERROR);
            assertEquals(1.0, com.irurueta.algebra.Utils.det(result.getInternalMatrix()), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the rotation is uniquely recovered from 3 or more planes passing through the origin.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenPlanesThroughOriginAndAtLeastThree_returnsExpectedRotation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, 4 + t % 4, false);
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

            assertRotationEquals(rotation, result, ABSOLUTE_ERROR);
            assertEquals(1.0, com.irurueta.algebra.Utils.det(result.getInternalMatrix()), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the rotation is recovered when only some planes pass through the origin.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenSomePlanesThroughOrigin_returnsExpectedRotation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, 3, true);
            inputPlanes.addAll(createPlanes(randomizer, 3, false));
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

            assertRotationEquals(rotation, result, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that with 2 planes passing through the origin (two valid solutions) a proper rotation mapping the
     * input planes onto the output planes is returned.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenTwoPlanesThroughOrigin_returnsRotationMappingInputsOntoOutputs() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = createPlanes(randomizer, PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE,
                    false);
            final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

            assertEquals(1.0, com.irurueta.algebra.Utils.det(result.getInternalMatrix()), ABSOLUTE_ERROR);
            assertPlanesMatch(result, inputPlanes, outputPlanes);
        }
    }

    /**
     * Checks that provided planes are not modified by the estimation.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenPlanesNotNormalized_doesNotModifyInputs() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var rotation = createRotation(randomizer);
        final var inputPlanes = createPlanes(randomizer, 6, true);
        final var outputPlanes = rotatePlanes(rotation, inputPlanes, randomizer, true);
        final var inputParameters = toArrays(inputPlanes);
        final var outputParameters = toArrays(outputPlanes);

        final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

        assertRotationEquals(rotation, result, ABSOLUTE_ERROR);
        for (var i = 0; i < inputPlanes.size(); i++) {
            assertArrayEquals(inputParameters.get(i), inputPlanes.get(i).asArray(), 0.0);
            assertArrayEquals(outputParameters.get(i), outputPlanes.get(i).asArray(), 0.0);
            assertFalse(inputPlanes.get(i).isNormalized());
        }
    }

    /**
     * Checks that planes having all parallel normals are degenerate, and that the estimator is unlocked afterwards.
     */
    @Test
    void estimate_whenParallelNormals_throwsCoincidentPlanesException() {
        final var inputPlanes = List.of(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(2.0, 4.0, 6.0, -5.0),
                new Plane(-1.0, -2.0, -3.0, 7.0));
        final var outputPlanes = List.of(new Plane(0.0, 0.0, 1.0, 4.0), new Plane(0.0, 0.0, 2.0, -5.0),
                new Plane(0.0, 0.0, -1.0, 7.0));
        final var estimator = new PlaneCorrespondenceRotation3DEstimator(this, inputPlanes, outputPlanes);
        reset();

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertEquals(1, estimateStart);
        assertEquals(0, estimateEnd);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a plane at infinity (null normal) cannot be used.
     */
    @Test
    void estimate_whenPlaneAtInfinity_throwsCoincidentPlanesException() {
        final var inputPlanes = List.of(Plane.createCanonicalPlaneAtInfinity(), new Plane(1.0, 0.0, 0.0, 1.0));
        final var outputPlanes = List.of(new Plane(0.0, 1.0, 0.0, 1.0), new Plane(1.0, 0.0, 0.0, 1.0));
        final var estimator = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes);

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a plane whose offset is at noise level, with an output offset of the wrong sign, does not flip
     * its normal in the final solution.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenOffsetSignFlippedByNoise_returnsExpectedRotation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = createRotation(randomizer);
            final var inputPlanes = new ArrayList<>(createPlanes(randomizer, 2, true));
            final var outputPlanes = new ArrayList<>(rotatePlanes(rotation, inputPlanes, randomizer, false));

            // plane almost through the origin, whose tiny output offset has the opposite sign
            final var throughOrigin = createPlanes(randomizer, 1, false).get(0);
            final var input = new Plane(throughOrigin.getA(), throughOrigin.getB(), throughOrigin.getC(),
                    NOISE_LEVEL_OFFSET);
            final var rotated = rotatePlanes(rotation, List.of(throughOrigin), randomizer, false).get(0);
            final var output = new Plane(rotated.getA(), rotated.getB(), rotated.getC(), -NOISE_LEVEL_OFFSET);
            inputPlanes.add(input);
            outputPlanes.add(output);

            final var result = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes).estimate();

            assertRotationEquals(rotation, result, ABSOLUTE_ERROR);
            assertEquals(1.0, com.irurueta.algebra.Utils.det(result.getInternalMatrix()), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that planes containing NaN values are reported as degenerate instead of failing with an unchecked
     * exception.
     */
    @Test
    void estimate_whenPlaneContainsNaN_throwsCoincidentPlanesException() {
        final var inputPlanes = List.of(new Plane(1.0, 0.0, 0.0, 1.0), new Plane(0.0, 1.0, 0.0, 2.0),
                new Plane(0.0, 0.0, 1.0, Double.NaN));
        final var outputPlanes = List.of(new Plane(0.0, 1.0, 0.0, 1.0), new Plane(1.0, 0.0, 0.0, 2.0),
                new Plane(0.0, 0.0, 1.0, 3.0));
        final var estimator = new PlaneCorrespondenceRotation3DEstimator(inputPlanes, outputPlanes);

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());

        final var nanNormals = List.of(new Plane(Double.NaN, 0.0, 0.0, 1.0), new Plane(0.0, 1.0, 0.0, 2.0));
        final var outputs = List.of(new Plane(0.0, 1.0, 0.0, 1.0), new Plane(1.0, 0.0, 0.0, 2.0));
        final var estimator2 = new PlaneCorrespondenceRotation3DEstimator(nanNormals, outputs);

        assertThrows(CoincidentPlanesException.class, estimator2::estimate);
        assertFalse(estimator2.isLocked());
    }

    /**
     * Resets listener counters.
     */
    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
    }

    /**
     * Checks that estimator is locked and that its settings cannot be modified.
     *
     * @param estimator estimator to be checked.
     */
    private void checkLocked(final PlaneCorrespondenceRotation3DEstimator estimator) {
        assertTrue(estimator.isLocked());
        assertThrows(LockedException.class, () -> estimator.setPlanes(null, null));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
    }

    /**
     * Creates a list of default planes, only meant to check sizes.
     *
     * @param size number of planes.
     * @return list of planes.
     */
    private static List<Plane> createPlanes(final int size) {
        final var result = new ArrayList<Plane>();
        for (var i = 0; i < size; i++) {
            result.add(new Plane());
        }
        return result;
    }

    /**
     * Creates a random rotation covering the whole range of rotations.
     *
     * @param randomizer randomizer.
     * @return random rotation.
     */
    private static MatrixRotation3D createRotation(final UniformRandomizer randomizer) {
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_PITCH_DEGREES, MAX_PITCH_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var q = new Quaternion(roll, pitch, yaw);
        q.normalize();
        return new MatrixRotation3D(q);
    }

    /**
     * Creates random planes whose parameters are not normalized.
     *
     * @param randomizer  randomizer.
     * @param size        number of planes.
     * @param withOffsets true to use non-zero offsets, false to create planes through the origin.
     * @return list of random planes.
     */
    private static List<Plane> createPlanes(
            final UniformRandomizer randomizer, final int size, final boolean withOffsets) {
        final var result = new ArrayList<Plane>();
        for (var i = 0; i < size; i++) {
            final var normal = new double[3];
            do {
                randomizer.fill(normal, MIN_NORMAL_COMPONENT, MAX_NORMAL_COMPONENT);
            } while (Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
                    < MIN_NORMAL_NORM);
            final var norm = Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
            var d = 0.0;
            if (withOffsets) {
                d = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE) * norm;
                if (randomizer.nextBoolean()) {
                    d = -d;
                }
            }
            result.add(new Plane(normal[0], normal[1], normal[2], d));
        }
        return result;
    }

    /**
     * Rotates provided planes about the origin without modifying them, and multiplies the resulting parameters by
     * an arbitrary homogeneous factor.
     *
     * @param rotation   rotation to be applied.
     * @param planes     planes to be rotated.
     * @param randomizer randomizer.
     * @param flipSigns  true to use a random sign for the homogeneous factor.
     * @return rotated planes.
     */
    private static List<Plane> rotatePlanes(
            final MatrixRotation3D rotation, final List<Plane> planes, final UniformRandomizer randomizer,
            final boolean flipSigns) {
        final var m = rotation.getInternalMatrix();
        final var result = new ArrayList<Plane>();
        for (final var plane : planes) {
            final var n = new double[]{plane.getA(), plane.getB(), plane.getC()};
            final var r = new double[3];
            for (var i = 0; i < 3; i++) {
                r[i] = m.getElementAt(i, 0) * n[0] + m.getElementAt(i, 1) * n[1] + m.getElementAt(i, 2) * n[2];
            }
            var factor = randomizer.nextDouble(MIN_FACTOR, MAX_FACTOR);
            if (flipSigns && randomizer.nextBoolean()) {
                factor = -factor;
            }
            result.add(new Plane(factor * r[0], factor * r[1], factor * r[2], factor * plane.getD()));
        }
        return result;
    }

    /**
     * Returns the norm of the normal vector of provided plane.
     *
     * @param plane plane.
     * @return norm of normal vector.
     */
    private static double normalNorm(final Plane plane) {
        return Math.sqrt(plane.getA() * plane.getA() + plane.getB() * plane.getB() + plane.getC() * plane.getC());
    }

    /**
     * Copies the parameters of provided planes.
     *
     * @param planes planes.
     * @return list of arrays of plane parameters.
     */
    private static List<double[]> toArrays(final List<Plane> planes) {
        final var result = new ArrayList<double[]>();
        for (final var plane : planes) {
            result.add(new double[]{plane.getA(), plane.getB(), plane.getC(), plane.getD()});
        }
        return result;
    }

    /**
     * Checks that the estimated rotation matrix matches the expected one.
     *
     * @param expected  expected rotation.
     * @param actual    estimated rotation.
     * @param tolerance absolute tolerance.
     */
    private static void assertRotationEquals(
            final MatrixRotation3D expected, final Rotation3D actual, final double tolerance) {
        final Matrix expectedMatrix = expected.asInhomogeneousMatrix();
        final Matrix actualMatrix = actual.asInhomogeneousMatrix();
        assertArrayEquals(expectedMatrix.getBuffer(), actualMatrix.getBuffer(), tolerance);
    }

    /**
     * Checks that rotating input planes yields the output planes up to their homogeneous scale and sign.
     *
     * @param rotation     estimated rotation.
     * @param inputPlanes  input planes.
     * @param outputPlanes output planes.
     */
    private static void assertPlanesMatch(
            final MatrixRotation3D rotation, final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        final var m = rotation.getInternalMatrix();
        for (var k = 0; k < inputPlanes.size(); k++) {
            final var input = inputPlanes.get(k);
            final var output = outputPlanes.get(k);
            final var n = new double[]{input.getA(), input.getB(), input.getC()};
            final var rotated = new double[]{0.0, 0.0, 0.0, input.getD()};
            for (var i = 0; i < 3; i++) {
                rotated[i] = m.getElementAt(i, 0) * n[0] + m.getElementAt(i, 1) * n[1]
                        + m.getElementAt(i, 2) * n[2];
            }
            final var out = new double[]{output.getA(), output.getB(), output.getC(), output.getD()};
            var rotatedNorm = 0.0;
            var outNorm = 0.0;
            var dot = 0.0;
            for (var i = 0; i < 4; i++) {
                rotatedNorm += rotated[i] * rotated[i];
                outNorm += out[i] * out[i];
                dot += rotated[i] * out[i];
            }
            assertEquals(1.0, Math.abs(dot) / Math.sqrt(rotatedNorm * outNorm), ABSOLUTE_ERROR);
        }
    }
}
