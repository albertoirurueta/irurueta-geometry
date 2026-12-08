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
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Quaternion;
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
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PlaneCorrespondenceEuclideanTransformation3DEstimator}.
 * Randomized tests use a fixed seed so that they are deterministic.
 */
class PlaneCorrespondenceEuclideanTransformation3DEstimatorTest
        implements PlaneCorrespondenceEuclideanTransformation3DEstimatorListener {

    /**
     * Minimum roll and yaw angle, expressed in degrees, so that rotations cover the whole range.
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
     * Minimum value of translation coordinates.
     */
    private static final double MIN_TRANSLATION = -10.0;

    /**
     * Maximum value of translation coordinates.
     */
    private static final double MAX_TRANSLATION = 10.0;

    /**
     * Minimum value of generated plane normal components (before normalization).
     */
    private static final double MIN_NORMAL_COMPONENT = -1.0;

    /**
     * Maximum value of generated plane normal components (before normalization).
     */
    private static final double MAX_NORMAL_COMPONENT = 1.0;

    /**
     * Minimum norm of generated normals before normalization, to avoid ill-defined directions.
     */
    private static final double MIN_NORMAL_NORM = 0.1;

    /**
     * Minimum signed distance of generated planes to the origin.
     */
    private static final double MIN_DISTANCE = -50.0;

    /**
     * Maximum signed distance of generated planes to the origin.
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
     * Standard deviation of the noise added to output plane normal components in the noisy case.
     */
    private static final double NORMAL_NOISE_STD = 1e-6;

    /**
     * Standard deviation of the noise added to output plane distances in the noisy case.
     */
    private static final double DISTANCE_NOISE_STD = 1e-5;

    /**
     * Tolerance for noiseless data. Plane parameters are of order 1 to 50 and random configurations are reasonably
     * conditioned, so round-off errors stay several orders of magnitude below this value.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance for noisy data. Noise standard deviations are at most 1e-5 and the least-squares solution over 50
     * planes averages them out, so estimation errors stay well below this value.
     */
    private static final double NOISY_ABSOLUTE_ERROR = 1e-3;

    /**
     * Number of random repetitions of each randomized test.
     */
    private static final int TIMES = 50;

    /**
     * Seed used for randomized tests so that they are deterministic.
     */
    private static final long SEED = 74L;

    /**
     * Number of points used to compare transformations.
     */
    private static final int NUM_CHECK_POINTS = 10;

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
    public void onEstimateStart(final PlaneCorrespondenceEuclideanTransformation3DEstimator estimator) {
        estimateStart++;
        checkLocked(estimator);
    }

    /**
     * Counts estimation end notifications and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final PlaneCorrespondenceEuclideanTransformation3DEstimator estimator) {
        estimateEnd++;
        checkLocked(estimator);
    }

    /**
     * Checks that the minimum size is 3 planes.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(3, PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
    }

    /**
     * Checks default state of an estimator created with the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_hasDefaultState() {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator();

        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks state of an estimator created with lists of planes.
     */
    @Test
    void constructor_whenPlanes_setsPlanesAndIsReady() {
        final var inputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that constructor fails if lists of planes are too small or have different sizes.
     */
    @Test
    void constructor_whenInvalidPlanes_throwsIllegalArgumentException() {
        final var planes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var wrong = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE - 1);
        final var larger = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE + 1);

        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceEuclideanTransformation3DEstimator(wrong, wrong));
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceEuclideanTransformation3DEstimator(planes, larger));
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceEuclideanTransformation3DEstimator(this, wrong, wrong));
        assertThrows(IllegalArgumentException.class,
                () -> new PlaneCorrespondenceEuclideanTransformation3DEstimator(this, planes, larger));
    }

    /**
     * Checks state of an estimator created with a listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(this);

        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks state of an estimator created with a listener and lists of planes.
     */
    @Test
    void constructor_whenListenerAndPlanes_setsListenerAndPlanes() {
        final var inputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(this, inputPlanes,
                outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that valid planes are stored.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setPlanes_whenValid_getPlanesReturnsSameValues() throws LockedException {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator();
        final var inputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);

        estimator.setPlanes(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that setting too few planes or lists with different sizes fails.
     */
    @Test
    void setPlanes_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator();
        final var planes = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var wrong = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE - 1);
        final var larger = createPlanes(PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE + 1);

        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(wrong, wrong));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(planes, larger));
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that estimation fails when no planes have been provided.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
        assertThrows(NotReadyException.class, () -> estimator.estimate(new EuclideanTransformation3D()));
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a random Euclidean transformation (rotations covering the whole range) is recovered from the minimum
     * number of planes, and that the listener is notified.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenMinimumPlanes_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = createPlanes(randomizer,
                    PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, false);

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(this, inputPlanes,
                    outputPlanes);
            reset();

            final var result1 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());
            assertTransformationEquals(transformation, result1, randomizer, ABSOLUTE_ERROR);
            assertPlanesMatch(result1, inputPlanes, outputPlanes, ABSOLUTE_ERROR);

            reset();
            final var result2 = new EuclideanTransformation3D();
            estimator.estimate(result2);

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertFalse(estimator.isLocked());
            assertTransformationEquals(transformation, result2, randomizer, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the transformation is recovered when output planes have random homogeneous signs.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenOutputPlanesHaveFlippedSigns_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var size = PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE + t % 3;
            final var inputPlanes = createPlanes(randomizer, size);
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

            final var result = estimator.estimate();

            assertTransformationEquals(transformation, result, randomizer, ABSOLUTE_ERROR);
            assertPlanesMatch(result, inputPlanes, outputPlanes, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the transformation is recovered when two of the planes are parallel but the normals still span 3D
     * space.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenTwoParallelPlanes_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = createPlanes(randomizer,
                    PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE + 1);
            final var first = inputPlanes.getFirst();
            final var d = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE);
            inputPlanes.set(1, new Plane(first.getA(), first.getB(), first.getC(),
                    d * normalNorm(first)));
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

            final var result = estimator.estimate();

            assertTransformationEquals(transformation, result, randomizer, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that estimated rotations are proper rotations (determinant +1), even with noisy planar-like data.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenNoisyPlanes_rotationHasPositiveDeterminant() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var normalNoise = new GaussianRandomizer(random, 0.0, NORMAL_NOISE_STD);
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = createPlanes(randomizer, LMSE_SIZE);
            final var outputPlanes = new ArrayList<Plane>();
            for (final var plane : transformPlanes(transformation, inputPlanes, randomizer, true)) {
                final var norm = normalNorm(plane);
                outputPlanes.add(new Plane(plane.getA() / norm + normalNoise.nextDouble(),
                        plane.getB() / norm + normalNoise.nextDouble(),
                        plane.getC() / norm + normalNoise.nextDouble(), plane.getD() / norm));
            }

            final var result = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes)
                    .estimate();

            final var matrix = result.getRotation().asInhomogeneousMatrix();
            assertEquals(1.0, com.irurueta.algebra.Utils.det(matrix), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the corner of a box (3 mutually orthogonal planes meeting at a point, which has a symmetric
     * ambiguity) is mapped onto the output planes by the returned solution, and that all returned hypotheses do the
     * same.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenBoxCorner_returnsTransformationMappingInputsOntoOutputs() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = new ArrayList<Plane>();
            inputPlanes.add(new Plane(1.0, 0.0, 0.0, -1.0));
            inputPlanes.add(new Plane(0.0, 1.0, 0.0, -2.0));
            inputPlanes.add(new Plane(0.0, 0.0, 1.0, -3.0));
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

            final var result = estimator.estimate();
            assertPlanesMatch(result, inputPlanes, outputPlanes, ABSOLUTE_ERROR);

            final var hypotheses = estimator.estimateHypotheses();
            assertFalse(hypotheses.isEmpty());
            for (final var hypothesis : hypotheses) {
                assertPlanesMatch(hypothesis, inputPlanes, outputPlanes, ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks that three planes meeting at a single point are a valid configuration (unlike the metric case), and
     * that the best hypothesis is the first of the returned ones.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenPlanesMeetAtSinglePoint_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var point = new InhomogeneousPoint3D(
                    randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE),
                    randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE),
                    randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE));
            final var inputPlanes = new ArrayList<Plane>();
            for (var i = 0; i < PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE; i++) {
                inputPlanes.add(new Plane(point, createNormal(randomizer)));
            }
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

            final var result = estimator.estimate();

            assertPlanesMatch(result, inputPlanes, outputPlanes, ABSOLUTE_ERROR);
            assertTransformationEquals(transformation, result, randomizer, ABSOLUTE_ERROR);
            assertArrayEquals(result.getTranslation(), estimator.estimateHypotheses().getFirst().getTranslation(),
                    ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that planes all passing through the origin are valid.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenPlanesPassThroughOrigin_returnsExpectedTransformation() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = new ArrayList<Plane>();
            for (var i = 0; i < PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE; i++) {
                final var normal = createNormal(randomizer);
                inputPlanes.add(new Plane(normal[0], normal[1], normal[2], 0.0));
            }
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var result = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes)
                    .estimate();

            assertPlanesMatch(result, inputPlanes, outputPlanes, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that an LMSE solution close to the true transformation is found for an over-determined set of noisy
     * planes.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenNoisyOverDeterminedPlanes_returnsLmseTransformation() throws Exception {
        final var random = new Random(SEED);
        final var randomizer = new UniformRandomizer(random);
        final var normalNoise = new GaussianRandomizer(random, 0.0, NORMAL_NOISE_STD);
        final var distanceNoise = new GaussianRandomizer(random, 0.0, DISTANCE_NOISE_STD);
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation(randomizer);
            final var inputPlanes = createPlanes(randomizer, LMSE_SIZE);
            final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

            final var noisyOutputPlanes = new ArrayList<Plane>();
            for (final var plane : outputPlanes) {
                final var norm = normalNorm(plane);
                noisyOutputPlanes.add(new Plane(
                        plane.getA() / norm + normalNoise.nextDouble(),
                        plane.getB() / norm + normalNoise.nextDouble(),
                        plane.getC() / norm + normalNoise.nextDouble(),
                        plane.getD() / norm + distanceNoise.nextDouble()));
            }

            final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes,
                    noisyOutputPlanes);

            final var result = estimator.estimate();

            assertTransformationEquals(transformation, result, randomizer, NOISY_ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that provided planes are not modified (neither normalized nor otherwise changed) by the estimation.
     *
     * @throws Exception if estimation unexpectedly fails.
     */
    @Test
    void estimate_whenPlanesNotNormalized_doesNotModifyInputs() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var transformation = createTransformation(randomizer);
        final var inputPlanes = createPlanes(randomizer, LMSE_SIZE);
        final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

        final var inputParameters = toArrays(inputPlanes);
        final var outputParameters = toArrays(outputPlanes);

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);
        final var result = estimator.estimate();

        assertTransformationEquals(transformation, result, randomizer, ABSOLUTE_ERROR);
        for (var i = 0; i < LMSE_SIZE; i++) {
            assertArrayEquals(inputParameters.get(i), inputPlanes.get(i).asArray(), 0.0);
            assertArrayEquals(outputParameters.get(i), outputPlanes.get(i).asArray(), 0.0);
            assertFalse(inputPlanes.get(i).isNormalized());
            assertFalse(outputPlanes.get(i).isNormalized());
        }
    }

    /**
     * Checks that planes having all parallel normals are degenerate.
     *
     * @throws Exception if transformation of planes fails.
     */
    @Test
    void estimate_whenParallelNormals_throwsCoincidentPlanesException() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var transformation = createTransformation(randomizer);
        final var inputPlanes = new ArrayList<Plane>();
        for (var i = 0; i < PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE + 1; i++) {
            inputPlanes.add(new Plane(1.0, 2.0, 3.0, randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE)));
        }
        final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(this, inputPlanes,
                outputPlanes);
        reset();

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertEquals(1, estimateStart);
        assertEquals(0, estimateEnd);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that planes whose normals are coplanar (i.e. all planes are parallel to a common direction) are
     * degenerate, since translation along that direction is unobservable.
     *
     * @throws Exception if transformation of planes fails.
     */
    @Test
    void estimate_whenCoplanarNormals_throwsCoincidentPlanesException() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var transformation = createTransformation(randomizer);
        final var inputPlanes = new ArrayList<Plane>();
        for (var i = 0; i < LMSE_SIZE; i++) {
            final var angle = randomizer.nextDouble(-Math.PI, Math.PI);
            inputPlanes.add(new Plane(Math.cos(angle), Math.sin(angle), 0.0,
                    randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE)));
        }
        final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, true);

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that a plane at infinity (null normal) cannot be used.
     *
     * @throws Exception if transformation of planes fails.
     */
    @Test
    void estimate_whenPlaneAtInfinity_throwsCoincidentPlanesException() throws Exception {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var transformation = createTransformation(randomizer);
        final var inputPlanes = createPlanes(randomizer,
                PlaneCorrespondenceEuclideanTransformation3DEstimator.MINIMUM_SIZE);
        final var outputPlanes = transformPlanes(transformation, inputPlanes, randomizer, false);
        inputPlanes.set(0, Plane.createCanonicalPlaneAtInfinity());

        final var estimator = new PlaneCorrespondenceEuclideanTransformation3DEstimator(inputPlanes, outputPlanes);

        assertThrows(CoincidentPlanesException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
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
    private void checkLocked(final PlaneCorrespondenceEuclideanTransformation3DEstimator estimator) {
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
     * Creates a random Euclidean transformation whose rotation covers the whole range of rotations.
     *
     * @param randomizer randomizer.
     * @return random Euclidean transformation.
     */
    private static EuclideanTransformation3D createTransformation(final UniformRandomizer randomizer) {
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_PITCH_DEGREES, MAX_PITCH_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var q = new Quaternion(roll, pitch, yaw);
        q.normalize();

        final var translation = new double[3];
        randomizer.fill(translation, MIN_TRANSLATION, MAX_TRANSLATION);

        return new EuclideanTransformation3D(q, translation);
    }

    /**
     * Creates a random normal vector (not normalized) having a minimum norm.
     *
     * @param randomizer randomizer.
     * @return random normal vector.
     */
    private static double[] createNormal(final UniformRandomizer randomizer) {
        final var normal = new double[3];
        do {
            randomizer.fill(normal, MIN_NORMAL_COMPONENT, MAX_NORMAL_COMPONENT);
        } while (Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
                < MIN_NORMAL_NORM);
        return normal;
    }

    /**
     * Creates random planes whose parameters are not normalized.
     *
     * @param randomizer randomizer.
     * @param size       number of planes.
     * @return list of random planes.
     */
    private static List<Plane> createPlanes(final UniformRandomizer randomizer, final int size) {
        final var result = new ArrayList<Plane>();
        for (var i = 0; i < size; i++) {
            final var normal = createNormal(randomizer);
            final var norm = Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
            final var d = randomizer.nextDouble(MIN_DISTANCE, MAX_DISTANCE) * norm;
            result.add(new Plane(normal[0], normal[1], normal[2], d));
        }
        return result;
    }

    /**
     * Transforms provided planes without modifying them, and multiplies the resulting parameters by an arbitrary
     * homogeneous factor.
     *
     * @param transformation transformation to be applied.
     * @param planes         planes to be transformed.
     * @param randomizer     randomizer.
     * @param flipSigns      true to use a random sign for the homogeneous factor, false to use a positive one.
     * @return transformed planes.
     * @throws AlgebraException if transformation fails.
     */
    private static List<Plane> transformPlanes(
            final EuclideanTransformation3D transformation, final List<Plane> planes,
            final UniformRandomizer randomizer, final boolean flipSigns) throws AlgebraException {
        final var result = new ArrayList<Plane>();
        for (final var plane : planes) {
            final var copy = new Plane(plane.getA(), plane.getB(), plane.getC(), plane.getD());
            final var transformed = transformation.transformAndReturnNew(copy);
            var factor = randomizer.nextDouble(MIN_FACTOR, MAX_FACTOR);
            if (flipSigns && randomizer.nextBoolean()) {
                factor = -factor;
            }
            result.add(new Plane(factor * transformed.getA(), factor * transformed.getB(),
                    factor * transformed.getC(), factor * transformed.getD()));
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
     * Checks that provided transformations have the same translation, and that they transform random
     * points to the same locations (which checks rotation without quaternion sign ambiguity).
     *
     * @param expected   expected transformation.
     * @param actual     estimated transformation.
     * @param randomizer randomizer.
     * @param tolerance  absolute tolerance.
     */
    private static void assertTransformationEquals(
            final EuclideanTransformation3D expected, final EuclideanTransformation3D actual,
            final UniformRandomizer randomizer, final double tolerance) {
        assertNotSame(expected, actual);
        assertArrayEquals(expected.getTranslation(), actual.getTranslation(), tolerance);

        final var expectedRotation = expected.getRotation().asInhomogeneousMatrix();
        final var actualRotation = actual.getRotation().asInhomogeneousMatrix();
        assertArrayEquals(expectedRotation.getBuffer(), actualRotation.getBuffer(), tolerance);

        for (var i = 0; i < NUM_CHECK_POINTS; i++) {
            final var point = new InhomogeneousPoint3D(
                    randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION),
                    randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION),
                    randomizer.nextDouble(MIN_TRANSLATION, MAX_TRANSLATION));
            final var expectedPoint = expected.transformAndReturnNew(point);
            final var actualPoint = actual.transformAndReturnNew(point);
            assertTrue(expectedPoint.equals(actualPoint, tolerance * MAX_TRANSLATION));
        }
    }

    /**
     * Checks that transforming input planes with provided transformation yields the output planes up to their
     * homogeneous scale and sign.
     *
     * @param transformation estimated transformation.
     * @param inputPlanes    input planes.
     * @param outputPlanes   output planes.
     * @param tolerance      absolute tolerance on normalized plane parameters.
     * @throws AlgebraException if transformation fails.
     */
    private static void assertPlanesMatch(
            final EuclideanTransformation3D transformation, final List<Plane> inputPlanes,
            final List<Plane> outputPlanes, final double tolerance) throws AlgebraException {
        for (var i = 0; i < inputPlanes.size(); i++) {
            final var input = inputPlanes.get(i);
            final var copy = new Plane(input.getA(), input.getB(), input.getC(), input.getD());
            final var transformed = transformation.transformAndReturnNew(copy);
            final var output = new Plane(outputPlanes.get(i).getA(), outputPlanes.get(i).getB(),
                    outputPlanes.get(i).getC(), outputPlanes.get(i).getD());
            assertEquals(1.0, Math.abs(transformed.dotProduct(output)), tolerance);
        }
    }
}
