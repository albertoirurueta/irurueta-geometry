/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.geometry.refiners;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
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
 * Tests {@link PointCorrespondenceRotation3DRefiner}.
 */
class PointCorrespondenceRotation3DRefinerTest {

    private static final double MIN_RANDOM_VALUE = -1000.0;
    private static final double MAX_RANDOM_VALUE = 1000.0;

    private static final double ABSOLUTE_ERROR = 1e-5;

    private static final double PERTURBATION_RADIANS = 1e-2;

    private static final int N_POINTS = 50;

    private static final int TIMES = 30;

    private static final long SEED = 20260808L;

    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() {
        final var data = new TestData(new Quaternion(0.1, 0.2, 0.3));

        var refiner = new PointCorrespondenceRotation3DRefiner();
        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());

        refiner = new PointCorrespondenceRotation3DRefiner(data.rotation, true, data.inliers, data.residuals,
                N_POINTS, data.inputPoints, data.outputPoints, 1.0);
        assertEquals(1.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.inputPoints, refiner.getSamples1());
        assertSame(data.outputPoints, refiner.getSamples2());
        assertSame(data.rotation, refiner.getInitialEstimation());
        assertTrue(refiner.isReady());
        assertTrue(refiner.isCovarianceKept());
    }

    @Test
    void setRefinementStandardDeviation_whenValid_getRefinementStandardDeviationReturnsSameValue()
            throws LockedException {
        final var refiner = new PointCorrespondenceRotation3DRefiner();

        refiner.setRefinementStandardDeviation(2.5);

        assertEquals(2.5, refiner.getRefinementStandardDeviation(), 0.0);
    }

    @Test
    void refine_whenNotReady_throwsNotReadyException() {
        final var refiner = new PointCorrespondenceRotation3DRefiner();

        assertThrows(NotReadyException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    @Test
    void refine_whenInitialEstimationIsPerturbed_convergesToExactRotationWithoutMutatingInput()
            throws LockedException, NotReadyException, RefinerException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var t = 0; t < TIMES; t++) {
            final var rotation = new Quaternion(randomizer.nextDouble(-1.0, 1.0),
                    randomizer.nextDouble(-1.0, 1.0), randomizer.nextDouble(-1.0, 1.0));
            final var data = new TestData(rotation);

            // deliberately non-normalized initial quaternion, which must not be modified by the refiner
            final var initial = rotation.multiplyAndReturnNew(
                    new Quaternion(PERTURBATION_RADIANS, -PERTURBATION_RADIANS, PERTURBATION_RADIANS));
            initial.setA(initial.getA() * 2.0);
            initial.setB(initial.getB() * 2.0);
            initial.setC(initial.getC() * 2.0);
            initial.setD(initial.getD() * 2.0);
            final var a = initial.getA();
            final var b = initial.getB();
            final var c = initial.getC();
            final var d = initial.getD();

            final var refiner = new PointCorrespondenceRotation3DRefiner(initial, false, data.inliers,
                    data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

            final var result = new Quaternion();
            assertTrue(refiner.refine(result));
            assertTrue(rotationsMatch(rotation, result));

            assertEquals(a, initial.getA(), 0.0);
            assertEquals(b, initial.getB(), 0.0);
            assertEquals(c, initial.getC(), 0.0);
            assertEquals(d, initial.getD(), 0.0);

            assertTrue(rotationsMatch(rotation, refiner.refine()));
            assertFalse(refiner.isLocked());
        }
    }

    @Test
    void refine_whenCovarianceIsKept_returnsFourByFourCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var rotation = new Quaternion(0.1, 0.2, 0.3);
        final var data = new TestData(rotation);
        final var refiner = new PointCorrespondenceRotation3DRefiner(perturbed(rotation), true, data.inliers,
                data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

        refiner.refine();

        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(4, covariance.getRows());
        assertEquals(4, covariance.getColumns());
    }

    @Test
    void refine_whenCovarianceIsNotKept_returnsNullCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var rotation = new Quaternion(0.1, 0.2, 0.3);
        final var data = new TestData(rotation);
        final var refiner = new PointCorrespondenceRotation3DRefiner(perturbed(rotation), false, data.inliers,
                data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

        refiner.refine();

        assertNull(refiner.getCovariance());
    }

    @Test
    void refine_whenSamplesAreInvalid_throwsRefinerExceptionAndUnlocks() {
        final var rotation = new Quaternion(0.1, 0.2, 0.3);
        final var data = new TestData(rotation);
        final var samples1 = new ArrayList<Point3D>(data.inputPoints);
        samples1.set(3, null);
        final var refiner = new PointCorrespondenceRotation3DRefiner(rotation, false, data.inliers,
                data.residuals, N_POINTS, samples1, data.outputPoints, 1.0);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    private static Quaternion perturbed(final Quaternion rotation) {
        return rotation.multiplyAndReturnNew(
                new Quaternion(PERTURBATION_RADIANS, -PERTURBATION_RADIANS, PERTURBATION_RADIANS));
    }

    private static boolean rotationsMatch(final Rotation3D expected, final Rotation3D actual) {
        final var m1 = expected.asInhomogeneousMatrix();
        final var m2 = actual.asInhomogeneousMatrix();
        return m1.equals(m2, ABSOLUTE_ERROR);
    }

    private static final class TestData {

        private final Rotation3D rotation;
        private final List<Point3D> inputPoints = new ArrayList<>();
        private final List<Point3D> outputPoints = new ArrayList<>();
        private final BitSet inliers = new BitSet(N_POINTS);
        private final double[] residuals = new double[N_POINTS];

        private TestData(final Rotation3D rotation) {
            this.rotation = rotation;
            final var randomizer = new UniformRandomizer(new Random(SEED));
            for (var i = 0; i < N_POINTS; i++) {
                final var point = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                inputPoints.add(point);
                outputPoints.add(rotation.rotate(point));
            }
            inliers.set(0, N_POINTS);
        }
    }
}
