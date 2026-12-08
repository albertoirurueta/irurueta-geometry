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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link PointCorrespondenceRotation2DRefiner}.
 */
class PointCorrespondenceRotation2DRefinerTest {

    private static final double MIN_RANDOM_VALUE = -1000.0;
    private static final double MAX_RANDOM_VALUE = 1000.0;

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double PERTURBATION_RADIANS = 1e-2;

    private static final int N_POINTS = 50;

    private static final int TIMES = 50;

    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() {
        final var data = new TestData(0.5);

        var refiner = new PointCorrespondenceRotation2DRefiner();
        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());

        refiner = new PointCorrespondenceRotation2DRefiner(data.rotation, true, data.inliers, data.residuals,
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
        final var refiner = new PointCorrespondenceRotation2DRefiner();

        refiner.setRefinementStandardDeviation(2.5);

        assertEquals(2.5, refiner.getRefinementStandardDeviation(), 0.0);
    }

    @Test
    void refine_whenNotReady_throwsNotReadyException() {
        final var refiner = new PointCorrespondenceRotation2DRefiner();

        assertThrows(NotReadyException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    @Test
    void refine_whenInitialEstimationIsPerturbed_convergesToExactRotation()
            throws LockedException, NotReadyException, RefinerException {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var theta = randomizer.nextDouble(-Math.PI, Math.PI);
            final var data = new TestData(theta);
            final var initial = new Rotation2D(theta + PERTURBATION_RADIANS);

            final var refiner = new PointCorrespondenceRotation2DRefiner(initial, false, data.inliers,
                    data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

            final var result = new Rotation2D();
            assertTrue(refiner.refine(result));
            assertEquals(theta, result.getTheta(), ABSOLUTE_ERROR);
            assertEquals(theta + PERTURBATION_RADIANS, initial.getTheta(), 0.0);

            final var result2 = refiner.refine();
            assertEquals(theta, result2.getTheta(), ABSOLUTE_ERROR);
            assertFalse(refiner.isLocked());
        }
    }

    @Test
    void refine_whenCovarianceIsKept_returnsOneByOneCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var data = new TestData(0.7);
        final var refiner = new PointCorrespondenceRotation2DRefiner(new Rotation2D(0.7 + PERTURBATION_RADIANS),
                true, data.inliers, data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

        refiner.refine();

        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(1, covariance.getRows());
        assertEquals(1, covariance.getColumns());
    }

    @Test
    void refine_whenCovarianceIsNotKept_returnsNullCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var data = new TestData(0.7);
        final var refiner = new PointCorrespondenceRotation2DRefiner(new Rotation2D(0.7 + PERTURBATION_RADIANS),
                false, data.inliers, data.residuals, N_POINTS, data.inputPoints, data.outputPoints, 1.0);

        refiner.refine();

        assertNull(refiner.getCovariance());
    }

    @Test
    void refine_whenSamplesAreInvalid_throwsRefinerExceptionAndUnlocks() {
        final var data = new TestData(0.7);
        final var samples1 = new ArrayList<Point2D>(data.inputPoints);
        samples1.set(3, null);
        final var refiner = new PointCorrespondenceRotation2DRefiner(new Rotation2D(0.7), false, data.inliers,
                data.residuals, N_POINTS, samples1, data.outputPoints, 1.0);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    private static final class TestData {

        private final Rotation2D rotation;
        private final List<Point2D> inputPoints = new ArrayList<>();
        private final List<Point2D> outputPoints = new ArrayList<>();
        private final BitSet inliers = new BitSet(N_POINTS);
        private final double[] residuals = new double[N_POINTS];

        private TestData(final double theta) {
            rotation = new Rotation2D(theta);
            final var randomizer = new UniformRandomizer();
            for (var i = 0; i < N_POINTS; i++) {
                final var point = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                inputPoints.add(point);
                outputPoints.add(rotation.rotate(point));
            }
            inliers.set(0, N_POINTS);
        }
    }
}
