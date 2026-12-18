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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Random;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link WeightedDistortionEstimator}.
 */
class WeightedDistortionEstimatorTest {

    private static final long SEED = 13579L;

    private static final int NUM_NOISY_POINTS = 500;

    private static final DistortionKind BROWN_CONRADY = DistortionKind.BROWN_CONRADY_DISTORTION;

    @Test
    void constructor_whenKindOnly_hasDefaults() {
        final var estimator = new WeightedDistortionEstimator(DistortionKind.DIVISION_DISTORTION);

        assertEquals(DistortionKind.DIVISION_DISTORTION, estimator.getKind());
        assertNull(estimator.getWeights());
        assertFalse(estimator.areWeightsAvailable());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(WeightedDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertEquals(DistortionEstimatorType.WEIGHTED_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenKindAndListener_setsListener() {
        final var listener = new NoOpListener();

        final var estimator = new WeightedDistortionEstimator(DistortionKind.DIVISION_DISTORTION, listener);

        assertSame(listener, estimator.getListener());
    }

    @Test
    void constructor_whenPointsAndWeights_isReady() throws DistortionException {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 10, 0.0, SEED);
        final var weights = ones(10);
        final var listener = new NoOpListener();

        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), weights);
        final var estimator2 = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), weights, listener);

        assertTrue(estimator.isReady());
        assertSame(weights, estimator.getWeights());
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertTrue(estimator2.isReady());
        assertSame(listener, estimator2.getListener());
    }

    @Test
    void constructor_whenInvalidArguments_throwsIllegalArgumentException() throws DistortionException {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 10, 0.0, SEED);
        final var d = data.distortedPoints();
        final var u = data.undistortedPoints();

        assertThrows(IllegalArgumentException.class,
                () -> new WeightedDistortionEstimator(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertThrows(IllegalArgumentException.class, () -> new WeightedDistortionEstimator(null, new NoOpListener()));
        assertThrows(IllegalArgumentException.class, () -> new WeightedDistortionEstimator(BROWN_CONRADY, d, u, null));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedDistortionEstimator(BROWN_CONRADY, d, u, ones(9)));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedDistortionEstimator(BROWN_CONRADY, d, u.subList(0, 9), ones(10)));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedDistortionEstimator(BROWN_CONRADY, d.subList(0, 2), u.subList(0, 2), ones(2),
                        new NoOpListener()));
    }

    @Test
    void setPointsAndWeights_whenValid_setsThem() throws DistortionException, LockedException {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 10, 0.0, SEED);
        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY);

        estimator.setPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), ones(10));

        assertTrue(estimator.isReady());
        assertTrue(estimator.areValidPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), ones(10)));
        assertFalse(estimator.areValidPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), null));
        assertFalse(estimator.areValidPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), ones(3)));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), ones(3)));
    }

    @Test
    void isReady_whenOnlyPointsAreSet_returnsFalse() throws DistortionException, LockedException {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 10, 0.0, SEED);
        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY);

        estimator.setPoints(data.distortedPoints(), data.undistortedPoints());

        assertFalse(estimator.isReady());
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    @Test
    void setMaxPoints_whenValueIsSmallerThanMinimum_throwsIllegalArgumentException() throws LockedException {
        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY);

        estimator.setMaxPoints(3);

        assertEquals(3, estimator.getMaxPoints());
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxPoints(2));
        assertEquals(3, estimator.getMaxPoints());
    }

    @Test
    void setKind_whenMaxPointsIsSmallerThanNewMinimum_increasesMaxPoints() throws LockedException {
        final var estimator = new WeightedDistortionEstimator(DistortionKind.DIVISION_DISTORTION);
        estimator.setMaxPoints(1);

        estimator.setKind(DistortionKind.RATIONAL_DISTORTION);

        assertEquals(6, estimator.getMaxPoints());
        estimator.setKind(DistortionKind.DIVISION_DISTORTION);
        assertEquals(6, estimator.getMaxPoints());
    }

    @Test
    void setSortWeightsEnabled_whenCalled_changesValue() throws LockedException {
        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY);

        estimator.setSortWeightsEnabled(false);

        assertFalse(estimator.isSortWeightsEnabled());
    }

    @Test
    void setters_whenLocked_throwLockedException() throws DistortionException {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 10, 0.0, SEED);
        final var holder = new WeightedDistortionEstimator[1];
        final var checks = new int[1];
        final var listener = new NoOpListener() {
            @Override
            public void onEstimateStart(final DistortionEstimator estimator) {
                final var e = holder[0];
                assertTrue(e.isLocked());
                assertThrows(LockedException.class, e::estimate);
                assertThrows(LockedException.class, () -> e.setMaxPoints(10));
                assertThrows(LockedException.class, () -> e.setSortWeightsEnabled(false));
                assertThrows(LockedException.class,
                        () -> e.setPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), ones(10)));
                checks[0]++;
            }
        };
        holder[0] = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), ones(10), listener);

        try {
            holder[0].estimate();
        } catch (final Exception e) {
            throw new IllegalStateException(e);
        }

        assertEquals(1, checks[0]);
        assertFalse(holder[0].isLocked());
    }

    @Test
    void estimate_whenAllPointsAtOrigin_throwsDistortionEstimatorExceptionAndUnlocks() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 5; i++) {
            points.add(new InhomogeneousPoint2D(0.0, 0.0));
        }
        final var estimator = new WeightedDistortionEstimator(DistortionKind.DIVISION_DISTORTION, points, points,
                ones(5));

        assertThrows(DistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenFewerSelectedPointsThanMinimum_throwsDistortionEstimatorException()
            throws DistortionException, LockedException {
        final var data = DistortionTestData.generate(DistortionKind.RATIONAL_DISTORTION, 10, 0.0, SEED);
        final var estimator = new WeightedDistortionEstimator(DistortionKind.RATIONAL_DISTORTION,
                data.distortedPoints(), data.undistortedPoints(), ones(10));
        estimator.setMaxPoints(6);
        final var weights = new double[10];
        weights[0] = 1.0;
        weights[1] = 1.0;
        estimator.setPointsAndWeights(data.distortedPoints(), data.undistortedPoints(), weights);

        assertThrows(DistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, names = "BROWN_RADIAL_DISTORTION", mode = EnumSource.Mode.EXCLUDE)
    void estimate_whenExactPoints_recoversMapping(final DistortionKind kind) throws Exception {
        final var data = DistortionTestData.generate(kind, 50, 0.0, SEED);
        final var weights = randomWeights(50);
        final var estimator = new WeightedDistortionEstimator(kind, data.distortedPoints(),
                data.undistortedPoints(), weights);

        final var result = estimator.estimate();

        assertEquals(kind, result.getKind());
        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 1e-6);
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, names = "BROWN_RADIAL_DISTORTION", mode = EnumSource.Mode.EXCLUDE)
    void estimate_whenPointsAtOriginAndAxes_returnsFiniteResult(final DistortionKind kind) throws Exception {
        final var random = DistortionTestData.generate(kind, 20, 0.0, SEED);
        final var ux = new double[26];
        final var uy = new double[26];
        for (var i = 0; i < 20; i++) {
            ux[i] = random.undistortedPoints().get(i).getInhomX();
            uy[i] = random.undistortedPoints().get(i).getInhomY();
        }
        ux[21] = 0.3;
        ux[22] = -0.5;
        uy[23] = 0.4;
        uy[24] = -0.6;
        final var data = DistortionTestData.fromUndistorted(kind, random.parameters(), ux, uy);
        final var estimator = new WeightedDistortionEstimator(kind, data.distortedPoints(),
                data.undistortedPoints(), randomWeights(26));

        final var result = estimator.estimate();

        assertTrue(Arrays.stream(result.getParameters()).allMatch(Double::isFinite));
        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 1e-6);
    }

    @ParameterizedTest
    @MethodSource("kindsAndNoise")
    void estimate_whenNoisyPointsWithEqualWeights_errorIsBelowHalfTheNoiseAndEqualsLmse(final DistortionKind kind,
                                                                                         final double noise)
            throws Exception {
        final var data = DistortionTestData.generate(kind, NUM_NOISY_POINTS, noise, SEED);
        final var estimator = new WeightedDistortionEstimator(kind, data.distortedPoints(),
                data.undistortedPoints(), ones(NUM_NOISY_POINTS));
        estimator.setMaxPoints(NUM_NOISY_POINTS);
        final var lmse = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        final var result = estimator.estimate();
        final var expected = lmse.estimate();

        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 0.5 * noise);
        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), expected.getParameters()) < 1e-9);
    }

    @Test
    void estimate_whenWeightIsTwo_equalsRepeatingThePointFourTimes() throws Exception {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 30, 1e-3, SEED);
        final var weights = ones(30);
        weights[4] = 2.0;
        final var weighted = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), weights);
        final var d = new ArrayList<>(data.distortedPoints());
        final var u = new ArrayList<>(data.undistortedPoints());
        for (var i = 0; i < 3; i++) {
            d.add(data.distortedPoints().get(4));
            u.add(data.undistortedPoints().get(4));
        }
        final var repeated = new LMSEDistortionEstimator(BROWN_CONRADY, d, u);

        final var expected = repeated.estimate().getParameters();
        final var result = weighted.estimate().getParameters();

        assertArrayEquals(expected, result, 1e-9);
    }

    @Test
    void estimate_whenAllWeightsAreScaled_resultDoesNotChange() throws Exception {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 40, 1e-3, SEED);
        final var weights = randomWeights(40);
        final var scaled = new double[40];
        for (var i = 0; i < 40; i++) {
            scaled[i] = 17.5 * weights[i];
        }

        final var result = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), weights).estimate().getParameters();
        final var result2 = new WeightedDistortionEstimator(BROWN_CONRADY, data.distortedPoints(),
                data.undistortedPoints(), scaled).estimate().getParameters();

        assertArrayEquals(result, result2, 1e-9);
    }

    @Test
    void estimate_whenWeightOfWrongPointIncreases_resultMovesTowardsIt() throws Exception {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 40, 0.0, SEED);
        final var wrong = data.undistortedPoints().get(0);
        final var distortedPoints = new ArrayList<>(data.distortedPoints());
        distortedPoints.set(0, new InhomogeneousPoint2D(data.distortedPoints().get(0).getInhomX() + 0.05,
                data.distortedPoints().get(0).getInhomY() - 0.05));

        var previous = Double.MAX_VALUE;
        for (final var weight : new double[]{1.0, 10.0, 100.0}) {
            final var weights = ones(40);
            weights[0] = weight;
            final var result = new WeightedDistortionEstimator(BROWN_CONRADY, distortedPoints,
                    data.undistortedPoints(), weights).estimate();
            final var predicted = result.distort(wrong);
            final var distance = predicted.distanceTo(distortedPoints.get(0));

            assertTrue(distance < previous);
            previous = distance;
        }
    }

    @Test
    void estimate_whenHalfOfPointsHaveTenTimesMoreNoise_inverseSigmaWeightsAreBetterThanEqualWeights()
            throws Exception {
        final var sigma = 1e-3;
        final var clean = DistortionTestData.generate(BROWN_CONRADY, NUM_NOISY_POINTS, 0.0, SEED);
        final var random = new Random(SEED);
        final var distorted = new ArrayList<Point2D>();
        final var weights = new double[NUM_NOISY_POINTS];
        for (var i = 0; i < NUM_NOISY_POINTS; i++) {
            final var s = i % 2 == 0 ? sigma : 10.0 * sigma;
            weights[i] = 1.0 / s;
            distorted.add(new InhomogeneousPoint2D(clean.exactPoints().get(i).getInhomX() + s * random.nextGaussian(),
                    clean.exactPoints().get(i).getInhomY() + s * random.nextGaussian()));
        }
        final var weighted = new WeightedDistortionEstimator(BROWN_CONRADY, distorted, clean.undistortedPoints(),
                weights);
        weighted.setMaxPoints(NUM_NOISY_POINTS);
        final var equal = new LMSEDistortionEstimator(BROWN_CONRADY, distorted, clean.undistortedPoints());

        final var weightedError = DistortionTestData.rmsError(BROWN_CONRADY, weighted.estimate().getParameters(),
                clean.parameters());
        final var equalError = DistortionTestData.rmsError(BROWN_CONRADY, equal.estimate().getParameters(),
                clean.parameters());

        assertTrue(weightedError < equalError);
    }

    @Test
    void estimate_whenMoreThanMaxPoints_usesOnlyPointsWithLargestWeights() throws Exception {
        final var data = DistortionTestData.generate(BROWN_CONRADY, 60, 0.0, SEED);
        final var distorted = new ArrayList<>(data.distortedPoints());
        final var weights = ones(60);
        // 10 wrong points with the smallest weights must be discarded
        for (var i = 0; i < 10; i++) {
            distorted.set(i, new InhomogeneousPoint2D(distorted.get(i).getInhomX() + 0.1, distorted.get(i).getInhomY()));
            weights[i] = 0.1;
        }
        final var estimator = new WeightedDistortionEstimator(BROWN_CONRADY, distorted, data.undistortedPoints(),
                weights);
        estimator.setMaxPoints(50);

        final var result = estimator.estimate();

        assertTrue(DistortionTestData.rmsError(BROWN_CONRADY, result.getParameters(), data.parameters()) < 1e-6);
    }

    private static double[] ones(final int n) {
        final var result = new double[n];
        Arrays.fill(result, 1.0);
        return result;
    }

    private static double[] randomWeights(final int n) {
        final var random = new Random(SEED);
        final var result = new double[n];
        for (var i = 0; i < n; i++) {
            result[i] = 0.5 + random.nextDouble();
        }
        return result;
    }

    private static Stream<Arguments> kindsAndNoise() {
        return Arrays.stream(DistortionTestData.kinds()).flatMap(kind -> Stream.of(1e-4, 1e-3, 1e-2)
                .map(noise -> Arguments.of(kind, noise)));
    }

    private static class NoOpListener implements DistortionEstimatorListener {
        @Override
        public void onEstimateStart(final DistortionEstimator estimator) {
            // no action needed
        }

        @Override
        public void onEstimateEnd(final DistortionEstimator estimator) {
            // no action needed
        }

        @Override
        public void onEstimationProgressChange(final DistortionEstimator estimator, final float progress) {
            // no action needed
        }
    }
}
