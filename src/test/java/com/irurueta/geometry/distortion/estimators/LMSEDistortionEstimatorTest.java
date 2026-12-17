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
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link LMSEDistortionEstimator} and of the common behaviour of {@link DistortionEstimator}.
 */
class LMSEDistortionEstimatorTest implements DistortionEstimatorListener {

    private static final long SEED = 24680L;

    private static final double NOISE = 1e-3;

    private static final int NUM_NOISY_POINTS = 500;

    private int starts;

    private int ends;

    @Override
    public void onEstimateStart(final DistortionEstimator estimator) {
        starts++;
    }

    @Override
    public void onEstimateEnd(final DistortionEstimator estimator) {
        ends++;
    }

    @Override
    public void onEstimationProgressChange(final DistortionEstimator estimator, final float progress) {
        // no action needed
    }

    @Test
    void constructor_whenKindOnly_isNotReady() {
        final var estimator = new LMSEDistortionEstimator(DistortionKind.BROWN_CONRADY_DISTORTION);

        assertEquals(DistortionKind.BROWN_CONRADY_DISTORTION, estimator.getKind());
        assertNull(estimator.getListener());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(3, estimator.getMinNumberOfPoints());
        assertEquals(DistortionEstimatorType.LMSE_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenKindAndListener_setsListener() {
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION, this);

        assertSame(this, estimator.getListener());
    }

    @Test
    void constructor_whenPoints_isReady() throws DistortionException {
        final var data = DistortionTestData.generate(DistortionKind.KANNALA_BRANDT_DISTORTION, 10, 0.0, SEED);

        final var estimator = new LMSEDistortionEstimator(DistortionKind.KANNALA_BRANDT_DISTORTION,
                data.distortedPoints(), data.undistortedPoints());
        final var estimator2 = new LMSEDistortionEstimator(DistortionKind.KANNALA_BRANDT_DISTORTION,
                data.distortedPoints(), data.undistortedPoints(), this);

        assertTrue(estimator.isReady());
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertSame(data.undistortedPoints(), estimator.getUndistortedPoints());
        assertTrue(estimator2.isReady());
        assertSame(this, estimator2.getListener());
    }

    @Test
    void constructor_whenInvalidKind_throwsIllegalArgumentException() {
        final var e = assertThrows(IllegalArgumentException.class,
                () -> new LMSEDistortionEstimator(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertTrue(e.getMessage().contains("RadialDistortionEstimator"));
        assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(null));
        assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(null, this));
    }

    @Test
    void constructor_whenInvalidPoints_throwsIllegalArgumentException() throws DistortionException {
        final var data = DistortionTestData.generate(DistortionKind.BROWN_CONRADY_DISTORTION, 10, 0.0, SEED);
        final var kind = DistortionKind.BROWN_CONRADY_DISTORTION;
        final var two = data.distortedPoints().subList(0, 2);
        final var three = data.undistortedPoints().subList(0, 3);

        assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(kind, null, three));
        assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(kind, three, null));
        assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(kind, two, three));
        assertThrows(IllegalArgumentException.class,
                () -> new LMSEDistortionEstimator(kind, two, two, this));
    }

    @Test
    void setKind_whenChanged_keepsPointsAndChecksMinimumOfCurrentKind() throws DistortionException, LockedException {
        final var data = DistortionTestData.generate(DistortionKind.DIVISION_DISTORTION, 4, 0.0, SEED);
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION,
                data.distortedPoints(), data.undistortedPoints());
        assertTrue(estimator.isReady());

        estimator.setKind(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION);

        assertEquals(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION, estimator.getKind());
        assertEquals(6, estimator.getMinNumberOfPoints());
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertFalse(estimator.isReady());
        assertThrows(IllegalArgumentException.class, () -> estimator.setKind(null));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setKind(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertEquals(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION, estimator.getKind());
    }

    @Test
    void getMinNumberOfPoints_whenStatic_returnsMinimumOfEachKind() {
        assertEquals(3, DistortionEstimator.getMinNumberOfPoints(DistortionKind.BROWN_CONRADY_DISTORTION));
        assertEquals(4, DistortionEstimator.getMinNumberOfPoints(DistortionKind.KANNALA_BRANDT_DISTORTION));
        assertEquals(6, DistortionEstimator.getMinNumberOfPoints(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION));
        assertEquals(1, DistortionEstimator.getMinNumberOfPoints(DistortionKind.DIVISION_DISTORTION));
        assertEquals(6, DistortionEstimator.getMinNumberOfPoints(DistortionKind.RATIONAL_DISTORTION));
        assertEquals(1, DistortionEstimator.getMinNumberOfPoints(DistortionKind.FIELD_OF_VIEW_DISTORTION));
        assertThrows(IllegalArgumentException.class,
                () -> DistortionEstimator.getMinNumberOfPoints(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertThrows(IllegalArgumentException.class, () -> DistortionEstimator.getMinNumberOfPoints(null));
    }

    @Test
    void create_whenKindAndType_returnsEstimatorOfType() {
        final var kind = DistortionKind.RATIONAL_DISTORTION;

        assertInstanceOf(LMSEDistortionEstimator.class, DistortionEstimator.create(kind));
        assertInstanceOf(LMSEDistortionEstimator.class,
                DistortionEstimator.create(kind, DistortionEstimatorType.LMSE_DISTORTION_ESTIMATOR));
        final var weighted = DistortionEstimator.create(kind, DistortionEstimatorType.WEIGHTED_DISTORTION_ESTIMATOR);
        assertInstanceOf(WeightedDistortionEstimator.class, weighted);
        assertEquals(kind, weighted.getKind());
        assertEquals(DistortionEstimatorType.LMSE_DISTORTION_ESTIMATOR, DistortionEstimator.DEFAULT_ESTIMATOR_TYPE);
        assertThrows(IllegalArgumentException.class, () -> DistortionEstimator.create(null));
    }

    @Test
    void setPoints_whenValid_setsPoints() throws DistortionException, LockedException {
        final var data = DistortionTestData.generate(DistortionKind.DIVISION_DISTORTION, 5, 0.0, SEED);
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION);

        estimator.setPoints(data.distortedPoints(), data.undistortedPoints());

        assertTrue(estimator.isReady());
        assertTrue(estimator.areValidPoints(data.distortedPoints(), data.undistortedPoints()));
        assertFalse(estimator.areValidPoints(null, data.undistortedPoints()));
        assertFalse(estimator.areValidPoints(data.distortedPoints(), null));
        assertFalse(estimator.areValidPoints(data.distortedPoints(), new ArrayList<>()));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPoints(data.distortedPoints(), new ArrayList<>()));
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
    }

    @Test
    void setListener_whenCalled_setsListener() throws LockedException {
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION);

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
    }

    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION);

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    @Test
    void estimate_whenLocked_throwsLockedExceptionAndSettersToo() throws DistortionException {
        final var data = DistortionTestData.generate(DistortionKind.DIVISION_DISTORTION, 5, 0.0, SEED);
        final var holder = new LMSEDistortionEstimator[1];
        final var checks = new boolean[1];
        final DistortionEstimatorListener listener = new DistortionEstimatorListener() {
            @Override
            public void onEstimateStart(final DistortionEstimator estimator) {
                final var e = holder[0];
                checks[0] = e.isLocked();
                assertThrows(LockedException.class, e::estimate);
                assertThrows(LockedException.class, () -> e.setKind(DistortionKind.BROWN_CONRADY_DISTORTION));
                assertThrows(LockedException.class, () -> e.setListener(null));
                assertThrows(LockedException.class,
                        () -> e.setPoints(data.distortedPoints(), data.undistortedPoints()));
            }

            @Override
            public void onEstimateEnd(final DistortionEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimationProgressChange(final DistortionEstimator estimator, final float progress) {
                // no action needed
            }
        };
        holder[0] = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION, data.distortedPoints(),
                data.undistortedPoints(), listener);

        assertDoesNotThrowEstimate(holder[0]);

        assertTrue(checks[0]);
        assertFalse(holder[0].isLocked());
    }

    @Test
    void estimate_whenListener_notifiesStartAndEnd() throws Exception {
        final var data = DistortionTestData.generate(DistortionKind.DIVISION_DISTORTION, 5, 0.0, SEED);
        starts = 0;
        ends = 0;
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION,
                data.distortedPoints(), data.undistortedPoints(), this);

        estimator.estimate();

        assertEquals(1, starts);
        assertEquals(1, ends);
    }

    @Test
    void estimate_whenNumericalFailure_throwsDistortionEstimatorExceptionAndUnlocks() {
        final List<Point2D> points = new ArrayList<>();
        for (var i = 0; i < 5; i++) {
            points.add(new InhomogeneousPoint2D(0.0, 0.0));
        }
        final var estimator = new LMSEDistortionEstimator(DistortionKind.DIVISION_DISTORTION, points, points);

        assertThrows(DistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, names = "BROWN_RADIAL_DISTORTION", mode = EnumSource.Mode.EXCLUDE)
    void estimate_whenExactPoints_recoversMapping(final DistortionKind kind) throws Exception {
        final var data = DistortionTestData.generate(kind, 50, 0.0, SEED);
        final var estimator = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        final var result = estimator.estimate();

        assertEquals(kind, result.getKind());
        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 1e-6);
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, names = "BROWN_RADIAL_DISTORTION", mode = EnumSource.Mode.EXCLUDE)
    void estimate_whenMinimumNumberOfPoints_returnsResultAndOneLessThrows(final DistortionKind kind)
            throws Exception {
        final var min = DistortionEstimator.getMinNumberOfPoints(kind);
        final var data = DistortionTestData.generate(kind, min, 0.0, SEED);
        final var estimator = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        final var result = estimator.estimate();

        assertEquals(kind, result.getKind());
        if (min > 1) {
            final var lessD = data.distortedPoints().subList(0, min - 1);
            final var lessU = data.undistortedPoints().subList(0, min - 1);
            assertThrows(IllegalArgumentException.class, () -> new LMSEDistortionEstimator(kind, lessD, lessU));
        }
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
        final var estimator = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        final var result = estimator.estimate();

        assertTrue(Arrays.stream(result.getParameters()).allMatch(Double::isFinite));
        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 1e-6);
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, names = "BROWN_RADIAL_DISTORTION", mode = EnumSource.Mode.EXCLUDE)
    void estimate_whenOnlyPointsAtOrigin_throwsDistortionEstimatorException(final DistortionKind kind)
            throws Exception {
        final var data = DistortionTestData.fromUndistorted(kind, DistortionTestData.parameters(kind),
                new double[10], new double[10]);
        final var estimator = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        assertThrows(DistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @ParameterizedTest
    @MethodSource("kindsAndNoise")
    void estimate_whenNoisyPoints_errorIsBelowHalfTheNoise(final DistortionKind kind, final double noise)
            throws Exception {
        final var data = DistortionTestData.generate(kind, NUM_NOISY_POINTS, noise, SEED);
        final var estimator = new LMSEDistortionEstimator(kind, data.distortedPoints(), data.undistortedPoints());

        final NormalizedDistortion result = estimator.estimate();

        assertTrue(DistortionTestData.rmsError(kind, result.getParameters(), data.parameters()) < 0.5 * noise);
    }

    private static void assertDoesNotThrowEstimate(final DistortionEstimator estimator) {
        try {
            estimator.estimate();
        } catch (final Exception e) {
            throw new IllegalStateException(e);
        }
    }

    private static Stream<org.junit.jupiter.params.provider.Arguments> kindsAndNoise() {
        return Arrays.stream(DistortionTestData.kinds()).flatMap(kind -> Stream.of(1e-4, NOISE, 1e-2)
                .map(noise -> org.junit.jupiter.params.provider.Arguments.of(kind, noise)));
    }
}
