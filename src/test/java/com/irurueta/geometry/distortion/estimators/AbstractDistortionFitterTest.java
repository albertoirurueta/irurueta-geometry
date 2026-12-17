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

import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import org.junit.jupiter.api.Test;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests shared by the fitters of the models that are linear in their parameters.
 */
abstract class AbstractDistortionFitterTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final long SEED = 123456L;

    protected abstract DistortionFitter createFitter();

    protected abstract DistortionKind expectedKind();

    protected abstract int expectedMinNumberOfPoints();

    protected abstract double[] parameters();

    @Test
    void getKind_whenCalled_returnsKind() {
        assertEquals(expectedKind(), createFitter().getKind());
    }

    @Test
    void getMinNumberOfPoints_whenCalled_returnsMinimum() {
        assertEquals(expectedMinNumberOfPoints(), createFitter().getMinNumberOfPoints());
    }

    @Test
    void fit_whenExactPoints_recoversParameters() throws DistortionException, DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), 50, SEED);
        final var fitter = createFitter();

        final var result = fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 50);

        assertArrayEquals(parameters(), result, ABSOLUTE_ERROR);
    }

    @Test
    void fit_whenMinimumNumberOfPoints_recoversParameters() throws DistortionException,
            DistortionEstimatorException {
        final var min = expectedMinNumberOfPoints();
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), min + 10, SEED);

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, min);

        assertArrayEquals(parameters(), result, ABSOLUTE_ERROR);
    }

    @Test
    void fit_whenLessThanMinimumNumberOfPoints_throwsDistortionEstimatorException() throws DistortionException {
        final var min = expectedMinNumberOfPoints();
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), min + 10, SEED);
        final var fitter = createFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, null, min - 1));
    }

    @Test
    void fit_whenWeightsAreOnes_returnsSameAsWithoutWeights() throws DistortionException,
            DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), 30, SEED);
        final var weights = new double[30];
        Arrays.fill(weights, 1.0);
        final var fitter = createFitter();

        final var expected = fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 30);
        final var result = fitter.fit(points.ux, points.uy, points.dx, points.dy, weights, 30);

        assertArrayEquals(expected, result, 0.0);
    }

    @Test
    void fit_whenWrongPointHasZeroWeight_ignoresIt() throws DistortionException, DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), 31, SEED);
        points.dx[30] += 0.5;
        points.dy[30] -= 0.3;
        final var weights = new double[31];
        Arrays.fill(weights, 1.0);
        weights[30] = 0.0;

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, weights, 31);

        assertArrayEquals(parameters(), result, ABSOLUTE_ERROR);
    }

    @Test
    void fit_whenPointsAtOriginAndOnAxes_returnsFiniteParameters() throws DistortionException,
            DistortionEstimatorException {
        final var random = DistortionFitterTestSupport.random(expectedKind(), parameters(), 20, SEED);
        final var ux = new double[26];
        final var uy = new double[26];
        System.arraycopy(random.ux, 0, ux, 0, 20);
        System.arraycopy(random.uy, 0, uy, 0, 20);
        // origin, and points on both axes
        ux[20] = 0.0;
        uy[20] = 0.0;
        ux[21] = 0.3;
        uy[21] = 0.0;
        ux[22] = -0.5;
        uy[22] = 0.0;
        ux[23] = 0.0;
        uy[23] = 0.4;
        ux[24] = 0.0;
        uy[24] = -0.6;
        ux[25] = 0.0;
        uy[25] = 0.0;
        final var points = DistortionFitterTestSupport.distort(expectedKind(), parameters(), ux, uy);

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 26);

        assertTrue(Arrays.stream(result).allMatch(Double::isFinite));
        assertArrayEquals(parameters(), result, ABSOLUTE_ERROR);
    }

    @Test
    void fit_whenOnlyPointsAtOrigin_throwsDistortionEstimatorException() throws DistortionException {
        final var n = expectedMinNumberOfPoints() + 3;
        final var points = DistortionFitterTestSupport.distort(expectedKind(), parameters(), new double[n],
                new double[n]);
        final var fitter = createFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, null, n));
    }

    @Test
    void fit_whenAllWeightsAreZero_throwsDistortionEstimatorException() throws DistortionException {
        final var n = expectedMinNumberOfPoints() + 3;
        final var points = DistortionFitterTestSupport.random(expectedKind(), parameters(), n, SEED);
        final var weights = new double[n];
        final var fitter = createFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, weights, n));
    }
}
