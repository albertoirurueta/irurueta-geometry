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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.Arrays;
import java.util.Random;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link RationalDistortionFitter}. Results are compared by the points that they distort and not by their
 * parameters, because different parameters can give the same mapping.
 */
class RationalDistortionFitterTest {

    private static final double[] GENERAL = {-0.2, 0.05, 0.001, -0.002, 0.01, 0.05, 0.02, 0.01};

    private static final double[] STRONG_DENOMINATOR = {0.1, -0.03, -0.002, 0.003, 0.005, 0.3, 0.1, 0.05};

    private static final double[] NO_DENOMINATOR = {-0.15, 0.02, 0.002, 0.001, 0.003, 0.0, 0.0, 0.0};

    private static final double EXACT_ERROR = 1e-6;

    private static final long SEED = 987654L;

    private static final int NUM_NOISY_POINTS = 500;

    private static final int NUM_TEST_POINTS = 400;

    @Test
    void getKind_whenCalled_returnsRationalDistortion() {
        assertEquals(DistortionKind.RATIONAL_DISTORTION, new RationalDistortionFitter().getKind());
    }

    @Test
    void getMinNumberOfPoints_whenCalled_returnsSix() {
        assertEquals(6, new RationalDistortionFitter().getMinNumberOfPoints());
    }

    @ParameterizedTest
    @MethodSource("parameterSets")
    void fit_whenExactPoints_distortsPointsAsModel(final double[] parameters) throws DistortionException,
            DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, parameters, 50,
                SEED);

        final var result = new RationalDistortionFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 50);

        assertTrue(rmsError(result, parameters, SEED + 1) < EXACT_ERROR);
        assertTrue(denominatorIsPositive(result));
    }

    @ParameterizedTest
    @MethodSource("parameterSets")
    void fit_whenSixSevenAndEightExactPoints_distortsPointsAsModel(final double[] parameters)
            throws DistortionException, DistortionEstimatorException {
        for (var n = 6; n <= 8; n++) {
            final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, parameters,
                    n, SEED + n);

            final var result = new RationalDistortionFitter().fit(points.ux, points.uy, points.dx, points.dy, null,
                    n);

            assertTrue(rmsError(result, parameters, SEED + 1) < EXACT_ERROR, "n = " + n);
            assertTrue(denominatorIsPositive(result), "n = " + n);
        }
    }

    @ParameterizedTest
    @MethodSource("noisyCases")
    void fit_whenNoisyPoints_errorIsBelowHalfTheNoise(final double[] parametersAndNoise)
            throws DistortionException, DistortionEstimatorException {
        final var parameters = Arrays.copyOf(parametersAndNoise, 8);
        final var noise = parametersAndNoise[8];
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, parameters,
                NUM_NOISY_POINTS, SEED);
        final var random = new Random(SEED + 2);
        for (var i = 0; i < NUM_NOISY_POINTS; i++) {
            points.dx[i] += noise * random.nextGaussian();
            points.dy[i] += noise * random.nextGaussian();
        }

        final var result = new RationalDistortionFitter().fit(points.ux, points.uy, points.dx, points.dy, null,
                NUM_NOISY_POINTS);

        assertTrue(rmsError(result, parameters, SEED + 1) < 0.5 * noise);
        assertTrue(denominatorIsPositive(result));
    }

    @Test
    void fit_whenLessThanSixPoints_throwsDistortionEstimatorException() throws DistortionException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, GENERAL, 20,
                SEED);
        final var fitter = new RationalDistortionFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 5));
    }

    @Test
    void fit_whenLessThanSixPointsHaveNonZeroWeight_throwsDistortionEstimatorException()
            throws DistortionException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, GENERAL, 10,
                SEED);
        final var weights = new double[10];
        Arrays.fill(weights, 0, 5, 1.0);
        final var fitter = new RationalDistortionFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, weights, 10));
    }

    @Test
    void fit_whenWrongPointHasZeroWeight_ignoresIt() throws DistortionException, DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, GENERAL, 31,
                SEED);
        points.dx[30] += 0.5;
        points.dy[30] -= 0.3;
        final var weights = new double[31];
        Arrays.fill(weights, 1.0);
        weights[30] = 0.0;

        final var result = new RationalDistortionFitter().fit(points.ux, points.uy, points.dx, points.dy, weights,
                31);

        assertTrue(rmsError(result, GENERAL, SEED + 1) < EXACT_ERROR);
    }

    @Test
    void fit_whenWeightsAreOnes_returnsSameAsWithoutWeights() throws DistortionException,
            DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, GENERAL, 30,
                SEED);
        final var weights = new double[30];
        Arrays.fill(weights, 1.0);
        final var fitter = new RationalDistortionFitter();

        final var expected = fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 30);
        final var result = fitter.fit(points.ux, points.uy, points.dx, points.dy, weights, 30);

        assertTrue(Arrays.equals(expected, result));
    }

    @Test
    void fit_whenPointsAtOriginAndOnAxes_returnsFiniteParametersWithNoNaN() throws DistortionException,
            DistortionEstimatorException {
        final var random = DistortionFitterTestSupport.random(DistortionKind.RATIONAL_DISTORTION, GENERAL, 20,
                SEED);
        final var ux = Arrays.copyOf(random.ux, 26);
        final var uy = Arrays.copyOf(random.uy, 26);
        // origin, and points on both axes
        ux[21] = 0.3;
        ux[22] = -0.5;
        uy[23] = 0.4;
        uy[24] = -0.6;
        final var points = DistortionFitterTestSupport.distort(DistortionKind.RATIONAL_DISTORTION, GENERAL, ux, uy);

        final var result = new RationalDistortionFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 26);

        assertTrue(Arrays.stream(result).allMatch(Double::isFinite));
        assertTrue(rmsError(result, GENERAL, SEED + 1) < EXACT_ERROR);
    }

    @Test
    void fit_whenOnlyPointsAtOrigin_throwsDistortionEstimatorException() throws DistortionException {
        final var points = DistortionFitterTestSupport.distort(DistortionKind.RATIONAL_DISTORTION, GENERAL,
                new double[10], new double[10]);
        final var fitter = new RationalDistortionFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 10));
    }

    /**
     * Root mean square distance between the points distorted by the result and by the real parameters, at random
     * points of the same range used to generate the samples.
     */
    private static double rmsError(final double[] result, final double[] expected, final long seed)
            throws DistortionException {
        final var kind = DistortionKind.RATIONAL_DISTORTION;
        final var expectedPoints = DistortionFitterTestSupport.random(kind, expected, NUM_TEST_POINTS, seed);
        final var resultPoints = DistortionFitterTestSupport.distort(kind, result, expectedPoints.ux,
                expectedPoints.uy);

        var sum = 0.0;
        for (var i = 0; i < NUM_TEST_POINTS; i++) {
            final var ex = resultPoints.dx[i] - expectedPoints.dx[i];
            final var ey = resultPoints.dy[i] - expectedPoints.dy[i];
            sum += ex * ex + ey * ey;
        }
        return Math.sqrt(sum / NUM_TEST_POINTS);
    }

    /**
     * Checks that the denominator is positive for all radii up to the maximum one used to generate points.
     */
    private static boolean denominatorIsPositive(final double[] parameters) {
        for (var r = 0.0; r <= 0.8; r += 0.01) {
            final var r2 = r * r;
            if (!(1.0 + parameters[5] * r2 + parameters[6] * r2 * r2 + parameters[7] * r2 * r2 * r2 > 0.0)) {
                return false;
            }
        }
        return true;
    }

    private static Stream<double[]> parameterSets() {
        return Stream.of(GENERAL, STRONG_DENOMINATOR, NO_DENOMINATOR);
    }

    private static Stream<double[]> noisyCases() {
        // parameters and noise
        return parameterSets().flatMap(p -> Stream.of(1e-4, 1e-3, 1e-2)
                .map(noise -> {
                    final var result = Arrays.copyOf(p, p.length + 1);
                    result[p.length] = noise;
                    return result;
                }));
    }
}
