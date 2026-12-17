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

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link FieldOfViewDistortionFitter}.
 */
class FieldOfViewDistortionFitterTest extends AbstractDistortionFitterTest {

    private static final long SEED = 987654L;

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Override
    protected DistortionFitter createFitter() {
        return new FieldOfViewDistortionFitter();
    }

    @Override
    protected DistortionKind expectedKind() {
        return DistortionKind.FIELD_OF_VIEW_DISTORTION;
    }

    @Override
    protected int expectedMinNumberOfPoints() {
        return 1;
    }

    @Override
    protected double[] parameters() {
        return new double[]{1.2};
    }

    /**
     * Exact points recover values of omega from 0 to 3, including very small ones.
     */
    @Test
    void fit_whenExactPointsAndDifferentOmegas_recoversOmega() throws DistortionException,
            DistortionEstimatorException {
        final var omegas = new double[]{0.0, 1e-6, 1e-3, 0.01, 0.03, 0.1, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0};
        for (final var omega : omegas) {
            final var points = DistortionFitterTestSupport.random(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                    new double[]{omega}, 40, SEED);

            final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 40);

            assertEquals(1, result.length);
            assertEquals(omega, result[0], ABSOLUTE_ERROR, "omega " + omega);
        }
    }

    /**
     * A single point, below or above the radius where the distorted radius does not depend on omega, is enough.
     */
    @Test
    void fit_whenSinglePoint_recoversOmega() throws DistortionException, DistortionEstimatorException {
        for (final var radius : new double[]{0.2, 0.35, 0.7, 0.9}) {
            for (final var omega : new double[]{0.0, 1e-3, 0.7, 2.0, 3.0}) {
                final var points = DistortionFitterTestSupport.distort(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                        new double[]{omega}, new double[]{radius * 0.6}, new double[]{radius * 0.8});

                final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 1);

                assertEquals(omega, result[0], ABSOLUTE_ERROR, "radius " + radius + " omega " + omega);
            }
        }
    }

    /**
     * With noisy points the error of omega stays small.
     */
    @Test
    void fit_whenNoisyPoints_returnsApproximateOmega() throws DistortionException, DistortionEstimatorException {
        final var omega = 1.4;
        final var n = 500;
        final var noise = 1e-3;
        final var points = DistortionFitterTestSupport.random(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                new double[]{omega}, n, SEED);
        final var random = new Random(SEED);
        for (var i = 0; i < n; i++) {
            points.dx[i] += noise * random.nextGaussian();
            points.dy[i] += noise * random.nextGaussian();
        }

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, n);

        assertEquals(omega, result[0], 1e-2);
    }

    /**
     * The first n points are used and the rest ignored.
     */
    @Test
    void fit_whenFewerPointsThanArrayLength_usesOnlyFirstPoints() throws DistortionException,
            DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                new double[]{0.9}, 20, SEED);
        for (var i = 10; i < 20; i++) {
            points.dx[i] += 0.3;
        }

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 10);

        assertEquals(0.9, result[0], ABSOLUTE_ERROR);
    }

    /**
     * Points exactly at a radius of 0.5 carry no information about omega.
     */
    @Test
    void fit_whenAllPointsAtInvariantRadius_throwsDistortionEstimatorException() throws DistortionException {
        final var ux = new double[]{0.5, 0.0, -0.3, 0.4};
        final var uy = new double[]{0.0, -0.5, 0.4, -0.3};
        final var points = DistortionFitterTestSupport.distort(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                new double[]{1.0}, ux, uy);
        final var fitter = createFitter();

        assertThrows(DistortionEstimatorException.class,
                () -> fitter.fit(points.ux, points.uy, points.dx, points.dy, null, 4));
    }

    /**
     * Points at a radius of 0.5 are ignored when other points are available.
     */
    @Test
    void fit_whenSomePointsAtInvariantRadius_ignoresThem() throws DistortionException,
            DistortionEstimatorException {
        final var ux = new double[]{0.5, 0.0, 0.2, 0.0};
        final var uy = new double[]{0.0, -0.5, 0.1, 0.8};
        final var points = DistortionFitterTestSupport.distort(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                new double[]{1.7}, ux, uy);

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 4);

        assertEquals(1.7, result[0], ABSOLUTE_ERROR);
    }

    /**
     * Without distortion the result is zero, also with noise that makes the minimum lie at negative omega.
     */
    @Test
    void fit_whenPointsAreNotDistortedAndNoisy_returnsNonNegativeOmega() throws DistortionException,
            DistortionEstimatorException {
        final var points = DistortionFitterTestSupport.random(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                new double[]{0.0}, 200, SEED);
        final var random = new Random(SEED);
        for (var i = 0; i < 200; i++) {
            points.dx[i] += 1e-3 * random.nextGaussian();
            points.dy[i] += 1e-3 * random.nextGaussian();
        }

        final var result = createFitter().fit(points.ux, points.uy, points.dx, points.dy, null, 200);

        assertTrue(result[0] >= 0.0);
        assertTrue(result[0] < 0.2);
    }

    /**
     * The derivative of the cost matches finite differences, both with the series and with the closed form.
     */
    @Test
    void costDerivative_whenDifferentQ_matchesFiniteDifferences() {
        final var radii = new double[]{0.1, 0.3, 0.45, 0.7, 0.95};
        final var observed = new double[]{0.12, 0.28, 0.5, 0.6, 0.8};
        final var weights = new double[]{1.0, 2.0, 0.5, 1.5, 1.0};
        final var squared = new double[5];
        for (var i = 0; i < 5; i++) {
            squared[i] = weights[i] * weights[i];
        }

        for (final var q : new double[]{0.0, 1e-8, 1e-4, 5e-4, 2e-3, 0.5, 2.0, 5.0, 9.0}) {
            final var h = 1e-5 * Math.max(q, 1e-2);
            final var lower = Math.max(q - h, 0.0);
            final var upper = q + h;
            final var numeric = (FieldOfViewDistortionFitter.cost(upper, radii, observed, squared, 5)
                    - FieldOfViewDistortionFitter.cost(lower, radii, observed, squared, 5)) / (upper - lower);

            final var analytic = 2.0 * FieldOfViewDistortionFitter.costDerivative(q, radii, observed, squared, 5);

            assertEquals(numeric, analytic, 1e-5 * Math.max(1.0, Math.abs(analytic)), "q " + q);
        }
    }

    /**
     * Series and closed form of the distorted radius agree around the threshold of wide-angle points, whose series
     * error grows with the radius.
     */
    @Test
    void distortedRadius_whenWideAnglePointAroundSeriesThreshold_isContinuous() {
        for (final var r : new double[]{2.0, 10.0, 20.0, 50.0}) {
            final var threshold = FieldOfViewDistortionFitter.SERIES_THRESHOLD / (r * r);
            final var below = Math.nextDown(threshold);
            final var value = FieldOfViewDistortionFitter.distortedRadius(r, threshold);
            final var derivative = FieldOfViewDistortionFitter.distortedRadiusDerivative(r, threshold);
            assertEquals(value, FieldOfViewDistortionFitter.distortedRadius(r, below), 1e-13 * value, "r " + r);
            assertEquals(derivative, FieldOfViewDistortionFitter.distortedRadiusDerivative(r, below),
                    1e-10 * Math.abs(derivative), "r " + r);

            // just below the threshold of q alone, the closed form is used and matches the exact radius
            final var q = Math.nextDown(FieldOfViewDistortionFitter.SERIES_THRESHOLD);
            final var omega = Math.sqrt(q);
            final var expected = Math.atan(2.0 * r * Math.tan(omega / 2.0)) / omega;
            assertEquals(expected, FieldOfViewDistortionFitter.distortedRadius(r, q), 1e-13 * expected, "r " + r);
        }
    }

    /**
     * Fitting exact points with radii up to 20 recovers omega, for an omega close to the series threshold.
     */
    @Test
    void fit_whenExactWideAnglePoints_recoversOmega() throws DistortionEstimatorException {
        final var omega = Math.sqrt(FieldOfViewDistortionFitter.SERIES_THRESHOLD) * 0.9;
        final var n = 40;
        final var ux = new double[n];
        final var uy = new double[n];
        final var dx = new double[n];
        final var dy = new double[n];
        for (var i = 0; i < n; i++) {
            final var r = 0.6 + 19.4 * i / (n - 1);
            final var angle = 2.0 * Math.PI * i / n;
            final var rd = Math.atan(2.0 * r * Math.tan(omega / 2.0)) / omega;
            ux[i] = r * Math.cos(angle);
            uy[i] = r * Math.sin(angle);
            dx[i] = rd * Math.cos(angle);
            dy[i] = rd * Math.sin(angle);
        }

        final var result = new FieldOfViewDistortionFitter().fit(ux, uy, dx, dy, null, n);

        assertEquals(omega, result[0], 1e-9);
    }

    /**
     * Series and closed form of the distorted radius agree around the threshold.
     */
    @Test
    void distortedRadius_whenAroundSeriesThreshold_isContinuous() {
        final var threshold = FieldOfViewDistortionFitter.SERIES_THRESHOLD;
        for (final var r : new double[]{0.1, 0.4, 0.9}) {
            final var below = Math.nextDown(threshold);
            assertEquals(FieldOfViewDistortionFitter.distortedRadius(r, below),
                    FieldOfViewDistortionFitter.distortedRadius(r, threshold), 1e-13);
            assertEquals(FieldOfViewDistortionFitter.distortedRadiusDerivative(r, below),
                    FieldOfViewDistortionFitter.distortedRadiusDerivative(r, threshold), 1e-11);
        }
    }
}
