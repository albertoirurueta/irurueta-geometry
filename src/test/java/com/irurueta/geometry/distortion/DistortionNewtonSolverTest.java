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
package com.irurueta.geometry.distortion;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DistortionNewtonSolverTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    @Test
    void solve_whenIdentityMap_returnsTarget() throws DistortionException {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        DistortionNewtonSolver.solve(map, 0.3, -0.4, 50, 1e-12, result);

        assertEquals(0.3, result[0], ABSOLUTE_ERROR);
        assertEquals(-0.4, result[1], ABSOLUTE_ERROR);
    }

    @Test
    void solve_whenAffineMap_returnsPreimage() throws DistortionException {
        // xd = 2x + 0.5y + 1, yd = -0.25x + 3y - 2
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = 2.0 * x + 0.5 * y + 1.0;
            result[1] = -0.25 * x + 3.0 * y - 2.0;
            result[2] = 2.0;
            result[3] = 0.5;
            result[4] = -0.25;
            result[5] = 3.0;
        };
        final var result = new double[2];
        final var xd = 2.0 * 0.7 + 0.5 * -0.3 + 1.0;
        final var yd = -0.25 * 0.7 + 3.0 * -0.3 - 2.0;

        DistortionNewtonSolver.solve(map, xd, yd, 50, 1e-12, result);

        assertEquals(0.7, result[0], 1e-10);
        assertEquals(-0.3, result[1], 1e-10);
    }

    @Test
    void solve_whenNonLinearMap_converges() throws DistortionException {
        // xd = x + 0.2 x^3, yd = y
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x + 0.2 * x * x * x;
            result[1] = y;
            result[2] = 1.0 + 0.6 * x * x;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        DistortionNewtonSolver.solve(map, 0.9 + 0.2 * 0.9 * 0.9 * 0.9, 0.1, 50, 1e-12, result);

        assertEquals(0.9, result[0], 1e-10);
        assertEquals(0.1, result[1], 1e-10);
    }

    @Test
    void solve_whenToleranceIsBelowRoundingError_converges() throws DistortionException {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x + 0.2 * x * x * x;
            result[1] = y;
            result[2] = 1.0 + 0.6 * x * x;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        for (var x = 0.01; x < 2.0; x += 0.01) {
            DistortionNewtonSolver.solve(map, x + 0.2 * x * x * x, 0.1, 50, 1e-30, result);

            assertEquals(x, result[0], 1e-13);
            assertEquals(0.1, result[1], 1e-13);
        }
    }

    @Test
    void solve_whenJacobianDeterminantIsNotPositive_throwsDistortionException() {
        // reflection: determinant is -1
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = -x;
            result[1] = y;
            result[2] = -1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 0.3, 0.2, 50, 1e-12, result));
    }

    @Test
    void solve_whenJacobianIsNotFinite_throwsDistortionException() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x + 1.0;
            result[1] = y;
            result[2] = Double.NaN;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 0.3, 0.2, 50, 1e-12, result));
    }

    @Test
    void solve_whenResidualIsNotFinite_throwsDistortionException() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = Double.POSITIVE_INFINITY;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 0.3, 0.2, 50, 1e-12, result));
    }

    @Test
    void solve_whenNotEnoughIterations_throwsDistortionException() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x + 0.2 * x * x * x;
            result[1] = y;
            result[2] = 1.0 + 0.6 * x * x;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 1.0, 0.2, 1, 1e-12, result));
    }

    @Test
    void solve_whenJacobianIsWrong_throwsDistortionException() {
        // the reported Jacobian is almost singular, so the Newton step is huge and never decreases the residual
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x * x * x + 5.0;
            result[1] = y;
            result[2] = 1.0e-9;
            result[5] = 1.0e-9;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 100.0, 0.2, 50, 1e-12, result));
    }

    @Test
    void solve_whenInputIsNotFinite_throwsDistortionException() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        assertThrows(DistortionException.class,
                () -> DistortionNewtonSolver.solve(map, Double.NaN, 0.2, 50, 1e-12, result));
        assertThrows(DistortionException.class,
                () -> DistortionNewtonSolver.solve(map, 0.2, Double.POSITIVE_INFINITY, 50, 1e-12, result));
    }

    @Test
    void solve_whenStartIsBeyondFold_returnsPointOfBranchOfOrigin() throws DistortionException {
        final var map = foldMap(0.0, 0.0);
        final var result = new double[2];
        final var target = new double[6];
        map.evaluate(1.1, 0.0, target);
        final var oblique = new double[6];
        map.evaluate(0.7, -0.8, oblique);

        // the start (1.2823) is beyond the fold, where the determinant is negative
        DistortionNewtonSolver.solve(map, target[0], target[1], 50, 1e-12, result);
        assertEquals(1.1, result[0], 1e-9);
        assertEquals(0.0, result[1], 1e-9);

        DistortionNewtonSolver.solve(map, oblique[0], oblique[1], 50, 1e-12, result);
        assertEquals(0.7, result[0], 1e-9);
        assertEquals(-0.8, result[1], 1e-9);
    }

    @Test
    void solve_whenTargetIsImageOfOuterBranch_doesNotReturnOuterBranchPoint() throws DistortionException {
        final var map = foldMap(0.0, 0.0);
        final var result = new double[2];
        final var target = new double[6];
        map.evaluate(1.6, 0.0, target);

        DistortionNewtonSolver.solve(map, target[0], target[1], 50, 1e-12, result);

        // the fold is at 1.207, and the point returned must be inside it
        assertTrue(result[0] < 1.207);
        map.evaluate(result[0], result[1], target);
        assertTrue(target[2] * target[5] - target[3] * target[4] > 0.0);
        assertEquals(0.5019, target[0], 1e-3);
    }

    @Test
    void solve_whenTargetIsNotImageOfBranchOfOrigin_throwsDistortionException() {
        final var map = foldMap(0.0, 0.0);
        final var result = new double[2];

        // the image of the fold is 1.317, and the map is not larger than that on the branch of the origin
        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 1.4, 0.0, 50, 1e-12, result));
    }

    @Test
    void solve_whenStartIsBeyondPole_returnsPointBeforePole() throws DistortionException {
        // xd = x / (1 - r^2): not defined for r >= 1
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            final var d = 1.0 - x * x - y * y;
            if (!(d > 0.0)) {
                java.util.Arrays.fill(result, Double.NaN);
                return;
            }
            final var f = 1.0 / d;
            final var g = f * f;
            result[0] = x * f;
            result[1] = y * f;
            result[2] = f + 2.0 * x * x * g;
            result[3] = 2.0 * x * y * g;
            result[4] = result[3];
            result[5] = f + 2.0 * y * y * g;
        };
        final var result = new double[2];

        DistortionNewtonSolver.solve(map, 1.0, 0.0, 50, 1e-12, result);

        assertEquals((Math.sqrt(5.0) - 1.0) / 2.0, result[0], 1e-9);
        assertEquals(0.0, result[1], 1e-9);
    }

    @Test
    void solve_whenMapDoesNotSendOriginToOrigin_returnsPreimage() throws DistortionException {
        final var map = foldMap(0.5, -2.0);
        final var result = new double[2];
        final var target = new double[6];
        map.evaluate(1.1, 0.2, target);

        DistortionNewtonSolver.solve(map, target[0], target[1], 50, 1e-12, result);

        assertEquals(1.1, result[0], 1e-9);
        assertEquals(0.2, result[1], 1e-9);
    }

    @Test
    void solve_whenOriginIsNotValid_throwsDistortionException() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x + 0.2 * x * x * x;
            result[1] = y;
            result[2] = x == 0.0 && y == 0.0 ? 0.0 : 1.0 + 0.6 * x * x;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
        final var result = new double[2];

        // the start is valid but the segment from the origin is not, and the continuation cannot start
        assertThrows(DistortionException.class, () -> DistortionNewtonSolver.solve(map, 0.5, 0.0, 50, 1e-12, result));
    }

    @Test
    void isConnected_whenDeterminantIsPositive_returnsTrue() {
        assertTrue(DistortionNewtonSolver.isConnected(identityMap(), 0.0, 0.0, 3.0, -2.0));
        assertTrue(DistortionNewtonSolver.isConnected(identityMap(), 0.5, 0.5, 0.5, 0.5));
    }

    @Test
    void isConnected_whenDeterminantDipsBelowZeroBetweenSamples_returnsFalse() {
        // the determinant is positive at the samples of the first level (0, 0.125, 0.25) and in the midpoint of the
        // first half, but a narrow dip below zero is centred at the midpoint of the second half
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            final var u = (x - 0.125) / 0.1;
            final var v = (x - 0.1875) / 0.02;
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0 - 0.8 * Math.exp(-u * u) - 2.0 * Math.exp(-v * v);
        };

        assertFalse(DistortionNewtonSolver.isConnected(map, 0.0, 0.0, 1.0, 0.0));
    }

    @Test
    void isConnected_whenDeterminantIsNotPositiveAtSample_returnsFalse() {
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = x < 0.6 ? 1.0 : -1.0;
        };

        assertFalse(DistortionNewtonSolver.isConnected(map, 0.0, 0.0, 1.0, 0.0));
    }

    @Test
    void solve_whenPointIsFar_returnsPreimageWithFewEvaluations() throws DistortionException {
        final var identity = identityMap();
        for (final var radius : new double[]{300.0, 1e3, 1e6, 1e9, 1e12}) {
            final var evaluations = new int[1];
            final DistortionNewtonSolver.PlaneMap map = (x, y, values) -> {
                evaluations[0]++;
                identity.evaluate(x, y, values);
            };
            final var result = new double[2];

            DistortionNewtonSolver.solve(map, radius, -radius, 50, 1e-12, result);

            assertEquals(radius, result[0], 0.0);
            assertEquals(-radius, result[1], 0.0);
            // the number of samples grows with the logarithm of the radius
            assertTrue(evaluations[0] < 1000, "radius " + radius + " evaluations " + evaluations[0]);
        }
    }

    @Test
    void isConnected_whenSegmentIsLong_returnsTrueOnlyWithoutFold() {
        assertTrue(DistortionNewtonSolver.isConnected(identityMap(), 0.0, 0.0, 1000.0, 0.0));
        assertTrue(DistortionNewtonSolver.isConnected(identityMap(), 0.0, 0.0, -1e12, 1e12));
        // towards the origin, where the sample length is below the resolution of the distance
        assertTrue(DistortionNewtonSolver.isConnected(identityMap(), 1e18, 0.0, 0.0, 0.0));

        // the determinant is only negative between radii 1 and 1.4, close to the origin of a long segment
        final DistortionNewtonSolver.PlaneMap map = (x, y, result) -> {
            final var r2 = x * x + y * y;
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = (r2 - 1.0) * (r2 - 2.0);
        };
        assertFalse(DistortionNewtonSolver.isConnected(map, 0.0, 0.0, 1e6, 0.0));
        assertFalse(DistortionNewtonSolver.isConnected(map, 1e6, 0.0, 0.0, 0.0));
    }

    @Test
    void isConnected_whenSegmentIsNotFinite_returnsFalse() {
        assertFalse(DistortionNewtonSolver.isConnected(identityMap(), 0.0, 0.0, Double.NaN, 0.0));
        assertFalse(DistortionNewtonSolver.isConnected(identityMap(), 0.0, 0.0, Double.POSITIVE_INFINITY, 0.0));
    }

    private static DistortionNewtonSolver.PlaneMap identityMap() {
        return (x, y, result) -> {
            result[0] = x;
            result[1] = y;
            result[2] = 1.0;
            result[3] = 0.0;
            result[4] = 0.0;
            result[5] = 1.0;
        };
    }

    /**
     * Radial map {@code f = 1 + 0.5 r^2 - 0.3 r^4} (fold at r = 1.207) plus an offset.
     */
    private static DistortionNewtonSolver.PlaneMap foldMap(final double offsetX, final double offsetY) {
        return (x, y, result) -> {
            final var r2 = x * x + y * y;
            final var f = 1.0 + r2 * (0.5 - 0.3 * r2);
            final var g = 0.5 - 0.6 * r2;
            result[0] = x * f + offsetX;
            result[1] = y * f + offsetY;
            result[2] = f + 2.0 * x * x * g;
            result[3] = 2.0 * x * y * g;
            result[4] = result[3];
            result[5] = f + 2.0 * y * y * g;
        };
    }
}
