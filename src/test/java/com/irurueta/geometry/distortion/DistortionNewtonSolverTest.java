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
import static org.junit.jupiter.api.Assertions.assertThrows;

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
}
