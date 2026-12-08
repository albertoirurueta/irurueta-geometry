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

import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.Line2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link LineEstimationHelper}.
 */
class LineEstimationHelperTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    @Test
    void normalizedParameters_whenValidLine_returnsUnitNormalAndDoesNotModifyLine()
            throws CoincidentLinesException {
        final var line = new Line2D(3.0, 4.0, 10.0);
        final var before = new double[]{line.getA(), line.getB(), line.getC()};

        final var params = LineEstimationHelper.normalizedParameters(line);

        assertEquals(0.6, params[0], ABSOLUTE_ERROR);
        assertEquals(0.8, params[1], ABSOLUTE_ERROR);
        assertEquals(2.0, params[2], ABSOLUTE_ERROR);
        assertEquals(before[0], line.getA(), 0.0);
        assertEquals(before[1], line.getB(), 0.0);
        assertEquals(before[2], line.getC(), 0.0);
    }

    @Test
    void normalizedParameters_whenLineAtInfinity_throwsCoincidentLinesException() {
        final var line = new Line2D(0.0, 0.0, 1.0);

        assertThrows(CoincidentLinesException.class, () -> LineEstimationHelper.normalizedParameters(line));
    }

    @Test
    void averageRotationAngle_whenRotatedNormalsWithAnySign_returnsAngleModuloPi() {
        final var theta = 0.3;
        final var angles = new double[]{0.1, 1.0, 2.2};
        final var signs = new double[]{1.0, -1.0, 1.0};
        final var in = new double[angles.length][];
        final var out = new double[angles.length][];
        for (var i = 0; i < angles.length; i++) {
            in[i] = new double[]{Math.cos(angles[i]), Math.sin(angles[i]), 1.0};
            out[i] = new double[]{signs[i] * Math.cos(angles[i] + theta), signs[i] * Math.sin(angles[i] + theta), 1.0};
        }

        assertEquals(theta, LineEstimationHelper.averageRotationAngle(in, out), 1e-9);
    }

    @Test
    void averageRotationAngle_whenRotationByHalfTurn_returnsAngleModuloPi() {
        final var in = new double[][]{{1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}};
        final var out = new double[][]{{-1.0, 0.0, 1.0}, {0.0, -1.0, 1.0}};

        // rotation by π is equivalent to 0 modulo π
        assertEquals(0.0, Math.sin(LineEstimationHelper.averageRotationAngle(in, out)), 1e-9);
    }
}
