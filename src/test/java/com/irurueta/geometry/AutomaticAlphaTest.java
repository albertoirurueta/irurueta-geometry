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

package com.irurueta.geometry;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

class AutomaticAlphaTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3.0, AutomaticAlpha.FACTOR, 0.0);
    }

    @Test
    void forPoints2D_whenRegularGrid_returnsFactorTimesSpacing() throws TriangulatorException {
        final var points = grid2D(5, 2.0);

        assertEquals(AutomaticAlpha.FACTOR * 2.0, AutomaticAlpha.forPoints2D(points), ABSOLUTE_ERROR);
    }

    @Test
    void forPoints2D_whenCalledTwice_isDeterministic() throws TriangulatorException {
        final var points = new ArrayList<Point2D>();
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(1.0, 0.3));
        points.add(new InhomogeneousPoint2D(0.4, 2.0));
        points.add(new InhomogeneousPoint2D(3.0, 3.5));
        points.add(new InhomogeneousPoint2D(-1.0, 1.0));

        assertEquals(AutomaticAlpha.forPoints2D(points), AutomaticAlpha.forPoints2D(points), 0.0);
    }

    @Test
    void forPoints2D_whenDuplicatesPresent_ignoresThem() throws TriangulatorException {
        final var points = grid2D(4, 1.0);
        final var expected = AutomaticAlpha.forPoints2D(points);
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(-0.0, 0.0));
        points.add(new InhomogeneousPoint2D(1.0, 1.0));

        assertEquals(expected, AutomaticAlpha.forPoints2D(points), ABSOLUTE_ERROR);
    }

    @Test
    void forPoints2D_whenTooFewDistinctPoints_throwsTriangulatorException() {
        final var points = new ArrayList<Point2D>();
        points.add(new InhomogeneousPoint2D(1.0, 1.0));
        points.add(new InhomogeneousPoint2D(1.0, 1.0));
        points.add(new InhomogeneousPoint2D(2.0, 2.0));
        points.add(new InhomogeneousPoint2D(2.0, 2.0));

        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints2D(points));
        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints2D(new ArrayList<>()));
    }

    @Test
    void forPoints2D_whenNullOrNonFinite_throwsTriangulatorException() {
        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints2D(null));

        final var points = grid2D(3, 1.0);
        points.add(new InhomogeneousPoint2D(Double.NaN, 0.0));
        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints2D(points));
    }

    @Test
    void forPoints3D_whenRegularGrid_returnsFactorTimesSpacing() throws TriangulatorException {
        final var points = grid3D(4, 0.5);

        assertEquals(AutomaticAlpha.FACTOR * 0.5, AutomaticAlpha.forPoints3D(points), ABSOLUTE_ERROR);
    }

    @Test
    void forPoints3D_whenCalledTwice_isDeterministic() throws TriangulatorException {
        final var points = new ArrayList<Point3D>();
        points.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        points.add(new InhomogeneousPoint3D(1.0, 0.3, 0.2));
        points.add(new InhomogeneousPoint3D(0.4, 2.0, -1.0));
        points.add(new InhomogeneousPoint3D(3.0, 3.5, 1.0));
        points.add(new InhomogeneousPoint3D(-1.0, 1.0, 2.0));

        assertEquals(AutomaticAlpha.forPoints3D(points), AutomaticAlpha.forPoints3D(points), 0.0);
    }

    @Test
    void forPoints3D_whenDuplicatesPresent_ignoresThem() throws TriangulatorException {
        final var points = grid3D(3, 1.0);
        final var expected = AutomaticAlpha.forPoints3D(points);
        points.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        points.add(new InhomogeneousPoint3D(1.0, 1.0, 1.0));

        assertEquals(expected, AutomaticAlpha.forPoints3D(points), ABSOLUTE_ERROR);
    }

    @Test
    void forPoints3D_whenTooFewDistinctPoints_throwsTriangulatorException() {
        final var points = new ArrayList<Point3D>();
        points.add(new InhomogeneousPoint3D(1.0, 1.0, 1.0));
        points.add(new InhomogeneousPoint3D(1.0, 1.0, 1.0));
        points.add(new InhomogeneousPoint3D(2.0, 2.0, 2.0));

        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints3D(points));
        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints3D(null));
    }

    @Test
    void forPoints3D_whenNonFinite_throwsTriangulatorException() {
        final var points = grid3D(2, 1.0);
        points.add(new InhomogeneousPoint3D(0.0, Double.POSITIVE_INFINITY, 0.0));

        assertThrows(TriangulatorException.class, () -> AutomaticAlpha.forPoints3D(points));
    }

    private static List<Point2D> grid2D(final int n, final double spacing) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            for (var j = 0; j < n; j++) {
                result.add(new InhomogeneousPoint2D(i * spacing, j * spacing));
            }
        }
        return result;
    }

    private static List<Point3D> grid3D(final int n, final double spacing) {
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < n; i++) {
            for (var j = 0; j < n; j++) {
                for (var k = 0; k < n; k++) {
                    result.add(new InhomogeneousPoint3D(i * spacing, j * spacing, k * spacing));
                }
            }
        }
        return result;
    }
}
