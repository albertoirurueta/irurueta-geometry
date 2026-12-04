/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class PlanarProjectionTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void project_whenAxisAlignedPlanes_returnsExpectedProjection() throws TriangulatorException {
        // XY plane, normal +Z (helper axis X is least aligned)
        var vertices = List.of(p(0, 0, 0), p(2, 0, 0), p(2, 1, 0), p(0, 1, 0));
        var projection = new PlanarProjection(vertices);
        assertArrayEquals(new double[]{0.0, 0.0, 1.0}, projection.getNormal(), ABSOLUTE_ERROR);
        assertBasis(projection);
        var projected = projection.project(vertices);
        assertEquals(4, projected.size());
        assertEquals(2.0, signedArea(projected), ABSOLUTE_ERROR);

        // XZ plane, normal -Y for counter-clockwise order seen from +Y... (x, z) order gives -Y
        vertices = List.of(p(0, 0, 0), p(2, 0, 0), p(2, 0, 1), p(0, 0, 1));
        projection = new PlanarProjection(vertices);
        assertArrayEquals(new double[]{0.0, -1.0, 0.0}, projection.getNormal(), ABSOLUTE_ERROR);
        assertBasis(projection);
        assertEquals(2.0, signedArea(projection.project(vertices)), ABSOLUTE_ERROR);

        // YZ plane, normal +X
        vertices = List.of(p(0, 0, 0), p(0, 2, 0), p(0, 2, 1), p(0, 0, 1));
        projection = new PlanarProjection(vertices);
        assertArrayEquals(new double[]{1.0, 0.0, 0.0}, projection.getNormal(), ABSOLUTE_ERROR);
        assertBasis(projection);
        assertEquals(2.0, signedArea(projection.project(vertices)), ABSOLUTE_ERROR);

        // Y dominant normal with Z helper branch
        vertices = List.of(p(0, 5, 0), p(0, 5, 2), p(1, 5, 2), p(1, 5, 0));
        projection = new PlanarProjection(vertices);
        assertBasis(projection);
        assertEquals(2.0, Math.abs(signedArea(projection.project(vertices))), ABSOLUTE_ERROR);
    }

    @Test
    void project_whenZHelperBranchIsUsed_returnsExpectedProjection() throws TriangulatorException {
        // normal (1, 1, 1) / sqrt(3): X component is not strictly the smallest, Z helper branch is used when
        // the Z component is the smallest of Y and Z
        final var vertices = List.of(p(1, 0, 0), p(0, 1, 0), p(0, 0, 1.0001));
        final var projection = new PlanarProjection(vertices);
        assertBasis(projection);
        assertTrue(signedArea(projection.project(vertices)) > 0.0);

        final var vertices2 = List.of(p(2, 0, 0), p(0, 3, 0), p(0, 0, 1));
        final var projection2 = new PlanarProjection(vertices2);
        assertBasis(projection2);
    }

    @Test
    void project_whenTiltedPlane_preservesAreaAndOrientation() throws TriangulatorException {
        // unit square rotated in 3D around the X and Y axes
        final var vertices = List.of(p(0, 0, 0), p(1, 0, 0), p(1, 1, 0), p(0, 1, 0));
        final var tilted = new java.util.ArrayList<Point3D>();
        final var c = Math.cos(0.7);
        final var s = Math.sin(0.7);
        for (final var q : vertices) {
            // rotation around X
            final var y1 = c * q.getInhomY() - s * q.getInhomZ();
            final var z1 = s * q.getInhomY() + c * q.getInhomZ();
            // rotation around Y
            final var x2 = c * q.getInhomX() + s * z1;
            final var z2 = -s * q.getInhomX() + c * z1;
            tilted.add(p(x2 + 3.0, y1 - 2.0, z2 + 1.0));
        }
        final var projection = new PlanarProjection(tilted);
        assertBasis(projection);
        final var projected = projection.project(tilted);
        assertEquals(1.0, signedArea(projected), 1e-9);

        // reversed order gives the opposite orientation, still area 1 in absolute value
        final var reversed = new java.util.ArrayList<>(tilted);
        java.util.Collections.reverse(reversed);
        final var reversedProjection = new PlanarProjection(reversed);
        assertEquals(1.0, signedArea(reversedProjection.project(reversed)), 1e-9);
    }

    @Test
    void project_whenNonPlanarQuad_returnsExpectedProjection() throws TriangulatorException {
        final var vertices = List.of(p(0, 0, 0), p(1, 0, 0.1), p(1, 1, 0), p(0, 1, 0.1));
        final var projection = new PlanarProjection(vertices);
        assertBasis(projection);
        final var projected = projection.project(vertices);
        assertEquals(4, projected.size());
        assertTrue(signedArea(projected) > 0.9);
    }

    @Test
    void project_whenCalled_doesNotModifyInput() throws TriangulatorException {
        final var vertices = List.of(p(0, 0, 0), p(1, 0, 0), p(0, 1, 0));
        final var projection = new PlanarProjection(vertices);
        projection.project(vertices);
        assertEquals(1.0, vertices.get(1).getInhomX(), 0.0);
        assertEquals(0.0, vertices.get(1).getInhomY(), 0.0);
        assertEquals(0.0, vertices.get(1).getInhomZ(), 0.0);
    }

    @Test
    void project_whenInvalidInput_throwsException() {
        // too few vertices
        final var two = List.of(p(0, 0, 0), p(1, 0, 0));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(two));

        // colinear
        final var colinear = List.of(p(0, 0, 0), p(1, 1, 1), p(2, 2, 2), p(3, 3, 3));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(colinear));

        // coincident
        final var coincident = List.of(p(1, 1, 1), p(1, 1, 1), p(1, 1, 1));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(coincident));

        // at infinity
        final var infinity = List.<Point3D>of(p(0, 0, 0), p(1, 0, 0), new HomogeneousPoint3D(0.0, 1.0, 0.0, 0.0));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(infinity));
        final var infinity2 = List.<Point3D>of(new HomogeneousPoint3D(0.0, 1.0, 0.0, 0.0), p(0, 0, 0), p(1, 0, 0));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(infinity2));

        // non finite
        final var nan = List.of(p(0, 0, 0), p(1, 0, 0), p(Double.NaN, 1, 0));
        assertThrows(TriangulatorException.class, () -> new PlanarProjection(nan));
    }

    @Test
    void fitPlane_whenValidPoints_returnsFittedPlane() throws TriangulatorException {
        // bow-tie order on the plane z = 1: zero Newell normal, but a well-defined fitted plane
        final var projection = PlanarProjection.fitPlane(List.of(p(0, 0, 1), p(1, 1, 1), p(1, 0, 1), p(0, 1, 1)));
        assertBasis(projection);
        assertEquals(1.0, Math.abs(projection.getNormal()[2]), ABSOLUTE_ERROR);

        // counter-clockwise order keeps the +Z orientation of the Newell normal
        final var ccw = PlanarProjection.fitPlane(List.of(p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)));
        assertEquals(1.0, ccw.getNormal()[2], ABSOLUTE_ERROR);
        final var cw = PlanarProjection.fitPlane(List.of(p(0, 1, 1), p(1, 1, 1), p(1, 0, 1), p(0, 0, 1)));
        assertEquals(-1.0, cw.getNormal()[2], ABSOLUTE_ERROR);
    }

    @Test
    void fitPlane_whenInvalidInput_throwsException() {
        assertThrows(TriangulatorException.class, () -> PlanarProjection.fitPlane(List.of(p(0, 0, 0), p(1, 0, 0))));
        assertThrows(TriangulatorException.class,
                () -> PlanarProjection.fitPlane(List.of(p(0, 0, 0), p(1, 1, 1), p(2, 2, 2))));
        assertThrows(TriangulatorException.class,
                () -> PlanarProjection.fitPlane(List.of(p(1, 1, 1), p(1, 1, 1), p(1, 1, 1))));
        assertThrows(TriangulatorException.class,
                () -> PlanarProjection.fitPlane(List.of(p(0, 0, 0), p(1, 0, 0), p(0, Double.NaN, 0))));
        assertThrows(TriangulatorException.class, () -> PlanarProjection.fitPlane(List.of(p(0, 0, 0),
                p(1, 0, 0), new HomogeneousPoint3D(0.0, 1.0, 0.0, 0.0))));
    }

    private static Point3D p(final double x, final double y, final double z) {
        return new InhomogeneousPoint3D(x, y, z);
    }

    private static double signedArea(final List<Point2D> pts) {
        var sum = 0.0;
        for (var i = 0; i < pts.size(); i++) {
            final var a = pts.get(i);
            final var b = pts.get((i + 1) % pts.size());
            sum += a.getInhomX() * b.getInhomY() - b.getInhomX() * a.getInhomY();
        }
        return sum / 2.0;
    }

    private static void assertBasis(final PlanarProjection projection) {
        final var n = projection.getNormal();
        final var u = projection.getU();
        final var v = projection.getV();
        assertEquals(1.0, n[0] * n[0] + n[1] * n[1] + n[2] * n[2], ABSOLUTE_ERROR);
        assertEquals(1.0, u[0] * u[0] + u[1] * u[1] + u[2] * u[2], ABSOLUTE_ERROR);
        assertEquals(1.0, v[0] * v[0] + v[1] * v[1] + v[2] * v[2], ABSOLUTE_ERROR);
        assertEquals(0.0, n[0] * u[0] + n[1] * u[1] + n[2] * u[2], ABSOLUTE_ERROR);
        assertEquals(0.0, n[0] * v[0] + n[1] * v[1] + n[2] * v[2], ABSOLUTE_ERROR);
        assertEquals(0.0, u[0] * v[0] + u[1] * v[1] + u[2] * v[2], ABSOLUTE_ERROR);
        // u x v = n
        assertEquals(n[0], u[1] * v[2] - u[2] * v[1], ABSOLUTE_ERROR);
        assertEquals(n[1], u[2] * v[0] - u[0] * v[2], ABSOLUTE_ERROR);
        assertEquals(n[2], u[0] * v[1] - u[1] * v[0], ABSOLUTE_ERROR);
    }
}
