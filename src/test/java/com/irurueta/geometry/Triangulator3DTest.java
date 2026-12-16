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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class Triangulator3DTest {

    private static final int MIN_SIDES = 3;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3, Triangulator3D.MIN_VERTICES);
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR,
                Triangulator3D.DEFAULT_TRIANGULATOR_METHOD);
    }

    @Test
    void create_whenEachMethod_returnsTriangulatorWithExpectedMethod() {
        var triangulator = Triangulator3D.create();
        assertNotNull(triangulator);

        // check method correctness
        assertEquals(Triangulator3D.DEFAULT_TRIANGULATOR_METHOD, triangulator.getMethod());

        // create with method
        triangulator = Triangulator3D.create(TriangulatorMethod.VAN_GOGH_TRIANGULATOR);

        // check method correctness
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, triangulator.getMethod());
        assertInstanceOf(VanGoghTriangulator3D.class, triangulator);

        // every enum value is wired
        for (final var method : TriangulatorMethod.values()) {
            final var t = Triangulator3D.create(method);
            assertEquals(method, t.getMethod());
        }

        triangulator = Triangulator3D.create(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR);
        assertInstanceOf(ConvexHullTriangulator3D.class, triangulator);

        triangulator = Triangulator3D.create(TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR);
        assertInstanceOf(AlphaShapeTriangulator3D.class, triangulator);

        triangulator = Triangulator3D.create(TriangulatorMethod.COCONE_TRIANGULATOR);
        assertInstanceOf(CoconeTriangulator3D.class, triangulator);

        triangulator = Triangulator3D.create(TriangulatorMethod.DELAUNAY_TRIANGULATOR);
        assertInstanceOf(DelaunayTriangulator3D.class, triangulator);

        triangulator = Triangulator3D.create(TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR);
        assertInstanceOf(ConstrainedDelaunayTriangulator3D.class, triangulator);

        triangulator = Triangulator3D.create(TriangulatorMethod.AUTOMATIC_TRIANGULATOR);
        assertInstanceOf(AutomaticTriangulator3D.class, triangulator);

        // default still Van Gogh
        assertInstanceOf(VanGoghTriangulator3D.class, Triangulator3D.create());
    }

    @Test
    void triangulate_whenValidPolygon_returnsExpectedTriangles() throws NotEnoughVerticesException, TriangulatorException {

        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var phi = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, phi);

        // build polygon
        final var polygon = new Polygon3D(vertices);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        // create point inside of vertex
        final var point1 = new InhomogeneousPoint3D(
                radius / 2.0 * Math.cos(theta) * Math.cos(phi),
                radius / 2.0 * Math.sin(theta) * Math.cos(phi),
                radius * Math.sin(phi));

        // create point outside of vertex
        final var point2 = new InhomogeneousPoint3D(
                2.0 * radius * Math.cos(theta) * Math.cos(phi),
                2.0 * radius * Math.sin(theta) * Math.cos(phi),
                radius * Math.sin(phi));

        final var triangulator = Triangulator3D.create();
        final var triangles1 = triangulator.triangulate(polygon);
        final var triangles2 = triangulator.triangulate(vertices);
        final var indices = new ArrayList<int[]>();
        final var triangles3 = triangulator.triangulate(vertices, indices);

        var area1 = 0.0;
        var inside1 = false;
        var inside2 = false;
        for (final var triangle : triangles1) {
            area1 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(area1, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        double area2 = 0.0;
        inside1 = false;
        for (final var triangle : triangles2) {
            area2 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(area2, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        var area3 = 0.0;
        inside1 = false;
        for (final var triangle : triangles3) {
            area3 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(area3, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        assertFalse(indices.isEmpty());
    }

    /**
     * Checks that every triangulator method triangulates concave planar polygons lying on an arbitrary plane,
     * covering exactly the polygon with consistent indices.
     *
     * @param method triangulator method.
     * @throws Exception if triangulation fails.
     */
    @ParameterizedTest
    @EnumSource(TriangulatorMethod.class)
    void triangulate_whenConcavePolygonOnArbitraryPlaneAndIndices_coversPolygon(final TriangulatorMethod method)
            throws Exception {
        final var triangulator = Triangulator3D.create(method);
        for (final var concave2D : new double[][][]{lShape2D(), arrowShape2D()}) {
            final var vertices = toArbitraryPlane(concave2D);
            final var polygon = new Polygon3D(vertices);
            final var polygonVertices = polygon.getVertices();
            final var normal = planeNormal();
            final var origin = polygonVertices.get(0);

            final var indices = new ArrayList<int[]>();
            indices.add(new int[]{7, 7, 7});
            final var triangles = triangulator.triangulate(polygon, indices);

            assertFalse(triangles.isEmpty());
            assertEquals(triangles.size(), indices.size());

            var area = 0.0;
            for (var i = 0; i < triangles.size(); i++) {
                final var triangle = triangles.get(i);
                final var triangleVertices = triangle.getVertices();
                var cx = 0.0;
                var cy = 0.0;
                var cz = 0.0;
                for (var k = 0; k < 3; k++) {
                    final var p = triangleVertices.get(k);
                    assertSame(polygonVertices.get(indices.get(i)[k]), p);
                    final var distance = (p.getInhomX() - origin.getInhomX()) * normal[0]
                            + (p.getInhomY() - origin.getInhomY()) * normal[1]
                            + (p.getInhomZ() - origin.getInhomZ()) * normal[2];
                    assertEquals(0.0, distance, ABSOLUTE_ERROR);
                    cx += p.getInhomX() / 3.0;
                    cy += p.getInhomY() / 3.0;
                    cz += p.getInhomZ() / 3.0;
                }
                assertTrue(polygon.isInside(new InhomogeneousPoint3D(cx, cy, cz)));
                area += triangle.getArea();
            }
            assertEquals(Math.abs(polygon.getArea()), area, ABSOLUTE_ERROR);
        }
    }

    private static List<Point3D> buildPolygonVertices(
            final int sides, final double radius, final double theta) {
        final var vertices = new ArrayList<Point3D>(sides);
        for (var i = 0; i < sides; i++) {
            final var angle = (double) i / (double) sides * 2.0 * Math.PI;
            final var vertex = new InhomogeneousPoint3D(
                    radius * Math.cos(angle) * Math.cos(theta),
                    radius * Math.sin(angle) * Math.cos(theta),
                    radius * Math.sin(theta));
            vertices.add(vertex);
        }
        return vertices;
    }

    /**
     * Returns the unit normal of the arbitrary plane used by tests.
     *
     * @return unit normal.
     */
    private static double[] planeNormal() {
        final var n = new double[]{0.3, -0.5, 0.8};
        final var norm = Math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        return new double[]{n[0] / norm, n[1] / norm, n[2] / norm};
    }

    /**
     * Returns a counter-clockwise L shaped concave 2D polygon.
     *
     * @return 2D coordinates of vertices.
     */
    private static double[][] lShape2D() {
        return new double[][]{{0, 0}, {4, 0}, {4, 2}, {2, 2}, {2, 4}, {0, 4}};
    }

    /**
     * Returns a counter-clockwise concave arrow shaped 2D polygon.
     *
     * @return 2D coordinates of vertices.
     */
    private static double[][] arrowShape2D() {
        return new double[][]{{0, 0}, {2, 1}, {4, 0}, {2, 4}};
    }

    /**
     * Maps 2D coordinates onto the arbitrary plane used by tests.
     *
     * @param coordinates 2D coordinates.
     * @return 3D vertices lying on the plane.
     */
    private static List<Point3D> toArbitraryPlane(final double[][] coordinates) {
        final var n = planeNormal();
        // first axis: normal x z-axis (normalized), second axis: normal x first axis
        var ux = n[1];
        var uy = -n[0];
        var uz = 0.0;
        final var un = Math.sqrt(ux * ux + uy * uy + uz * uz);
        ux /= un;
        uy /= un;
        uz /= un;
        final var vx = n[1] * uz - n[2] * uy;
        final var vy = n[2] * ux - n[0] * uz;
        final var vz = n[0] * uy - n[1] * ux;
        final var result = new ArrayList<Point3D>();
        for (final var c : coordinates) {
            result.add(new InhomogeneousPoint3D(
                    1.0 + c[0] * ux + c[1] * vx,
                    -2.0 + c[0] * uy + c[1] * vy,
                    3.0 + c[0] * uz + c[1] * vz));
        }
        return result;
    }
}
