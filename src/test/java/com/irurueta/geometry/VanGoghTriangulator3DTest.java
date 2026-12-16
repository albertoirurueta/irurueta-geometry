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

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class VanGoghTriangulator3DTest {

    @Test
    void triangulate_whenThreeColinearVertices_throwsTriangulatorException() {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            assertDegenerate(scale, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0);
            assertDegenerate(scale, 0.1, 0.1, 0.2, 0.2, 0.3, 0.3);
        }
    }

    @Test
    void triangulate_whenThreeColinearVerticesFarFromOrigin_throwsTriangulatorException() {
        final var random = new Random(12345L);
        final var triangulator = new VanGoghTriangulator3D();
        for (final var offset : new double[]{1e3, 1e5, 5e6}) {
            for (var i = 0; i < 500; i++) {
                final var x = random.nextDouble();
                final var y = random.nextDouble();
                final var vertices = List.<Point3D>of(
                        new InhomogeneousPoint3D(offset, offset, offset),
                        new InhomogeneousPoint3D(offset + x / 3.0, offset + y / 3.0, offset),
                        new InhomogeneousPoint3D(offset + x, offset + y, offset));
                assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
            }
        }
    }

    @Test
    void triangulate_whenSmallSquareFarFromOrigin_returnsTwoTriangles() throws TriangulatorException {
        final var offset = 1e5;
        final var side = 1e-3;
        final var vertices = List.<Point3D>of(
                new InhomogeneousPoint3D(offset, offset, offset),
                new InhomogeneousPoint3D(offset + side, offset, offset),
                new InhomogeneousPoint3D(offset + side, offset + side, offset),
                new InhomogeneousPoint3D(offset, offset + side, offset));
        assertEquals(2, new VanGoghTriangulator3D().triangulate(vertices).size());
    }

    @Test
    void triangulate_whenDegeneratePolygonAndPrefilledIndices_clearsIndices() {
        final var vertices = List.<Point3D>of(
                new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0),
                new InhomogeneousPoint3D(2.0, 0.0, 0.0));
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{7, 7, 7});
        final var triangulator = new VanGoghTriangulator3D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices, indices));
        assertTrue(indices.isEmpty());
    }

    @Test
    void triangulate_whenFourColinearVertices_throwsTriangulatorException() {
        assertDegenerate(1.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0);
        assertDegenerate(1e-6, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0);
    }

    @Test
    void triangulate_whenFourCoincidentVertices_throwsTriangulatorException() {
        assertDegenerate(1.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0);
        assertDegenerate(1e-9, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0);
    }

    @Test
    void triangulate_whenNonFiniteVertex_throwsTriangulatorException() {
        final var vertices = new ArrayList<>(planarVertices(1.0, new double[][]{{0, 0}, {1, 0}, {1, 1}, {0, 1}}));
        vertices.set(2, new InhomogeneousPoint3D(Double.NaN, 1.0, 1.0));

        final var triangulator = new VanGoghTriangulator3D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenTinySquare_returnsTwoTriangles() throws TriangulatorException {
        final var vertices = planarVertices(1.0, new double[][]{{0, 0}, {2e-6, 0}, {2e-6, 2e-6}, {0, 2e-6}});

        final var triangles = new VanGoghTriangulator3D().triangulate(vertices);

        assertEquals(2, triangles.size());
        assertEquals(4e-12, totalArea(triangles), 4e-20);
    }

    @Test
    void triangulate_whenConcavePolygonAtDifferentScales_returnsSameIndexTriangles() throws TriangulatorException {
        final var reference = new ArrayList<int[]>();
        new VanGoghTriangulator3D().triangulate(planarVertices(1.0, L_SHAPE), reference);
        assertEquals(4, reference.size());

        for (final var scale : new double[]{1e-11, 1e-6, 1e6, 1e11}) {
            final var indices = new ArrayList<int[]>();
            final var triangles = new VanGoghTriangulator3D().triangulate(planarVertices(scale, L_SHAPE), indices);

            assertEquals(reference.size(), indices.size());
            for (var i = 0; i < reference.size(); i++) {
                assertArrayEquals(reference.get(i), indices.get(i));
            }
            assertEquals(4.0 * scale * scale, totalArea(triangles), 1e-9 * scale * scale);
        }
    }

    @Test
    void triangulate_whenThinValidTriangle_returnsTriangle() throws TriangulatorException {
        final var vertices = planarVertices(1.0, new double[][]{{0, 0}, {1, 0}, {0.5, 1e-10}});

        final var triangles = new VanGoghTriangulator3D().triangulate(vertices);

        assertEquals(1, triangles.size());
        // coordinates are translated, so precision is limited by the offset of the plane
        assertEquals(5e-11, triangles.get(0).getArea(), 5e-16);
    }

    @Test
    void triangulate_whenVertexInTheMiddleOfSide_coversPolygon() throws TriangulatorException {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            final var vertices = planarVertices(
                    scale, new double[][]{{0, 0}, {0.5, 0}, {1, 0}, {1, 1}, {0, 1}});

            final var triangles = new VanGoghTriangulator3D().triangulate(vertices);

            assertFalse(triangles.isEmpty());
            assertEquals(scale * scale, totalArea(triangles), 1e-9 * scale * scale);
        }
    }

    @Test
    void triangulate_whenHomogeneousPoints_returnsSameTrianglesAsInhomogeneous() throws TriangulatorException {
        final var inhomogeneous = planarVertices(1e-3, L_SHAPE);
        final var homogeneous = new ArrayList<Point3D>();
        for (final var p : inhomogeneous) {
            final var w = 3.0;
            homogeneous.add(new HomogeneousPoint3D(p.getInhomX() * w, p.getInhomY() * w, p.getInhomZ() * w, w));
        }

        final var indices1 = new ArrayList<int[]>();
        final var indices2 = new ArrayList<int[]>();
        new VanGoghTriangulator3D().triangulate(inhomogeneous, indices1);
        final var triangles = new VanGoghTriangulator3D().triangulate(homogeneous, indices2);

        assertEquals(indices1.size(), indices2.size());
        for (var i = 0; i < indices1.size(); i++) {
            assertArrayEquals(indices1.get(i), indices2.get(i));
        }
        assertEquals(4e-6, totalArea(triangles), 1e-12);
    }

    @Test
    void triangulate_whenRandomConcavePolygonsOnRandomPlanes_areasAddUp() throws TriangulatorException {
        final var random = new Random(12345L);
        for (var n = 0; n < 300; n++) {
            final var numVertices = 5 + random.nextInt(8);
            final var scale = Math.pow(10.0, random.nextInt(13) - 6);

            // star shaped polygon around the origin with random radii
            final var angles = new double[numVertices];
            for (var i = 0; i < numVertices; i++) {
                angles[i] = 2.0 * Math.PI * (i + 0.1 + 0.8 * random.nextDouble()) / numVertices;
            }
            final var coords = new double[numVertices][];
            var area2d = 0.0;
            for (var i = 0; i < numVertices; i++) {
                final var radius = 0.3 + 0.7 * random.nextDouble();
                coords[i] = new double[]{radius * Math.cos(angles[i]), radius * Math.sin(angles[i])};
            }
            for (var i = 0; i < numVertices; i++) {
                final var j = (i + 1) % numVertices;
                area2d += coords[i][0] * coords[j][1] - coords[j][0] * coords[i][1];
            }
            area2d = Math.abs(area2d) / 2.0;

            final var vertices = randomPlaneVertices(random, scale, coords);
            final var triangles = new VanGoghTriangulator3D().triangulate(vertices);

            assertEquals(numVertices - 2, triangles.size());
            assertEquals(area2d * scale * scale, totalArea(triangles), 1e-9 * area2d * scale * scale);
        }
    }

    @Test
    void isEar_whenTinyPolygon_returnsExpectedResult() throws CoincidentPointsException {
        final var vertices = planarVertices(1e-6, L_SHAPE);

        // convex corner without other vertices inside
        assertTrue(VanGoghTriangulator3D.isEar(
                new Triangle3D(vertices.get(0), vertices.get(1), vertices.get(2)), vertices));
        // reflex corner
        assertFalse(VanGoghTriangulator3D.isEar(
                new Triangle3D(vertices.get(2), vertices.get(3), vertices.get(4)), vertices));
        // triangle containing another vertex of the polygon
        assertFalse(VanGoghTriangulator3D.isEar(
                new Triangle3D(vertices.get(5), vertices.get(0), vertices.get(1)), vertices));
    }

    private static final double ABSOLUTE_ERROR = 1e-8;
    private static final double DEFAULT_ORIENTATION_THRESHOLD = Math.PI / 2.0;

    private static final double MIN_RANDOM_DEGREES = -180.0;
    private static final double MAX_RANDOM_DEGREES = 180.0;

    private static final int MIN_SIDES = 6;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double[][] L_SHAPE = {{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 2}, {0, 2}};

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3, Triangulator3D.MIN_VERTICES);
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, Triangulator3D.DEFAULT_TRIANGULATOR_METHOD);
        assertEquals(VanGoghTriangulator3D.DEFAULT_ORIENTATION_THRESHOLD, Math.PI / 2.0, 0.0);
        assertEquals(0.0, VanGoghTriangulator3D.MIN_THRESHOLD, 0.0);
        assertEquals(3, VanGoghTriangulator3D.INHOM_COORDS);
    }

    @Test
    void constructor_whenCreated_getMethodReturnsExpectedMethod() {
        final var triangulator = new VanGoghTriangulator2D();
        assertNotNull(triangulator);

        // check method correctness
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void isPolygonOrientationReversed_whenReversedAndNot_returnsExpectedResult() throws NotEnoughVerticesException, CoincidentPointsException {
        // X: -1, Y: 0, Z: 5 (W: 1)
        final var v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        final var v2 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        final var v3 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        final var v4 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);


        // parallelepiped
        final var vertices1 = new ArrayList<Point3D>();
        final var vertices2 = new ArrayList<Point3D>();
        vertices1.add(v1);
        vertices1.add(v2);
        vertices1.add(v3);
        vertices1.add(v4);

        vertices2.add(v4);
        vertices2.add(v3);
        vertices2.add(v2);
        vertices2.add(v1);

        final var polygon1 = new Polygon3D(vertices1);
        // because order of vertices is reversed, orientation will have opposite
        // direction
        final var polygon2 = new Polygon3D(vertices2);

        var angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices2);
        assertEquals(Math.PI, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices2, ABSOLUTE_ERROR);
        assertEquals(Math.PI, angle, ABSOLUTE_ERROR);

        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon2);
        assertEquals(Math.PI, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon2, ABSOLUTE_ERROR);
        assertEquals(Math.PI, angle, ABSOLUTE_ERROR);

        // check that orientation is reversed
        assertTrue(VanGoghTriangulator3D.isPolygonOrientationReversed(vertices1, vertices2));
        assertTrue(VanGoghTriangulator3D.isPolygonOrientationReversed(vertices1, vertices2,
                DEFAULT_ORIENTATION_THRESHOLD));

        // trying with same polygon will return an angle of zero
        angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices1);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices1, ABSOLUTE_ERROR);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);

        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon1);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon1, ABSOLUTE_ERROR);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);

        // now orientation is not reversed
        assertFalse(VanGoghTriangulator3D.isPolygonOrientationReversed(vertices1, vertices1));
        assertFalse(VanGoghTriangulator3D.isPolygonOrientationReversed(vertices1, vertices1,
                DEFAULT_ORIENTATION_THRESHOLD));
    }

    @Test
    void isOrientationReversed_whenReversedAndNot_returnsExpectedResult() {
        final var randomizer = new UniformRandomizer();
        final var angle = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        if (Math.abs(angle) > VanGoghTriangulator3D.DEFAULT_ORIENTATION_THRESHOLD) {
            assertTrue(VanGoghTriangulator3D.isOrientationReversed(angle));
        } else {
            assertFalse(VanGoghTriangulator3D.isOrientationReversed(angle));
        }

        if (Math.abs(angle) > DEFAULT_ORIENTATION_THRESHOLD) {
            assertTrue(VanGoghTriangulator3D.isOrientationReversed(angle, DEFAULT_ORIENTATION_THRESHOLD));
        } else {
            assertFalse(VanGoghTriangulator3D.isOrientationReversed(angle, DEFAULT_ORIENTATION_THRESHOLD));
        }

        assertFalse(VanGoghTriangulator3D.isOrientationReversed(VanGoghTriangulator3D.DEFAULT_ORIENTATION_THRESHOLD));
        assertTrue(VanGoghTriangulator3D.isOrientationReversed(
                2.0 * VanGoghTriangulator3D.DEFAULT_ORIENTATION_THRESHOLD));

        assertFalse(VanGoghTriangulator3D.isOrientationReversed(
                DEFAULT_ORIENTATION_THRESHOLD, DEFAULT_ORIENTATION_THRESHOLD));
        assertTrue(VanGoghTriangulator3D.isOrientationReversed(
                2.0 * DEFAULT_ORIENTATION_THRESHOLD, DEFAULT_ORIENTATION_THRESHOLD));
    }

    @Test
    void isEar_whenEarAndNot_returnsExpectedResult() throws CoincidentPointsException {
        // X: -1, Y: 0, Z: 5 (W: 1)
        var v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        var v2 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        var v3 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        var v4 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        // Triangle
        final var polygonVertices = new ArrayList<Point3D>();

        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v4);

        // Check that the triangle is an ear with itself, by using any three
        // consecutive vertices

        // 1st triangle
        final var triangle = new Triangle3D(v1, v2, v4);

        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 2nd triangle
        triangle.setVertices(v2, v4, v1);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 3rd triangle
        triangle.setVertices(v4, v1, v2);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // Parallelepiped
        polygonVertices.clear();
        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v3);
        polygonVertices.add(v4);

        // all consecutive vertices of parallelepiped are also ears

        // 1st triangle
        triangle.setVertices(v1, v2, v3);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 2nd triangle
        triangle.setVertices(v2, v3, v4);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 3rd triangle
        triangle.setVertices(v3, v4, v1);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 4th triangle
        triangle.setVertices(v4, v1, v2);
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // General polygon
        // X: -1, Y: 0, Z: 5 (W: 1)
        v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 0, Y: 0.5, Z: 5 (W: 1)
        v2 = new InhomogeneousPoint3D(0.0, 0.5, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        v3 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        v4 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        final var v5 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        polygonVertices.clear();
        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v3);
        polygonVertices.add(v4);
        polygonVertices.add(v5);

        // 1st triangle
        triangle.setVertices(v1, v2, v3);

        // triangle is not an ear (orientation reversed)
        assertFalse(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 2nd triangle
        triangle.setVertices(v2, v3, v4);

        // triangle is an ear
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 3rd triangle
        triangle.setVertices(v3, v4, v5);

        // triangle is an ear
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 4th triangle
        triangle.setVertices(v4, v5, v1);

        // triangle is not an ear (point of polygon inside triangle)
        assertFalse(VanGoghTriangulator3D.isEar(triangle, polygonVertices));

        // 5th triangle
        triangle.setVertices(v5, v1, v2);

        // triangle is an ear
        assertTrue(VanGoghTriangulator3D.isEar(triangle, polygonVertices));
    }

    @Test
    void triangulate_whenKnownPolygon_returnsExpectedTriangles() throws TriangulatorException {
        // X: -1, Y: 0, Z: 5 (W: 1)
        var v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        var v2 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        var v3 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        var v4 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        // Test for Triangle polygon
        final var polygonVertices = new ArrayList<Point3D>();

        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v4);

        final var triangulator = new VanGoghTriangulator3D();
        var triangles = triangulator.triangulate(polygonVertices);

        // triangles contains a single triangle with vertices v1, v2 and v4
        assertEquals(1, triangles.size());
        final var triangle = triangles.get(0);
        assertTrue(triangle.getVertex1().equals(v1, ABSOLUTE_ERROR));
        assertTrue(triangle.getVertex2().equals(v2, ABSOLUTE_ERROR));
        assertTrue(triangle.getVertex3().equals(v4, ABSOLUTE_ERROR));

        // Test for Parallelepiped polygon
        polygonVertices.clear();
        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v3);
        polygonVertices.add(v4);

        triangles = triangulator.triangulate(polygonVertices);

        // parallelepiped is divided into 2 triangles
        assertEquals(2, triangles.size());
        // 1st triangle is formed by v4, v1 and v2
        Triangle3D triangle1 = triangles.get(0);
        assertTrue(triangle1.getVertex1().equals(v4, ABSOLUTE_ERROR));
        assertTrue(triangle1.getVertex2().equals(v1, ABSOLUTE_ERROR));
        assertTrue(triangle1.getVertex3().equals(v2, ABSOLUTE_ERROR));

        // 2nd triangle is formed by v2, v3 and v4
        Triangle3D triangle2 = triangles.get(1);
        assertTrue(triangle2.getVertex1().equals(v2, ABSOLUTE_ERROR));
        assertTrue(triangle2.getVertex2().equals(v3, ABSOLUTE_ERROR));
        assertTrue(triangle2.getVertex3().equals(v4, ABSOLUTE_ERROR));

        // General polygon
        // X: -1, Y: 0, Z: 5 (W: 1)
        v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 0, Y: 0.5, Z: 5 (W: 1)
        v2 = new InhomogeneousPoint3D(0.0, 0.5, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        v3 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        v4 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        final var v5 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        polygonVertices.clear();
        polygonVertices.add(v1);
        polygonVertices.add(v2);
        polygonVertices.add(v3);
        polygonVertices.add(v4);
        polygonVertices.add(v5);

        triangles = triangulator.triangulate(polygonVertices);

        // divided in 3 triangles
        assertEquals(3, triangles.size());
        // 1st triangle is formed by v4, v1 and v2
        triangle1 = triangles.get(0);
        assertTrue(triangle1.getVertex1().equals(v5, ABSOLUTE_ERROR));
        assertTrue(triangle1.getVertex2().equals(v1, ABSOLUTE_ERROR));
        assertTrue(triangle1.getVertex3().equals(v2, ABSOLUTE_ERROR));
        // 2nd triangle is formed by v5, v2 and v3
        triangle2 = triangles.get(1);
        assertTrue(triangle2.getVertex1().equals(v5, ABSOLUTE_ERROR));
        assertTrue(triangle2.getVertex2().equals(v2, ABSOLUTE_ERROR));
        assertTrue(triangle2.getVertex3().equals(v3, ABSOLUTE_ERROR));
        // 3rd triangle is formed by v3, v4 and v5
        final var triangle3 = triangles.get(2);
        assertTrue(triangle3.getVertex1().equals(v3, ABSOLUTE_ERROR));
        assertTrue(triangle3.getVertex2().equals(v4, ABSOLUTE_ERROR));
        assertTrue(triangle3.getVertex3().equals(v5, ABSOLUTE_ERROR));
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

        final var triangulator = new VanGoghTriangulator3D();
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

        var area2 = 0.0;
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
     * Checks that a convex polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConvexPolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new VanGoghTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new VanGoghTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new VanGoghTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new VanGoghTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    private static List<Point3D> buildPolygonVertices(final int sides, final double radius, final double theta) {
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
     * Builds a point lying on the plane z = 0.5 x + 0.25 y + 1.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @return point on the tilted plane.
     */
    private static Point3D onTiltedPlane(final double x, final double y) {
        return new InhomogeneousPoint3D(x, y, 0.5 * x + 0.25 * y + 1.0);
    }

    /**
     * Builds a convex polygon on a tilted plane.
     *
     * @return polygon vertices.
     */
    private static List<Point3D> convexTiltedPolygon() {
        return List.of(onTiltedPlane(0, 0), onTiltedPlane(2, 0), onTiltedPlane(3, 1.5), onTiltedPlane(1, 3),
                onTiltedPlane(-1, 1.5));
    }

    /**
     * Builds an L shaped concave polygon on a tilted plane.
     *
     * @return polygon vertices.
     */
    private static List<Point3D> concaveTiltedPolygon() {
        return List.of(onTiltedPlane(0, 0), onTiltedPlane(2, 0), onTiltedPlane(2, 1), onTiltedPlane(1, 1),
                onTiltedPlane(1, 2), onTiltedPlane(0, 2));
    }


    /**
     * Triangulates a polygon with indices and checks that indices are consistent with the triangles.
     *
     * @param triangulator triangulator to be used.
     * @param vertices     polygon vertices.
     * @param prefill      true to provide a pre-filled indices list.
     * @throws Exception if triangulation fails.
     */
    private static void assertPolygonIndices(final Triangulator3D triangulator, final List<Point3D> vertices,
                                             final boolean prefill) throws Exception {
        final var polygon = new Polygon3D(vertices);
        final var indices = new ArrayList<int[]>();
        if (prefill) {
            indices.add(new int[]{9, 9, 9});
            indices.add(new int[]{9, 9, 9});
        }
        final var triangles = triangulator.triangulate(polygon, indices);
        assertTrue(!triangles.isEmpty());
        assertEquals(triangles.size(), indices.size());
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        final var polygonVertices = polygon.getVertices();
        var area = 0.0;
        for (var i = 0; i < triangles.size(); i++) {
            assertEquals(3, indices.get(i).length);
            final var triangleVertices = triangles.get(i).getVertices();
            for (var k = 0; k < 3; k++) {
                assertSame(polygonVertices.get(indices.get(i)[k]), triangleVertices.get(k));
            }
            area += triangles.get(i).getArea();
        }
        assertEquals(Math.abs(polygon.getArea()), area, 1e-6);
    }

    /**
     * Builds the vertices of a polygon lying on an arbitrary plane.
     *
     * @param scale  scale applied to the polygon and to the offset of the plane.
     * @param coords 2D coordinates of the polygon.
     * @return vertices of the polygon.
     */
    private static List<Point3D> planarVertices(final double scale, final double[][] coords) {
        // orthonormal axes of the plane
        final var u = new double[]{2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0};
        final var v = new double[]{-2.0 / 3.0, 2.0 / 3.0, 1.0 / 3.0};
        return buildVertices(scale, coords, u, v);
    }

    /**
     * Builds the vertices of a polygon lying on a random plane.
     *
     * @param random random generator.
     * @param scale  scale applied to the polygon and to the offset of the plane.
     * @param coords 2D coordinates of the polygon.
     * @return vertices of the polygon.
     */
    private static List<Point3D> randomPlaneVertices(
            final Random random, final double scale, final double[][] coords) {
        final var u = normalize(new double[]{random.nextGaussian(), random.nextGaussian(), random.nextGaussian()});
        final var w = new double[]{random.nextGaussian(), random.nextGaussian(), random.nextGaussian()};
        final var dot = u[0] * w[0] + u[1] * w[1] + u[2] * w[2];
        final var v = normalize(new double[]{w[0] - dot * u[0], w[1] - dot * u[1], w[2] - dot * u[2]});
        return buildVertices(scale, coords, u, v);
    }

    private static List<Point3D> buildVertices(
            final double scale, final double[][] coords, final double[] u, final double[] v) {
        final var result = new ArrayList<Point3D>();
        for (final var c : coords) {
            result.add(new InhomogeneousPoint3D(
                    scale * (1.0 + c[0] * u[0] + c[1] * v[0]),
                    scale * (2.0 + c[0] * u[1] + c[1] * v[1]),
                    scale * (3.0 + c[0] * u[2] + c[1] * v[2])));
        }
        return result;
    }

    private static double[] normalize(final double[] vector) {
        final var norm = Math.sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
        return new double[]{vector[0] / norm, vector[1] / norm, vector[2] / norm};
    }

    /**
     * Sums the area of triangles.
     *
     * @param triangles triangles.
     * @return total area.
     */
    private static double totalArea(final List<Triangle3D> triangles) {
        var area = 0.0;
        for (final var t : triangles) {
            area += t.getArea();
        }
        return area;
    }

    /**
     * Checks that a degenerate polygon is rejected through the four triangulate overloads.
     *
     * @param scale  scale applied to the coordinates.
     * @param coords x and y coordinates of the vertices, interleaved.
     */
    private static void assertDegenerate(final double scale, final double... coords) {
        final var points = new double[coords.length / 2][];
        for (var i = 0; i < points.length; i++) {
            points[i] = new double[]{coords[2 * i], coords[2 * i + 1]};
        }
        final var vertices = planarVertices(scale, points);
        final var triangulator = new VanGoghTriangulator3D();
        final var indices = new ArrayList<int[]>();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices, indices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(new Polygon3D(vertices)));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(new Polygon3D(vertices), indices));
    }
}
