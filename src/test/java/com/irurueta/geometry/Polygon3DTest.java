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

import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Utils;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class Polygon3DTest {

    private static final long DISTANCE_SEED = 20261217L;
    private static final double DISTANCE_ERROR = 1e-7;

    private static final int MIN_SIDES = 6;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-8;
    private static final double EPS = 1e-9;

    private static final int INHOM_COORDS = 3;

    private static final int TIMES = 100;

    private static final long RANDOM_SEED = 12345L;
    private static final int RANDOM_PLANES = 10000;
    private static final double ANGLE_ERROR = 1e-6;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(1e-9, Polygon3D.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, Polygon3D.MIN_THRESHOLD, 0.0);
        assertEquals(3, Polygon3D.MIN_VERTICES);
        assertEquals(3, Polygon3D.INHOM_COORDS);
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, Polygon3D.DEFAULT_TRIANGULATOR_METHOD);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        // build polygon
        var polygon = new Polygon3D(vertices);

        // check correctness
        assertFalse(polygon.isTriangulated());
        assertEquals(polygon.getVertices(), vertices);
        assertEquals(Polygon3D.DEFAULT_TRIANGULATOR_METHOD, polygon.getTriangulatorMethod());

        final var iterator1 = polygon.getVertices().iterator();
        final var iterator2 = vertices.iterator();

        while (iterator1.hasNext() && iterator2.hasNext()) {
            final var vertex1 = iterator1.next();
            final var vertex2 = iterator2.next();
            assertTrue(vertex1.equals(vertex2, ABSOLUTE_ERROR));
        }

        // Force NotEnoughVerticesException
        final var vertex1 = vertices.get(0);
        final var vertex2 = vertices.get(1);
        vertices.clear();
        vertices.add(vertex1);
        vertices.add(vertex2);
        assertThrows(NotEnoughVerticesException.class, () -> new Polygon3D(vertices));
    }

    @Test
    void setTriangulatorMethod_whenValid_getTriangulatorMethodReturnsSameValue() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        // build polygon
        final var polygon = new Polygon3D(vertices);

        // check correctness
        assertEquals(Polygon3D.DEFAULT_TRIANGULATOR_METHOD, polygon.getTriangulatorMethod());

        // set new method
        polygon.setTriangulatorMethod(TriangulatorMethod.VAN_GOGH_TRIANGULATOR);
        // check correctness
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, polygon.getTriangulatorMethod());

        // every method can be set
        for (final var method : TriangulatorMethod.values()) {
            polygon.setTriangulatorMethod(method);
            assertEquals(method, polygon.getTriangulatorMethod());
        }
    }

    @Test
    void triangulate_whenAnyTriangulatorMethod_isConsistentWithVanGogh() throws NotEnoughVerticesException, TriangulatorException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        final var vertices = buildPolygonVertices(sides, radius, theta);
        final var reference = new Polygon3D(vertices);
        reference.setTriangulatorMethod(TriangulatorMethod.VAN_GOGH_TRIANGULATOR);
        final var referenceTriangles = reference.getTriangles();
        final var referenceArea = reference.getArea();
        final var inside = reference.getTriangles().get(0).getCenter();

        for (final var method : new TriangulatorMethod[]{TriangulatorMethod.DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.AUTOMATIC_TRIANGULATOR}) {
            final var polygon = new Polygon3D(vertices);
            polygon.setTriangulatorMethod(method);
            assertEquals(method, polygon.getTriangulatorMethod());

            final var triangles = polygon.getTriangles();
            assertEquals(referenceTriangles.size(), triangles.size());

            var area = 0.0;
            for (final var triangle : triangles) {
                area += triangle.getArea();
            }
            assertEquals(referenceArea, area, ABSOLUTE_ERROR * Math.max(1.0, referenceArea));
            assertEquals(reference.isInside(inside), polygon.isInside(inside));
        }
    }

    @Test
    void setVertices_whenDefaultList_getVerticesReturnsSameList() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        // build polygon vertices
        final var polygon = new Polygon3D(vertices);
        assertEquals(vertices, polygon.getVertices());

        // build new vertices
        sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        final var vertices2 = buildPolygonVertices(sides, radius, theta);

        polygon.setVertices(vertices2);
        assertEquals(vertices2, polygon.getVertices());
    }

    @Test
    void setVertices_whenLinkedList_getVerticesReturnsSameList() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // build vertices list
        final var vertices = new LinkedList<Point3D>(buildPolygonVertices(sides, radius, theta));

        // build polygon vertices
        final var polygon = new Polygon3D(vertices);
        assertEquals(vertices, polygon.getVertices());

        // build new vertices
        sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        final var vertices2 = new LinkedList<Point3D>(buildPolygonVertices(sides, radius, theta));

        polygon.setVertices(vertices2);
        assertEquals(vertices2, polygon.getVertices());
    }

    @Test
    void getArea_whenValid_returnsExpectedArea() throws NotEnoughVerticesException {
        // X: -1, Y: 0, Z: 5 (W: 1)
        final var v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        final var v2 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        final var v3 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        final var v4 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        final var vertices = new ArrayList<Point3D>();
        vertices.add(v1);
        vertices.add(v2);
        vertices.add(v3);
        vertices.add(v4);

        final var polygon = new Polygon3D(vertices);
        assertEquals(2.0, polygon.getArea(), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenValidPolygon_isTriangulatedAndAreaAreConsistent() throws NotEnoughVerticesException, TriangulatorException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        final var polygon = new Polygon3D(vertices);

        final var triangulator = new VanGoghTriangulator3D();

        // expected area is the sum of the areas of the triangles forming this
        // polygon
        var area = 0.0;
        for (final var triangle : triangulator.triangulate(vertices)) {
            area += triangle.getArea();
        }

        assertFalse(polygon.isTriangulated());
        final var triangles = polygon.getTriangles();
        assertTrue(polygon.isTriangulated());

        var areaTriangles = 0.0;
        for (final var triangle : triangles) {
            areaTriangles += triangle.getArea();
        }

        assertEquals(area, polygon.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaTriangles, polygon.getArea(), ABSOLUTE_ERROR);

        // triangulate again
        polygon.triangulate();

        assertTrue(polygon.isTriangulated());
    }

    @Test
    void getPerimeter_whenValid_returnsExpectedPerimeter() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        final var polygon = new Polygon3D(vertices);

        final var iterator = vertices.iterator();
        var prevVertex = iterator.next();
        var perimeter = 0.0;
        while (iterator.hasNext()) {
            final var curVertex = iterator.next();
            perimeter += curVertex.distanceTo(prevVertex);
            prevVertex = curVertex;
        }

        // compare distance of last vertex with first one
        perimeter += prevVertex.distanceTo(vertices.get(0));

        assertEquals(perimeter, polygon.getPerimeter(), ABSOLUTE_ERROR);

        // Test for a triangle
        sides = 3;
        final var vertices2 = buildPolygonVertices(sides, radius, theta);
        final var triangle = new Triangle3D(vertices2.get(0), vertices2.get(1), vertices2.get(2));
        polygon.setVertices(vertices2);
        assertEquals(triangle.getPerimeter(), polygon.getPerimeter(), ABSOLUTE_ERROR);
    }

    @Test
    void isInside_whenPointsInsideAndOutside_returnsExpectedResult() throws NotEnoughVerticesException, TriangulatorException {

        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var phi = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, phi);

        final var polygon = new Polygon3D(vertices);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        // create point inside of vertex

        final var inside = new InhomogeneousPoint3D(
                radius / 2.0 * Math.cos(theta) * Math.cos(phi),
                radius / 2.0 * Math.sin(theta) * Math.cos(phi),
                radius * Math.sin(phi));

        // create point outside of vertex
        final var outside = new InhomogeneousPoint3D(
                2.0 * radius * Math.cos(theta) * Math.cos(phi),
                2.0 * radius * Math.sin(theta) * Math.cos(phi),
                radius * Math.sin(phi));

        assertTrue(polygon.isInside(inside));
        assertTrue(polygon.isInside(inside, ABSOLUTE_ERROR));
        assertFalse(polygon.isInside(outside));
        assertFalse(polygon.isInside(outside, ABSOLUTE_ERROR));

        // check that vertices are inside
        for (final var vertex : vertices) {
            assertTrue(polygon.isInside(vertex));
            assertTrue(polygon.isInside(vertex, ABSOLUTE_ERROR));
        }

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> polygon.isInside(inside, -ABSOLUTE_ERROR));
    }

    @Test
    void getCenter_whenValid_returnsExpectedCenter() throws NotEnoughVerticesException {
        // Generate random vertices
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        var inhomX = 0.0;
        var inhomY = 0.0;
        var inhomZ = 0.0;
        for (final var vertex : vertices) {
            inhomX += vertex.getInhomX() / (double) sides;
            inhomY += vertex.getInhomY() / (double) sides;
            inhomZ += vertex.getInhomZ() / (double) sides;
        }

        final var center = new InhomogeneousPoint3D(inhomX, inhomY, inhomZ);

        final var polygon = new Polygon3D(vertices);

        assertTrue(center.equals(polygon.getCenter(), ABSOLUTE_ERROR));
        final var center2 = Point3D.create();
        polygon.center(center2);
        assertTrue(center.equals(center2, ABSOLUTE_ERROR));
    }

    @Test
    void isLocus_whenPointsAroundPolygon_shortestDistanceAndClosestPointAreConsistent() throws NotEnoughVerticesException, TriangulatorException,
            CoincidentPointsException {

        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
            final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
            // isLocus compares the sum of distances to both vertices of a side with the length of the side (at most
            // equal to radius, since there are at least 6 sides). A point at distance dist from the side exceeds that
            // length by at least 2 * dist^2 / radius, hence the minimum distance makes it larger than any threshold
            // used below
            var dist = randomizer.nextDouble(Math.sqrt(ABSOLUTE_ERROR * radius), radius / 2.0);
            final var phi = 0.0;

            final var theta = Math.toRadians(randomizer.nextDouble(0.0, 2.0 * MAX_ANGLE_DEGREES));

            var n = (int) (theta / (2 * Math.PI) * (double) sides);

            final var vertices = buildPolygonVertices(sides, radius, phi);

            final var point1 = vertices.get(n);
            n = (n + 1) % sides;
            final var point2 = vertices.get(n);

            final var line = new Line3D(point1, point2);
            line.normalize();

            final var line2D = new Line2D(
                    new InhomogeneousPoint2D(point1.getInhomX(), point1.getInhomY()),
                    new InhomogeneousPoint2D(point2.getInhomX(), point2.getInhomY()));
            // to increase accuracy
            line2D.normalize();
            assertEquals(point1.getInhomZ(), point2.getInhomZ(), ABSOLUTE_ERROR);

            final var direction = line2D.getDirectorVector();
            final var norm = Utils.normF(direction);
            ArrayUtils.multiplyByScalar(direction, 1.0 / norm, direction);

            // find point laying on the line between polygon vertices
            final var testPoint = new InhomogeneousPoint3D(
                    radius * Math.cos(theta) * Math.cos(phi),
                    radius * Math.sin(theta) * Math.cos(phi),
                    radius * Math.sin(phi));
            // point below is locus of polygon
            final var locusPoint = line.getClosestPoint(testPoint);
            // locus point is between point1 and point2
            assertTrue(locusPoint.isBetween(point1, point2));

            // move point a little bit away from locus
            final var notLocusPoint = new InhomogeneousPoint3D(
                    locusPoint.getInhomX() + dist * direction[0],
                    locusPoint.getInhomY() + dist * direction[1],
                    locusPoint.getInhomZ());
            // ensure that notLocusPoint lies outside of polygon
            final var polygon = new Polygon3D(vertices);

            if (polygon.isInside(notLocusPoint)) {
                // change sign of dist to move point in opposite direction
                dist *= -1.0;
                notLocusPoint.setInhomogeneousCoordinates(
                        locusPoint.getInhomX() + dist * direction[0],
                        locusPoint.getInhomY() + dist * direction[1],
                        locusPoint.getInhomZ());
            }
            assertFalse(polygon.isInside(notLocusPoint));

            // check that notLocusPoint is at distance dist from line
            assertEquals(line.getDistance(notLocusPoint), Math.abs(dist), ABSOLUTE_ERROR);

            assertTrue(polygon.isLocus(locusPoint));
            assertTrue(polygon.isLocus(locusPoint, ABSOLUTE_ERROR));

            // because point is locus, the shortest distance is zero and it is the closest point
            assertEquals(0.0, polygon.getShortestDistance(locusPoint), ABSOLUTE_ERROR);
            assertTrue(polygon.getClosestPoint(locusPoint).equals(locusPoint, ABSOLUTE_ERROR));
            final var closestPoint = Point3D.create();
            polygon.closestPoint(locusPoint, closestPoint);
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));

            assertFalse(polygon.isLocus(notLocusPoint));
            assertFalse(polygon.isLocus(notLocusPoint, EPS));

            // not locus point is at distance dist from polygon
            assertEquals(Math.abs(dist), polygon.getShortestDistance(notLocusPoint), ABSOLUTE_ERROR);

            // and the closest point to polygon is locusPoint
            assertTrue(polygon.getClosestPoint(notLocusPoint).equals(new InhomogeneousPoint3D(locusPoint),
                    ABSOLUTE_ERROR));

            polygon.closestPoint(notLocusPoint, closestPoint);
            assertTrue(closestPoint.equals(new InhomogeneousPoint3D(locusPoint), ABSOLUTE_ERROR));
            assertTrue(closestPoint.equals(new InhomogeneousPoint3D(locusPoint), ABSOLUTE_ERROR));

            // with a large enough threshold, not locus point is considered as locus
            assertTrue(polygon.isLocus(notLocusPoint, radius * radius));

            // all vertices of polygon are also locus
            for (final var vertex : vertices) {
                assertTrue(polygon.isLocus(vertex));
                assertTrue(polygon.isLocus(vertex, ABSOLUTE_ERROR));
                // because vertices are locus, shortest distance is 0.0 and it is
                // the closest point
                assertEquals(0.0, polygon.getShortestDistance(vertex), ABSOLUTE_ERROR);
                assertTrue(polygon.getClosestPoint(vertex).equals(vertex, ABSOLUTE_ERROR));
                polygon.closestPoint(vertex, closestPoint);
                assertTrue(closestPoint.equals(vertex, ABSOLUTE_ERROR));
                assertTrue(closestPoint.equals(vertex, ABSOLUTE_ERROR));
            }

            // Force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> polygon.isLocus(locusPoint, -ABSOLUTE_ERROR));
        }
    }

    @Test
    void getOrientation_whenValidPolygon_returnsExpectedOrientation() throws NotEnoughVerticesException, CoincidentPointsException, ColinearPointsException {

        // Test 1st for known values

        // X: -1, Y: 0, Z: 5 (W: 1)
        final var v1 = new InhomogeneousPoint3D(-1.0, 0.0, 5.0);
        // X: 1, Y: 0, Z: 5 (W: 1)
        final var v2 = new InhomogeneousPoint3D(1.0, 0.0, 5.0);
        // X: 2, Y: 1, Z: 5 (W: 1)
        final var v3 = new InhomogeneousPoint3D(2.0, 1.0, 5.0);
        // X: 0, Y: 1, Z: 5 (W: 1)
        final var v4 = new InhomogeneousPoint3D(0.0, 1.0, 5.0);

        final var vertices1 = new ArrayList<Point3D>();
        vertices1.add(v1);
        vertices1.add(v2);
        vertices1.add(v3);
        vertices1.add(v4);

        final var polygon1 = new Polygon3D(vertices1);

        var expectedOrientation = new double[INHOM_COORDS];
        expectedOrientation[0] = 0.0;
        expectedOrientation[1] = 0.0;
        expectedOrientation[2] = 1.0;

        final var orientation1 = polygon1.getOrientation();
        assertArrayEquals(expectedOrientation, orientation1, ABSOLUTE_ERROR);
        final var orientation2 = polygon1.getOrientation(ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation2, ABSOLUTE_ERROR);
        final var orientation3 = new double[INHOM_COORDS];
        polygon1.orientation(orientation3);
        assertArrayEquals(expectedOrientation, orientation3, ABSOLUTE_ERROR);
        polygon1.orientation(orientation3, ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation3, ABSOLUTE_ERROR);
        final var orientation4 = Polygon3D.orientation(vertices1);
        assertArrayEquals(expectedOrientation, orientation4, ABSOLUTE_ERROR);
        final var orientation5 = Polygon3D.orientation(vertices1, ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation5, ABSOLUTE_ERROR);
        final var orientation6 = Polygon3D.orientation(polygon1);
        assertArrayEquals(expectedOrientation, orientation6, ABSOLUTE_ERROR);
        final var orientation7 = Polygon3D.orientation(polygon1, ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation7, ABSOLUTE_ERROR);
        final var orientation8 = new double[INHOM_COORDS];
        Polygon3D.orientation(vertices1, orientation8);
        assertArrayEquals(expectedOrientation, orientation8, ABSOLUTE_ERROR);
        Polygon3D.orientation(vertices1, orientation8, ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation8, ABSOLUTE_ERROR);
        Polygon3D.orientation(polygon1, orientation8);
        assertArrayEquals(expectedOrientation, orientation8, ABSOLUTE_ERROR);
        Polygon3D.orientation(polygon1, orientation8, ABSOLUTE_ERROR);
        assertArrayEquals(expectedOrientation, orientation8, ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> polygon1.getOrientation(-ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class, () -> polygon1.orientation(orientation8, -ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class, () -> Polygon3D.orientation(vertices1, -ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class, () -> Polygon3D.orientation(polygon1, -ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.orientation(vertices1, orientation8, -ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.orientation(polygon1, orientation8, -ABSOLUTE_ERROR));

        final var orientation9 = new double[INHOM_COORDS + 1];
        assertThrows(IllegalArgumentException.class, () -> polygon1.orientation(orientation9));
        assertThrows(IllegalArgumentException.class, () -> polygon1.orientation(orientation9, ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class, () -> Polygon3D.orientation(vertices1, orientation9));
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.orientation(vertices1, orientation9, ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class, () -> Polygon3D.orientation(polygon1, orientation9));
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.orientation(polygon1, orientation9, ABSOLUTE_ERROR));

        // Force CoincidentPointsException
        vertices1.clear();
        vertices1.add(v1);
        vertices1.add(v1);
        vertices1.add(v1);
        final var polygon2 = new Polygon3D(vertices1);
        final var orientation10 = new double[INHOM_COORDS];
        assertThrows(CoincidentPointsException.class, polygon2::getOrientation);
        assertThrows(CoincidentPointsException.class, () -> polygon2.getOrientation(ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> polygon2.orientation(orientation10));
        assertThrows(CoincidentPointsException.class, () -> polygon2.orientation(orientation10, ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(vertices1));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(vertices1, ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(polygon2));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(polygon2, ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(vertices1, orientation10));
        assertThrows(CoincidentPointsException.class,
                () -> Polygon3D.orientation(vertices1, orientation10, ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.orientation(polygon2, orientation10));
        assertThrows(CoincidentPointsException.class,
                () -> Polygon3D.orientation(polygon2, orientation10, ABSOLUTE_ERROR));

        // now test with random values
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices2 = buildPolygonVertices(sides, radius, theta);

        final var polygon3 = new Polygon3D(vertices2);

        // build plane from 3 vertices
        final var plane = new Plane(vertices2.get(0), vertices2.get(1), vertices2.get(2));
        expectedOrientation = plane.getDirectorVector();
        // normalize it
        final var norm = Utils.normF(expectedOrientation);
        ArrayUtils.multiplyByScalar(expectedOrientation, 1.0 / norm, expectedOrientation);

        // check correctness
        final var orientation11 = polygon3.getOrientation();

        assertArrayEquals(absArray(orientation11), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation12 = polygon3.getOrientation(ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation12), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation13 = new double[INHOM_COORDS];
        polygon3.orientation(orientation13);
        assertArrayEquals(absArray(orientation13), absArray(expectedOrientation), ABSOLUTE_ERROR);
        polygon3.orientation(orientation13, ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation13), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation14 = Polygon3D.orientation(vertices2);
        assertArrayEquals(absArray(orientation14), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation15 = Polygon3D.orientation(vertices2, ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation15), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation16 = Polygon3D.orientation(polygon3);
        assertArrayEquals(absArray(orientation16), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation17 = Polygon3D.orientation(polygon3, ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation17), absArray(expectedOrientation), ABSOLUTE_ERROR);
        final var orientation18 = new double[INHOM_COORDS];
        Polygon3D.orientation(vertices2, orientation18);
        assertArrayEquals(absArray(orientation18), absArray(expectedOrientation), ABSOLUTE_ERROR);
        Polygon3D.orientation(vertices2, orientation18, ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation18), absArray(expectedOrientation), ABSOLUTE_ERROR);
        Polygon3D.orientation(polygon3, orientation18);
        assertArrayEquals(absArray(orientation18), absArray(expectedOrientation), ABSOLUTE_ERROR);
        Polygon3D.orientation(polygon3, orientation18, ABSOLUTE_ERROR);
        assertArrayEquals(absArray(orientation18), absArray(expectedOrientation), ABSOLUTE_ERROR);
    }

    @Test
    void getAngleBetweenPolygons_whenValid_returnsExpectedAngle() throws NotEnoughVerticesException, CoincidentPointsException {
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

        // trying with same polygon will return an angle of zero
        angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices1);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(vertices1, vertices1, ABSOLUTE_ERROR);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);

        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon1);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);
        angle = Polygon3D.getAngleBetweenPolygons(polygon1, polygon1, ABSOLUTE_ERROR);
        assertEquals(0.0, angle, ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.getAngleBetweenPolygons(vertices1, vertices2, -ABSOLUTE_ERROR));
        assertThrows(IllegalArgumentException.class,
                () -> Polygon3D.getAngleBetweenPolygons(polygon1, polygon2, -ABSOLUTE_ERROR));

        // Force CoincidentPointsException
        vertices1.clear();
        vertices1.add(v1);
        vertices1.add(v1);
        vertices1.add(v1);

        vertices2.clear();
        vertices2.add(v2);
        vertices2.add(v2);
        vertices2.add(v2);

        polygon1.setVertices(vertices1);
        polygon2.setVertices(vertices2);
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.getAngleBetweenPolygons(vertices1, vertices2));
        assertThrows(CoincidentPointsException.class,
                () -> Polygon3D.getAngleBetweenPolygons(vertices1, vertices2, ABSOLUTE_ERROR));
        assertThrows(CoincidentPointsException.class, () -> Polygon3D.getAngleBetweenPolygons(polygon1, polygon2));
        assertThrows(CoincidentPointsException.class,
                () -> Polygon3D.getAngleBetweenPolygons(polygon1, polygon2, ABSOLUTE_ERROR));
    }

    @Test
    void getAngleBetweenPolygons_whenSamePolygonOnRandomPlanes_returnsZeroNeverNaN()
            throws CoincidentPointsException {
        final var random = new Random(RANDOM_SEED);
        for (var i = 0; i < RANDOM_PLANES; i++) {
            final var vertices = randomTriangle(random);

            final var angle = Polygon3D.getAngleBetweenPolygons(vertices, vertices);

            assertFalse(Double.isNaN(angle));
            assertEquals(0.0, angle, ANGLE_ERROR);
        }
    }

    @Test
    void getAngleBetweenPolygons_whenReversedPolygonOnRandomPlanes_returnsPiNeverNaN()
            throws CoincidentPointsException {
        final var random = new Random(RANDOM_SEED);
        for (var i = 0; i < RANDOM_PLANES; i++) {
            final var vertices = randomTriangle(random);
            final var reversed = new ArrayList<>(vertices);
            Collections.reverse(reversed);

            final var angle = Polygon3D.getAngleBetweenPolygons(vertices, reversed);

            assertFalse(Double.isNaN(angle));
            assertEquals(Math.PI, angle, ANGLE_ERROR);
        }
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws NotEnoughVerticesException, TriangulatorException, IOException,
            ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
        final var theta = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius, theta);

        // build polygon
        var polygon1 = new Polygon3D(vertices);
        polygon1.triangulate();

        assertSame(vertices, polygon1.getVertices());
        assertFalse(polygon1.getTriangles().isEmpty());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(polygon1);
        final var polygon2 = SerializationHelper.<Polygon3D>deserialize(bytes);

        assertNotSame(polygon1, polygon2);
        assertEquals(polygon1.getVertices(), polygon2.getVertices());
        assertNotSame(polygon1.getVertices(), polygon2.getVertices());
        assertEquals(polygon1.getTriangles().size(), polygon2.getTriangles().size());
    }

    @Test
    void isConvex_whenConvexPolygonsInArbitraryPlane_returnsTrueForBothOrientations()
            throws NotEnoughVerticesException {
        final var triangle = toPlane(0, 0, 4, 0, 0, 3);
        final var square = toPlane(0, 0, 2, 0, 2, 2, 0, 2);
        assertTrue(Polygon3D.isConvex(triangle, Polygon3D.DEFAULT_THRESHOLD));
        assertTrue(Polygon3D.isConvex(square, Polygon3D.DEFAULT_THRESHOLD));
        assertTrue(new Polygon3D(square).isConvex());
        assertTrue(new Polygon3D(square).isConvex(1e-12));

        final var reversed = new ArrayList<>(square);
        java.util.Collections.reverse(reversed);
        assertTrue(Polygon3D.isConvex(reversed, Polygon3D.DEFAULT_THRESHOLD));

        for (var sides = 3; sides <= MAX_SIDES; sides++) {
            final var vertices = buildPolygonVertices(sides, 2.0, 0.3);
            assertTrue(Polygon3D.isConvex(vertices, Polygon3D.DEFAULT_THRESHOLD));
        }
    }

    @Test
    void isConvex_whenConcavePolygonsInArbitraryPlane_returnsFalse() throws NotEnoughVerticesException {
        final var lShape = toPlane(0, 0, 2, 0, 2, 1, 1, 1, 1, 2, 0, 2);
        final var arrow = toPlane(0, 0, 2, 1, 4, 0, 2, 4);

        assertFalse(Polygon3D.isConvex(lShape, Polygon3D.DEFAULT_THRESHOLD));
        assertFalse(Polygon3D.isConvex(arrow, Polygon3D.DEFAULT_THRESHOLD));
        assertFalse(new Polygon3D(lShape).isConvex());
        assertFalse(new Polygon3D(arrow).isConvex(1e-6));
    }

    @Test
    void isConvex_whenColinearRepeatedOrSelfIntersectingVertices_returnsFalse() {
        assertFalse(Polygon3D.isConvex(toPlane(0, 0, 1, 0, 2, 0, 2, 2, 0, 2), Polygon3D.DEFAULT_THRESHOLD));
        assertFalse(Polygon3D.isConvex(toPlane(0, 0, 2, 0, 2, 0, 2, 2, 0, 2), Polygon3D.DEFAULT_THRESHOLD));

        final var pentagram = new double[10];
        for (var i = 0; i < 5; i++) {
            final var angle = 2.0 * Math.PI * ((i * 2) % 5) / 5.0;
            pentagram[2 * i] = Math.cos(angle);
            pentagram[2 * i + 1] = Math.sin(angle);
        }
        assertFalse(Polygon3D.isConvex(toPlane(pentagram), Polygon3D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenSlightlyNonPlanarConvexQuad_returnsTrue() {
        final var vertices = new ArrayList<Point3D>();
        vertices.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(2.0, 0.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(2.0, 2.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(0.0, 2.0, 0.01));

        assertTrue(Polygon3D.isConvex(vertices, Polygon3D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenFoldedPolygonWithConcaveProjection_returnsFalse() {
        final var vertices = new ArrayList<Point3D>();
        vertices.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(2.0, 1.0, 1.0));
        vertices.add(new InhomogeneousPoint3D(4.0, 0.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(2.0, 4.0, 1.0));

        assertFalse(Polygon3D.isConvex(vertices, Polygon3D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenDegenerateColinearVertices_returnsFalse() {
        final var vertices = new ArrayList<Point3D>();
        vertices.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        vertices.add(new InhomogeneousPoint3D(1.0, 1.0, 1.0));
        vertices.add(new InhomogeneousPoint3D(2.0, 2.0, 2.0));
        vertices.add(new InhomogeneousPoint3D(3.0, 3.0, 3.0));

        assertFalse(Polygon3D.isConvex(vertices, Polygon3D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenNegativeThreshold_throwsIllegalArgumentException() throws NotEnoughVerticesException {
        final var vertices = toPlane(0, 0, 2, 0, 2, 2, 0, 2);
        final var polygon = new Polygon3D(vertices);

        assertThrows(IllegalArgumentException.class, () -> Polygon3D.isConvex(vertices, -1.0));
        assertThrows(IllegalArgumentException.class, () -> polygon.isConvex(-1.0));
    }

    @Test
    void isConvex_whenInvalidVertices_returnsFalse() {
        assertFalse(Polygon3D.isConvex(null, Polygon3D.DEFAULT_THRESHOLD));
        assertFalse(Polygon3D.isConvex(toPlane(0, 0, 1, 0), Polygon3D.DEFAULT_THRESHOLD));
        assertFalse(Polygon3D.isConvex(toPlane(0, 0, 2, 0, Double.NaN, 2), Polygon3D.DEFAULT_THRESHOLD));

        final var withNull = toPlane(0, 0, 2, 0, 2, 2);
        withNull.add(null);
        assertFalse(Polygon3D.isConvex(withNull, Polygon3D.DEFAULT_THRESHOLD));

        final var atInfinity = toPlane(0, 0, 2, 0, 2, 2);
        atInfinity.add(new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0));
        assertFalse(Polygon3D.isConvex(atInfinity, Polygon3D.DEFAULT_THRESHOLD));
    }

    @Test
    void getShortestDistance_whenRandomPoints_returnsDistanceToClosestSide() throws Exception {
        final var random = new Random(DISTANCE_SEED);
        for (var t = 0; t < 1000; t++) {
            final var vertices = new ArrayList<Point3D>();
            for (var i = 0; i < 5; i++) {
                final var radius = 2.0 + 6.0 * random.nextDouble();
                final var x = radius * Math.cos(0.4 * Math.PI * i);
                final var y = radius * Math.sin(0.4 * Math.PI * i);
                vertices.add(new InhomogeneousPoint3D(x, 2.0 * x + y, y));
            }
            final var polygon = new Polygon3D(vertices);
            final var point = new InhomogeneousPoint3D(-10.0 + 20.0 * random.nextDouble(),
                    -10.0 + 20.0 * random.nextDouble(),
                    -10.0 + 20.0 * random.nextDouble());

            final var expected = boundaryDistance(point, vertices);
            assertEquals(expected, polygon.getShortestDistance(point), DISTANCE_ERROR);

            final var closest = polygon.getClosestPoint(point);
            assertEquals(expected, closest.distanceTo(point), DISTANCE_ERROR);
            assertEquals(0.0, boundaryDistance(closest, vertices), DISTANCE_ERROR);
        }
    }

    @Test
    void getShortestDistance_whenVertexIsCloserThanOtherSides_returnsDistanceToVertex() throws Exception {
        // the projection of the point falls within the short upper side, but the right lower vertex is closer
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0.0, 0.0, 0.0), new InhomogeneousPoint3D(10.0, 0.0, 0.0),
                new InhomogeneousPoint3D(12.0, 9.0, 0.0), new InhomogeneousPoint3D(0.0, 9.0, 0.0));
        final var polygon = new Polygon3D(vertices);
        final var point = new InhomogeneousPoint3D(11.0, -1.0, 0.0);

        assertEquals(Math.sqrt(2.0), polygon.getShortestDistance(point), DISTANCE_ERROR);
        assertEquals(new InhomogeneousPoint3D(10.0, 0.0, 0.0), polygon.getClosestPoint(point));
    }

    @Test
    void constructor_whenPolygon_copiesVerticesAndTriangulatorMethod() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        polygon.setTriangulatorMethod(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR);

        final var copy = new Polygon3D(polygon);

        assertNotSame(polygon, copy);
        assertNotSame(polygon.getVertices(), copy.getVertices());
        assertEquals(polygon.getVertices(), copy.getVertices());
        for (var i = 0; i < polygon.getVertices().size(); i++) {
            assertNotSame(polygon.getVertices().get(i), copy.getVertices().get(i));
        }
        assertFalse(copy.isTriangulated());
        assertEquals(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR, copy.getTriangulatorMethod());
    }

    @Test
    void constructor_whenNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Polygon3D((Polygon3D) null));
    }

    @Test
    void copy_whenNotTriangulated_returnsNotTriangulatedCopy() throws Exception {
        final var polygon = new Polygon3D(createVertices());

        final var copy = polygon.copy();

        assertSame(Polygon3D.class, copy.getClass());
        assertFalse(copy.isTriangulated());
        assertEquals(polygon.getVertices(), copy.getVertices());

        // independence in both directions
        copy.getVertices().get(0).setInhomogeneousCoordinates(99.0, 99.0, 99.0);
        assertNotEquals(polygon.getVertices().get(0), copy.getVertices().get(0));
        polygon.getVertices().remove(polygon.getVertices().size() - 1);
        assertEquals(polygon.getVertices().size() + 1, copy.getVertices().size());
    }

    @Test
    void copy_whenTriangulated_buildsTrianglesWithCopiedVertices() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        final var triangles = polygon.getTriangles();

        final var copy = polygon.copy();

        assertTrue(copy.isTriangulated());
        final var copyTriangles = copy.getTriangles();
        assertNotSame(triangles, copyTriangles);
        assertEquals(triangles.size(), copyTriangles.size());
        for (var i = 0; i < triangles.size(); i++) {
            final var triangle = triangles.get(i);
            final var copyTriangle = copyTriangles.get(i);
            assertNotSame(triangle, copyTriangle);
            for (var j = 0; j < 3; j++) {
                final var vertex = vertexOf(triangle, j);
                final var copyVertex = vertexOf(copyTriangle, j);
                assertEquals(vertex, copyVertex);
                assertTrue(containsInstance(copy.getVertices(), copyVertex));
                assertFalse(containsInstance(polygon.getVertices(), copyVertex));
            }
        }
    }

    @Test
    void copy_whenTriangleVertexIsNotInVertices_copiesItOnce() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        polygon.triangulate();
        final var extra = new InhomogeneousPoint3D(50.0, 50.0, 50.0);
        final var source = polygon.getTriangles().get(0);
        source.setVertex1(extra);
        polygon.getTriangles().get(1).setVertex2(extra);

        final var copy = polygon.copy();

        final var copyExtra = copy.getTriangles().get(0).getVertex1();
        assertEquals(extra, copyExtra);
        assertNotSame(extra, copyExtra);
        assertSame(copyExtra, copy.getTriangles().get(1).getVertex2());
        assertFalse(containsInstance(copy.getVertices(), copyExtra));
    }

    @Test
    void copyFrom_whenTriangulatorMethodSet_keepsTriangulatorMethod() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        polygon.setTriangulatorMethod(TriangulatorMethod.DELAUNAY_TRIANGULATOR);
        final var destination = new Polygon3D(createVertices());
        destination.triangulate();

        destination.copyFrom(polygon);

        assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, destination.getTriangulatorMethod());
        assertFalse(destination.isTriangulated());
    }

    @Test
    void copyFrom_whenSubclass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() throws Exception {
        final var source = new Polygon3D(createVertices()) {
        };
        final var destination = new Polygon3D(createVertices());
        final var vertices = destination.getVertices();
        final var first = vertices.get(0);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(source));

        assertSame(vertices, destination.getVertices());
        assertSame(first, destination.getVertices().get(0));
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() throws Exception {
        final var polygon = new Polygon3D(createVertices());

        assertThrows(NullPointerException.class, () -> polygon.copyFrom(null));
    }

    @Test
    void copyFrom_whenItselfAndTriangulated_hasNoEffect() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        final var expectedVertices = new ArrayList<>(polygon.getVertices());
        final var triangles = polygon.getTriangles();
        final var expectedSize = triangles.size();

        polygon.copyFrom(polygon);

        assertEquals(expectedVertices, polygon.getVertices());
        assertTrue(polygon.isTriangulated());
        assertEquals(expectedSize, polygon.getTriangles().size());
        for (final var triangle : polygon.getTriangles()) {
            for (var j = 0; j < 3; j++) {
                assertTrue(containsInstance(polygon.getVertices(), vertexOf(triangle, j)));
            }
        }
    }

    @Test
    void copyTo_whenTriangulated_copiesIntoResult() throws Exception {
        final var polygon = new Polygon3D(createVertices());
        polygon.triangulate();
        final var result = new Polygon3D(createVertices());
        final var previousVertices = result.getVertices();
        final var previousFirst = previousVertices.get(0);
        final var previousFirstCopy = previousFirst.copy();

        polygon.copyTo(result);

        assertTrue(result.isTriangulated());
        assertEquals(polygon.getVertices(), result.getVertices());
        assertNotSame(previousVertices, result.getVertices());
        assertEquals(previousFirstCopy, previousFirst);
        assertEquals(polygon.getTriangles().size(), result.getTriangles().size());
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() throws Exception {
        final var polygon = new Polygon3D(createVertices());

        assertThrows(NullPointerException.class, () -> polygon.copyTo(null));
    }

    private static List<Point3D> createVertices() {
        return new ArrayList<>(buildPolygonVertices(8, 5.0, 0.3));
    }

    private static Point3D vertexOf(final Triangle3D triangle, final int index) {
        return switch (index) {
            case 0 -> triangle.getVertex1();
            case 1 -> triangle.getVertex2();
            default -> triangle.getVertex3();
        };
    }

    private static boolean containsInstance(final List<Point3D> points, final Point3D point) {
        for (final var candidate : points) {
            if (candidate == point) {
                return true;
            }
        }
        return false;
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

    private static List<Point3D> toPlane(final double... coordinates) {
        // arbitrary plane: origin + x * u + y * v, with u and v orthonormal
        final var u = new double[]{2.0 / 3.0, 2.0 / 3.0, 1.0 / 3.0};
        final var v = new double[]{-2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0};
        final var result = new ArrayList<Point3D>(coordinates.length / 2);
        for (var i = 0; i < coordinates.length; i += 2) {
            final var x = coordinates[i];
            final var y = coordinates[i + 1];
            result.add(new InhomogeneousPoint3D(
                    5.0 + x * u[0] + y * v[0], -3.0 + x * u[1] + y * v[1], 7.0 + x * u[2] + y * v[2]));
        }
        return result;
    }

    private static double[] absArray(final double[] array) {
        final var out = new double[array.length];
        for (var i = 0; i < array.length; i++) {
            out[i] = Math.abs(array[i]);
        }
        return out;
    }

    private static List<Point3D> randomTriangle(final Random random) {
        final var vertices = new ArrayList<Point3D>();
        for (var k = 0; k < 3; k++) {
            vertices.add(new InhomogeneousPoint3D(
                    random.nextDouble() * 20.0 - 10.0, random.nextDouble() * 20.0 - 10.0,
                    random.nextDouble() * 20.0 - 10.0));
        }
        return vertices;
    }

    private static double boundaryDistance(final Point3D point, final List<Point3D> vertices) {
        var result = Double.MAX_VALUE;
        for (var i = 0; i < vertices.size(); i++) {
            result = Math.min(result, segmentDistance(point, vertices.get(i), vertices.get((i + 1) % vertices.size())));
        }
        return result;
    }

    // ternary search of the closest point of a segment, so that it is independent of the tested code
    private static double segmentDistance(final Point3D point, final Point3D start, final Point3D end) {
        var low = 0.0;
        var high = 1.0;
        for (var i = 0; i < 200; i++) {
            final var t1 = low + (high - low) / 3.0;
            final var t2 = high - (high - low) / 3.0;
            if (distanceAt(point, start, end, t1) < distanceAt(point, start, end, t2)) {
                high = t2;
            } else {
                low = t1;
            }
        }
        return distanceAt(point, start, end, 0.5 * (low + high));
    }

    private static double distanceAt(final Point3D point, final Point3D start, final Point3D end, final double t) {
        final var dx = start.getInhomX() + t * (end.getInhomX() - start.getInhomX()) - point.getInhomX();
        final var dy = start.getInhomY() + t * (end.getInhomY() - start.getInhomY()) - point.getInhomY();
        final var dz = start.getInhomZ() + t * (end.getInhomZ() - start.getInhomZ()) - point.getInhomZ();
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }
}
