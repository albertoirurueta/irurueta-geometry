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
import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

class Polygon2DTest {

    private static final long DISTANCE_SEED = 20261217L;
    private static final double DISTANCE_ERROR = 1e-7;

    private static final int MIN_SIDES = 6;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final int TIMES = 100;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(1e-9, Polygon2D.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, Polygon2D.MIN_THRESHOLD, 0.0);
        assertEquals(3, Polygon2D.MIN_VERTICES);
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, Polygon2D.DEFAULT_TRIANGULATOR_METHOD);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        // build polygon
        var polygon = new Polygon2D(vertices);

        // check correctness
        assertFalse(polygon.isTriangulated());
        assertEquals(polygon.getVertices(), vertices);
        assertEquals(Polygon2D.DEFAULT_TRIANGULATOR_METHOD, polygon.getTriangulatorMethod());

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
        assertThrows(NotEnoughVerticesException.class, () -> new Polygon2D(vertices));
    }

    @Test
    void setTriangulatorMethod_whenValid_getTriangulatorMethodReturnsSameValue() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        // build polygon
        final var polygon = new Polygon2D(vertices);

        // check correctness
        assertEquals(Polygon2D.DEFAULT_TRIANGULATOR_METHOD, polygon.getTriangulatorMethod());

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

        final var vertices = buildPolygonVertices(sides, radius);
        final var reference = new Polygon2D(vertices);
        reference.setTriangulatorMethod(TriangulatorMethod.VAN_GOGH_TRIANGULATOR);
        final var referenceTriangles = reference.getTriangles();
        final var referenceArea = reference.getArea();
        final var inside = reference.getTriangles().get(0).getCenter();

        for (final var method : new TriangulatorMethod[]{TriangulatorMethod.DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.AUTOMATIC_TRIANGULATOR}) {
            final var polygon = new Polygon2D(vertices);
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

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        // build polygon vertices
        final var polygon = new Polygon2D(vertices);
        assertEquals(vertices, polygon.getVertices());

        // build new vertices
        sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        final var vertices2 = buildPolygonVertices(sides, radius);

        polygon.setVertices(vertices2);
        assertEquals(vertices2, polygon.getVertices());
    }

    @Test
    void setVertices_whenLinkedList_getVerticesReturnsSameList() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = new LinkedList<>(buildPolygonVertices(sides, radius));

        // build polygon vertices
        final var polygon = new Polygon2D(vertices);
        assertEquals(polygon.getVertices(), vertices);

        // build new vertices
        sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        final var vertices2 = new LinkedList<>(buildPolygonVertices(sides, radius));

        polygon.setVertices(vertices2);
        assertEquals(vertices2, polygon.getVertices());
    }

    @Test
    void triangulate_whenValidPolygon_isTriangulatedAndAreaAreConsistent() throws NotEnoughVerticesException, TriangulatorException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        final var polygon = new Polygon2D(vertices);

        // polygon is regular, hence its area will be:
        final var area = 0.5 * sides * radius * radius * Math.sin(2.0 * Math.PI / (double) sides);

        assertFalse(polygon.isTriangulated());
        final var triangles = polygon.getTriangles();
        assertTrue(polygon.isTriangulated());

        var signedAreaTriangles = 0.0;
        for (final var triangle : triangles) {
            signedAreaTriangles += triangle.getSignedArea();
        }
        final var areaTriangles = Math.abs(signedAreaTriangles);

        assertEquals(area, polygon.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaTriangles, polygon.getArea(), ABSOLUTE_ERROR);
        assertEquals(signedAreaTriangles, polygon.getSignedArea(), ABSOLUTE_ERROR);

        // triangulate again
        polygon.triangulate();

        assertTrue(polygon.isTriangulated());
    }

    @Test
    void getArea_whenValidPolygon_signedAreaAndOrientationAreConsistent() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        final var polygon = new Polygon2D(vertices);

        // polygon is regular, hence its area will be:
        var area = 0.5 * sides * radius * radius * Math.sin(2.0 * Math.PI / (double) sides);
        // because vertices are defined counterclockwise, signed area will be
        // positive
        assertEquals(area, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(area, polygon.getArea(), ABSOLUTE_ERROR);
        assertFalse(polygon.areVerticesClockwise());
        assertFalse(polygon.areVerticesClockwise(0.0));

        // if we reverse the order of vertices
        Collections.reverse(vertices);

        polygon.setVertices(vertices);
        // now vertices are defined clockwise, and signed area will be negative
        assertEquals(-area, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(area, polygon.getArea(), ABSOLUTE_ERROR);
        assertTrue(polygon.areVerticesClockwise());
        assertTrue(polygon.areVerticesClockwise(0.0));

        // Test for a triangle
        sides = 3;
        final var vertices2 = buildPolygonVertices(sides, radius);
        final var triangle = new Triangle2D(vertices2.get(0), vertices2.get(1), vertices2.get(2));
        polygon.setVertices(vertices2);
        area = 0.5 * sides * radius * radius * Math.sin(2.0 * Math.PI / (double) sides);

        // check correctness
        assertEquals(area, triangle.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(area, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertFalse(polygon.areVerticesClockwise());
        assertFalse(polygon.areVerticesClockwise(0.0));

        // and if we revere order of vertices...
        Collections.reverse(vertices2);
        polygon.setVertices(vertices2);
        assertEquals(-area, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertTrue(polygon.areVerticesClockwise());
        assertTrue(polygon.areVerticesClockwise(0.0));
    }

    @Test
    void getSignedArea_whenAsymmetricPolygons_returnsShoelaceArea() throws NotEnoughVerticesException {
        // right triangle with area 2 (previously reported as 4)
        final var triangle = new Polygon2D(points(0, 0, 2, 0, 0, 2));
        assertEquals(2.0, triangle.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(2.0, triangle.getArea(), ABSOLUTE_ERROR);

        // quadrilateral with area 4 (previously reported as 5)
        final var quadrilateral = new Polygon2D(points(1, 0, 3, 1, 0, 2, -1, 1));
        assertEquals(4.0, quadrilateral.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(4.0, quadrilateral.getArea(), ABSOLUTE_ERROR);

        // concave L-shaped polygon with area 3
        final var concave = new Polygon2D(points(0, 0, 2, 0, 2, 1, 1, 1, 1, 2, 0, 2));
        assertEquals(3.0, concave.getSignedArea(), ABSOLUTE_ERROR);

        // same triangle far away from the origin and stored in a linked list
        final var far = new Polygon2D(new LinkedList<>(points(1e6, 1e6, 1e6 + 2, 1e6, 1e6, 1e6 + 2)));
        assertEquals(2.0, far.getSignedArea(), ABSOLUTE_ERROR);
    }

    @Test
    void getSignedArea_whenRandomStarShapedPolygons_matchesSumOfFanTriangles() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var sides = randomizer.nextInt(3, MAX_SIDES);
            final var centerX = randomizer.nextDouble(-MAX_RADIUS, MAX_RADIUS);
            final var centerY = randomizer.nextDouble(-MAX_RADIUS, MAX_RADIUS);
            final var center = new InhomogeneousPoint2D(centerX, centerY);

            // increasing angles and random radii give a polygon that is star-shaped from its center
            final var angles = new double[sides];
            for (var i = 0; i < sides; i++) {
                angles[i] = randomizer.nextDouble(0.0, 2.0 * Math.PI);
            }
            Arrays.sort(angles);
            final var vertices = new ArrayList<Point2D>(sides);
            for (final var angle : angles) {
                final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
                vertices.add(new InhomogeneousPoint2D(centerX + radius * Math.cos(angle),
                        centerY + radius * Math.sin(angle)));
            }

            var expected = 0.0;
            for (var i = 0; i < sides; i++) {
                expected += Triangle2D.signedArea(center, vertices.get(i), vertices.get((i + 1) % sides));
            }

            final var polygon = new Polygon2D(vertices);
            assertEquals(expected, polygon.getSignedArea(), ABSOLUTE_ERROR);

            Collections.reverse(vertices);
            polygon.setVertices(vertices);
            assertEquals(-expected, polygon.getSignedArea(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void areVerticesClockwise_whenAsymmetricPolygon_returnsExpectedOrientation() throws NotEnoughVerticesException {
        // sum of x_i * (y_(i+1) - y_i) is -10 for this counterclockwise triangle (area 0.5), so the previous
        // implementation reported it as clockwise
        final var vertices = points(0, 0, 10, 1, 10, 1.1);
        final var polygon = new Polygon2D(vertices);
        assertEquals(0.5, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertFalse(polygon.areVerticesClockwise());

        Collections.reverse(vertices);
        polygon.setVertices(vertices);
        assertTrue(polygon.areVerticesClockwise());
    }

    @Test
    void getPerimeter_whenValid_returnsExpectedPerimeter() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        final var polygon = new Polygon2D(vertices);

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
        final var vertices2 = buildPolygonVertices(sides, radius);
        final var triangle = new Triangle2D(vertices2.get(0), vertices2.get(1), vertices2.get(2));
        polygon.setVertices(vertices2);
        assertEquals(triangle.getPerimeter(), polygon.getPerimeter(), ABSOLUTE_ERROR);
    }

    @Test
    void isInside_whenClockwiseQuadOfIssue_returnsExpectedResult() throws NotEnoughVerticesException, TriangulatorException {
        final var vertices = new ArrayList<Point2D>();
        vertices.add(new InhomogeneousPoint2D(0.0, 0.0));
        vertices.add(new InhomogeneousPoint2D(0.0, 4.0));
        vertices.add(new InhomogeneousPoint2D(1.0, 1.0));
        vertices.add(new InhomogeneousPoint2D(4.0, 0.0));
        final var polygon = new Polygon2D(vertices);

        assertFalse(polygon.isInside(new InhomogeneousPoint2D(2.0, 2.0)));
        assertTrue(polygon.isInside(new InhomogeneousPoint2D(0.5, 0.5)));
    }

    @Test
    void isInside_whenPointsInsideAndOutside_returnsExpectedResult() throws NotEnoughVerticesException, TriangulatorException {

        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        final var polygon = new Polygon2D(vertices);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        // create point inside of vertex
        final var inside = new InhomogeneousPoint2D(
                radius / 2.0 * Math.cos(theta),
                radius / 2.0 * Math.sin(theta));

        // create point outside of vertex
        final var outside = new InhomogeneousPoint2D(
                2.0 * radius * Math.cos(theta),
                2.0 * radius * Math.sin(theta));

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

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        var inhomX = 0.0;
        var inhomY = 0.0;
        for (final var vertex : vertices) {
            inhomX += vertex.getInhomX() / (double) sides;
            inhomY += vertex.getInhomY() / (double) sides;
        }

        final var center = new InhomogeneousPoint2D(inhomX, inhomY);

        final var polygon = new Polygon2D(vertices);

        assertTrue(center.equals(polygon.getCenter(), ABSOLUTE_ERROR));
        final var center2 = Point2D.create();
        polygon.center(center2);
        assertTrue(center.equals(center2, ABSOLUTE_ERROR));
    }

    @Test
    void isLocus_whenPointsAroundPolygon_shortestDistanceAndClosestPointAreConsistent() throws NotEnoughVerticesException, TriangulatorException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
            final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
            // isLocus compares the sum of distances to both vertices of a side with the length of the side (at most
            // equal to radius, since there are at least 6 sides). A point at distance dist from the side exceeds that
            // length by at least 2 * dist^2 / radius, hence the minimum distance makes it larger than any threshold
            // used below
            var dist = randomizer.nextDouble(Math.sqrt(ABSOLUTE_ERROR * radius), radius / 2.0);

            final var theta = Math.toRadians(randomizer.nextDouble(0.0, 2.0 * MAX_ANGLE_DEGREES));

            var n = (int) (theta / (2 * Math.PI) * (double) sides);

            final var vertices = buildPolygonVertices(sides, radius);

            final var point1 = vertices.get(n);
            n = (n + 1) % sides;
            final var point2 = vertices.get(n);

            final var line = new Line2D(point1, point2);
            line.normalize();

            final var directorVector = line.getDirectorVector();
            final var norm = Utils.normF(directorVector);
            ArrayUtils.multiplyByScalar(directorVector, 1.0 / norm, directorVector);

            // find point laying on the line between polygon vertices
            final var testPoint = new InhomogeneousPoint2D(radius * Math.cos(theta), radius * Math.sin(theta));
            // point below is locus of polygon
            final var locusPoint = line.getClosestPoint(testPoint);
            // locus point is between point1 and point2
            assertTrue(locusPoint.isBetween(point1, point2));

            // move point a little bit away from locus
            final var notLocusPoint = new InhomogeneousPoint2D(
                    locusPoint.getInhomX() + dist * directorVector[0],
                    locusPoint.getInhomY() + dist * directorVector[1]);
            // ensure that notLocusPoint lies outside of polygon
            final var polygon = new Polygon2D(vertices);

            if (polygon.isInside(notLocusPoint)) {
                // change sign of dist to move point in opposite direction
                dist *= -1.0;
                notLocusPoint.setInhomogeneousCoordinates(
                        locusPoint.getInhomX() + dist * directorVector[0],
                        locusPoint.getInhomY() + dist * directorVector[1]);
            }
            assertFalse(polygon.isInside(notLocusPoint));

            // check that notLocusPoint is at distance dist from line
            assertEquals(Math.abs(dist), Math.abs(line.signedDistance(notLocusPoint)), ABSOLUTE_ERROR);

            assertTrue(polygon.isLocus(locusPoint));
            assertTrue(polygon.isLocus(locusPoint, ABSOLUTE_ERROR));

            // because point is locus, the shortest distance is zero and it is
            // the closest point
            assertEquals(0.0, polygon.getShortestDistance(locusPoint), ABSOLUTE_ERROR);
            assertTrue(polygon.getClosestPoint(locusPoint).equals(locusPoint, ABSOLUTE_ERROR));
            final var closestPoint = Point2D.create();
            polygon.closestPoint(locusPoint, closestPoint);
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));

            assertFalse(polygon.isLocus(notLocusPoint));
            if (polygon.isLocus(notLocusPoint, ABSOLUTE_ERROR)) {
                continue;
            }
            assertFalse(polygon.isLocus(notLocusPoint, ABSOLUTE_ERROR));

            // not locus point is at distance dist from polygon
            assertEquals(polygon.getShortestDistance(notLocusPoint), Math.abs(dist), ABSOLUTE_ERROR);
            // and the closest point to polygon is locusPoint
            assertTrue(polygon.getClosestPoint(notLocusPoint).equals(locusPoint, ABSOLUTE_ERROR));
            polygon.closestPoint(notLocusPoint, closestPoint);
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));
            assertTrue(closestPoint.equals(locusPoint, ABSOLUTE_ERROR));

            // with a large enough threshold, not locus point is considered as
            // locus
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

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws NotEnoughVerticesException, TriangulatorException, IOException,
            ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        final var polygon1 = new Polygon2D(vertices);
        polygon1.triangulate();

        assertSame(vertices, polygon1.getVertices());
        assertFalse(polygon1.getTriangles().isEmpty());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(polygon1);
        final var polygon2 = SerializationHelper.<Polygon2D>deserialize(bytes);

        assertNotSame(polygon1, polygon2);
        assertEquals(polygon1.getVertices(), polygon2.getVertices());
        assertNotSame(polygon1.getVertices(), polygon2.getVertices());
        assertEquals(polygon1.getTriangles().size(), polygon2.getTriangles().size());
    }

    @Test
    void isConvex_whenConvexPolygons_returnsTrueForBothOrientations() throws NotEnoughVerticesException {
        final var triangle = points(0, 0, 4, 0, 0, 3);
        final var square = points(0, 0, 2, 0, 2, 2, 0, 2);
        assertTrue(Polygon2D.isConvex(triangle, Polygon2D.DEFAULT_THRESHOLD));
        assertTrue(Polygon2D.isConvex(square, Polygon2D.DEFAULT_THRESHOLD));
        assertTrue(new Polygon2D(square).isConvex());
        assertTrue(new Polygon2D(square).isConvex(1e-12));

        for (var sides = 3; sides <= MAX_SIDES; sides++) {
            final var ccw = buildPolygonVertices(sides, 2.0);
            assertTrue(Polygon2D.isConvex(ccw, Polygon2D.DEFAULT_THRESHOLD));

            final var cw = new ArrayList<>(ccw);
            Collections.reverse(cw);
            assertTrue(Polygon2D.isConvex(cw, Polygon2D.DEFAULT_THRESHOLD));
            assertTrue(new Polygon2D(cw).isConvex());
        }
    }

    @Test
    void isConvex_whenConcavePolygons_returnsFalse() throws NotEnoughVerticesException {
        final var lShape = points(0, 0, 2, 0, 2, 1, 1, 1, 1, 2, 0, 2);
        final var arrow = points(0, 0, 2, 1, 4, 0, 2, 4);

        assertFalse(Polygon2D.isConvex(lShape, Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(Polygon2D.isConvex(arrow, Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(new Polygon2D(lShape).isConvex());
        assertFalse(new Polygon2D(arrow).isConvex(1e-6));
    }

    @Test
    void isConvex_whenColinearVertices_returnsFalse() {
        final var squareWithMidpoint = points(0, 0, 1, 0, 2, 0, 2, 2, 0, 2);
        final var colinear = points(0, 0, 1, 1, 2, 2, 3, 3);

        assertFalse(Polygon2D.isConvex(squareWithMidpoint, Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(Polygon2D.isConvex(colinear, Polygon2D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenRepeatedVertex_returnsFalse() {
        final var vertices = points(0, 0, 2, 0, 2, 0, 2, 2, 0, 2);

        assertFalse(Polygon2D.isConvex(vertices, Polygon2D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenSelfIntersectingPentagram_returnsFalse() {
        final var vertices = new ArrayList<Point2D>();
        for (var i = 0; i < 5; i++) {
            final var angle = 2.0 * Math.PI * ((i * 2) % 5) / 5.0;
            vertices.add(new InhomogeneousPoint2D(Math.cos(angle), Math.sin(angle)));
        }

        assertFalse(Polygon2D.isConvex(vertices, Polygon2D.DEFAULT_THRESHOLD));
    }

    @Test
    void isConvex_whenNegativeThreshold_throwsIllegalArgumentException() throws NotEnoughVerticesException {
        final var vertices = points(0, 0, 2, 0, 2, 2, 0, 2);
        final var polygon = new Polygon2D(vertices);

        assertThrows(IllegalArgumentException.class, () -> Polygon2D.isConvex(vertices, -1.0));
        assertThrows(IllegalArgumentException.class, () -> polygon.isConvex(-1.0));
    }

    @Test
    void isConvex_whenInvalidVertices_returnsFalse() {
        assertFalse(Polygon2D.isConvex(null, Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(Polygon2D.isConvex(points(0, 0, 1, 0), Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(Polygon2D.isConvex(points(0, 0, 2, 0, Double.NaN, 2), Polygon2D.DEFAULT_THRESHOLD));
        assertFalse(Polygon2D.isConvex(points(0, 0, 2, 0, Double.POSITIVE_INFINITY, 2),
                Polygon2D.DEFAULT_THRESHOLD));

        final var withNull = points(0, 0, 2, 0, 2, 2);
        withNull.add(null);
        assertFalse(Polygon2D.isConvex(withNull, Polygon2D.DEFAULT_THRESHOLD));

        final var atInfinity = points(0, 0, 2, 0, 2, 2);
        atInfinity.add(new HomogeneousPoint2D(1.0, 1.0, 0.0));
        assertFalse(Polygon2D.isConvex(atInfinity, Polygon2D.DEFAULT_THRESHOLD));
    }

    @Test
    void getShortestDistance_whenRandomPoints_returnsDistanceToClosestSide() throws Exception {
        final var random = new Random(DISTANCE_SEED);
        for (var t = 0; t < 1000; t++) {
            final var vertices = new ArrayList<Point2D>();
            for (var i = 0; i < 5; i++) {
                final var radius = 2.0 + 6.0 * random.nextDouble();
                final var x = radius * Math.cos(0.4 * Math.PI * i);
                final var y = radius * Math.sin(0.4 * Math.PI * i);
                vertices.add(new InhomogeneousPoint2D(x, y));
            }
            final var polygon = new Polygon2D(vertices);
            final var point = new InhomogeneousPoint2D(-10.0 + 20.0 * random.nextDouble(),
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
        final var vertices = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(10.0, 0.0),
                new InhomogeneousPoint2D(12.0, 9.0), new InhomogeneousPoint2D(0.0, 9.0));
        final var polygon = new Polygon2D(vertices);
        final var point = new InhomogeneousPoint2D(11.0, -1.0);

        assertEquals(Math.sqrt(2.0), polygon.getShortestDistance(point), DISTANCE_ERROR);
        assertEquals(new InhomogeneousPoint2D(10.0, 0.0), polygon.getClosestPoint(point));
    }

    @Test
    void constructor_whenPolygon_copiesVerticesAndTriangulatorMethod() throws Exception {
        final var polygon = new Polygon2D(createVertices());
        polygon.setTriangulatorMethod(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR);

        final var copy = new Polygon2D(polygon);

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
        assertThrows(NullPointerException.class, () -> new Polygon2D((Polygon2D) null));
    }

    @Test
    void copy_whenNotTriangulated_returnsNotTriangulatedCopy() throws Exception {
        final var polygon = new Polygon2D(createVertices());

        final var copy = polygon.copy();

        assertSame(Polygon2D.class, copy.getClass());
        assertFalse(copy.isTriangulated());
        assertEquals(polygon.getVertices(), copy.getVertices());

        // independence in both directions
        copy.getVertices().get(0).setInhomogeneousCoordinates(99.0, 99.0);
        assertNotEquals(polygon.getVertices().get(0), copy.getVertices().get(0));
        polygon.getVertices().remove(polygon.getVertices().size() - 1);
        assertEquals(polygon.getVertices().size() + 1, copy.getVertices().size());
    }

    @Test
    void copy_whenTriangulated_buildsTrianglesWithCopiedVertices() throws Exception {
        final var polygon = new Polygon2D(createVertices());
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
        final var polygon = new Polygon2D(createVertices());
        polygon.triangulate();
        final var extra = new InhomogeneousPoint2D(50.0, 50.0);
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
        final var polygon = new Polygon2D(createVertices());
        polygon.setTriangulatorMethod(TriangulatorMethod.DELAUNAY_TRIANGULATOR);
        final var destination = new Polygon2D(createVertices());
        destination.triangulate();

        destination.copyFrom(polygon);

        assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, destination.getTriangulatorMethod());
        assertFalse(destination.isTriangulated());
    }

    @Test
    void copyFrom_whenSubclass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() throws Exception {
        final var source = new Polygon2D(createVertices()) {
        };
        final var destination = new Polygon2D(createVertices());
        final var vertices = destination.getVertices();
        final var first = vertices.get(0);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(source));

        assertSame(vertices, destination.getVertices());
        assertSame(first, destination.getVertices().get(0));
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() throws Exception {
        final var polygon = new Polygon2D(createVertices());

        assertThrows(NullPointerException.class, () -> polygon.copyFrom(null));
    }

    @Test
    void copyFrom_whenItselfAndTriangulated_hasNoEffect() throws Exception {
        final var polygon = new Polygon2D(createVertices());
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
        final var polygon = new Polygon2D(createVertices());
        polygon.triangulate();
        final var result = new Polygon2D(createVertices());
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
        final var polygon = new Polygon2D(createVertices());

        assertThrows(NullPointerException.class, () -> polygon.copyTo(null));
    }

    private static List<Point2D> createVertices() {
        return new ArrayList<>(buildPolygonVertices(8, 5.0));
    }

    private static Point2D vertexOf(final Triangle2D triangle, final int index) {
        return switch (index) {
            case 0 -> triangle.getVertex1();
            case 1 -> triangle.getVertex2();
            default -> triangle.getVertex3();
        };
    }

    private static boolean containsInstance(final List<Point2D> points, final Point2D point) {
        for (final var candidate : points) {
            if (candidate == point) {
                return true;
            }
        }
        return false;
    }

    private static List<Point2D> buildPolygonVertices(final int sides, final double radius) {
        final var vertices = new ArrayList<Point2D>(sides);
        for (var i = 0; i < sides; i++) {
            final var angle = (double) i / (double) sides * 2.0 * Math.PI;
            final var vertex = new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle));
            vertices.add(vertex);
        }
        return vertices;
    }

    private static List<Point2D> points(final double... coordinates) {
        final var result = new ArrayList<Point2D>(coordinates.length / 2);
        for (var i = 0; i < coordinates.length; i += 2) {
            result.add(new InhomogeneousPoint2D(coordinates[i], coordinates[i + 1]));
        }
        return result;
    }

    private static double boundaryDistance(final Point2D point, final List<Point2D> vertices) {
        var result = Double.MAX_VALUE;
        for (var i = 0; i < vertices.size(); i++) {
            result = Math.min(result, segmentDistance(point, vertices.get(i), vertices.get((i + 1) % vertices.size())));
        }
        return result;
    }

    // ternary search of the closest point of a segment, so that it is independent of the tested code
    private static double segmentDistance(final Point2D point, final Point2D start, final Point2D end) {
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

    private static double distanceAt(final Point2D point, final Point2D start, final Point2D end, final double t) {
        final var dx = start.getInhomX() + t * (end.getInhomX() - start.getInhomX()) - point.getInhomX();
        final var dy = start.getInhomY() + t * (end.getInhomY() - start.getInhomY()) - point.getInhomY();
        return Math.sqrt(dx * dx + dy * dy);
    }
}
