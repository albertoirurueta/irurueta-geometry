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

import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class Triangle2DTest {

    private static final long DISTANCE_SEED = 20261217L;
    private static final double DISTANCE_ERROR = 1e-7;

    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final double MIN_RANDOM_TRIANGLE_AREA = 1000.0;

    private static final int TIMES = 100;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(1e-9, Triangle2D.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, Triangle2D.MIN_THRESHOLD, 0.0);
        assertEquals(3, Triangle2D.NUM_VERTICES);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        var triangle = new Triangle2D(point1, point2, point3);

        assertEquals(triangle.getVertex1(), point1);
        assertEquals(triangle.getVertex2(), point2);
        assertEquals(triangle.getVertex3(), point3);

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> new Triangle2D(null, point2, point3));
        assertThrows(NullPointerException.class, () -> new Triangle2D(point1, null, point3));
        assertThrows(NullPointerException.class, () -> new Triangle2D(point1, point2, null));
    }

    @Test
    void setVertex1_whenValid_getVertex1ReturnsSameValue() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        assertEquals(point1, triangle.getVertex1());
        assertEquals(point2, triangle.getVertex2());
        assertEquals(point3, triangle.getVertex3());

        // new vertex1
        final var vertex1 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        triangle.setVertex1(vertex1);
        // check correctness
        assertEquals(vertex1, triangle.getVertex1());
        assertEquals(point2, triangle.getVertex2());
        assertEquals(point3, triangle.getVertex3());

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> triangle.setVertex1(null));
    }

    @Test
    void setVertex2_whenValid_getVertex2ReturnsSameValue() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        assertEquals(triangle.getVertex1(), point1);
        assertEquals(triangle.getVertex2(), point2);
        assertEquals(triangle.getVertex3(), point3);

        // new vertex1
        final var vertex2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        triangle.setVertex2(vertex2);
        // check correctness
        assertEquals(point1, triangle.getVertex1());
        assertEquals(vertex2, triangle.getVertex2());
        assertEquals(point3, triangle.getVertex3());

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> triangle.setVertex2(null));
    }

    @Test
    void setVertex3_whenValid_getVertex3ReturnsSameValue() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        assertEquals(point1, triangle.getVertex1());
        assertEquals(point2, triangle.getVertex2());
        assertEquals(point3, triangle.getVertex3());

        // new vertex1
        final var vertex3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        triangle.setVertex3(vertex3);
        // check correctness
        assertEquals(point1, triangle.getVertex1());
        assertEquals(point2, triangle.getVertex2());
        assertEquals(vertex3, triangle.getVertex3());

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> triangle.setVertex3(null));
    }

    @Test
    void setVertices_whenValid_getVerticesReturnSameValues() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        assertEquals(point1, triangle.getVertex1());
        assertEquals(point2, triangle.getVertex2());
        assertEquals(point3, triangle.getVertex3());

        final var point1b = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2b = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3b = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // Set new vertices
        triangle.setVertices(point1b, point2b, point3b);

        // check correctness
        assertEquals(point1b, triangle.getVertex1());
        assertEquals(point2b, triangle.getVertex2());
        assertEquals(point3b, triangle.getVertex3());

        // get vertices as a list
        final var vertices = triangle.getVertices();
        final var vertices2 = new ArrayList<Point2D>();
        triangle.vertices(vertices2);

        assertEquals(Triangle2D.NUM_VERTICES, vertices.size());
        assertEquals(Triangle2D.NUM_VERTICES, vertices2.size());

        assertTrue(vertices.get(0).equals(point1b, ABSOLUTE_ERROR));
        assertTrue(vertices.get(1).equals(point2b, ABSOLUTE_ERROR));
        assertTrue(vertices.get(2).equals(point3b, ABSOLUTE_ERROR));

        assertTrue(vertices2.get(0).equals(point1b, ABSOLUTE_ERROR));
        assertTrue(vertices2.get(1).equals(point2b, ABSOLUTE_ERROR));
        assertTrue(vertices2.get(2).equals(point3b, ABSOLUTE_ERROR));

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> triangle.setVertices(null, point2, point3));
        assertThrows(NullPointerException.class, () -> triangle.setVertices(point1, null, point3));
        assertThrows(NullPointerException.class, () -> triangle.setVertices(point1, point2, null));
    }

    @Test
    void getArea_whenValidTriangle_signedAreaAndColinearityAreConsistent() throws WrongSizeException, DecomposerException {

        final var randomizer = new UniformRandomizer();
        final var base = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var height = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // Test known and simple values
        var point1 = new InhomogeneousPoint2D(0.0, 0.0);
        var point2 = new InhomogeneousPoint2D(base, 0.0);
        var point3 = new InhomogeneousPoint2D(base / 2.0, height);

        var expectedArea = base * height / 2.0;

        final var triangle1 = new Triangle2D(point1, point2, point3);

        assertEquals(Math.abs(Triangle2D.signedArea(triangle1)), expectedArea, ABSOLUTE_ERROR);
        assertEquals(Math.abs(Triangle2D.signedArea(point1, point2, point3)), expectedArea, ABSOLUTE_ERROR);
        assertEquals(Math.abs(triangle1.getSignedArea()), expectedArea, ABSOLUTE_ERROR);

        assertEquals(Triangle2D.area(triangle1), expectedArea, ABSOLUTE_ERROR);
        assertEquals(Triangle2D.area(point1, point2, point3), expectedArea, ABSOLUTE_ERROR);
        assertEquals(triangle1.getArea(), expectedArea, ABSOLUTE_ERROR);

        if (expectedArea > Triangle2D.DEFAULT_THRESHOLD) {
            assertFalse(triangle1.areVerticesColinear());
        } else {
            assertTrue(triangle1.areVerticesColinear());
        }

        // if threshold is large enough, points will always be considered to be
        // co-linear
        assertTrue(triangle1.areVerticesColinear(expectedArea));

        // Test with random values
        point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var m = new Matrix(2, 2);
        // 1st column
        m.setElementAt(0, 0, point2.getInhomX() - point1.getInhomX());
        m.setElementAt(1, 0, point2.getInhomY() - point1.getInhomY());
        // 2nd columns
        m.setElementAt(0, 1, point3.getInhomX() - point1.getInhomX());
        m.setElementAt(1, 1, point3.getInhomY() - point1.getInhomY());

        // expected area
        final var expectedSignedArea = 0.5 * Utils.det(m);
        expectedArea = Math.abs(expectedSignedArea);

        final var triangle2 = new Triangle2D(point1, point2, point3);

        assertEquals(expectedSignedArea, Triangle2D.signedArea(triangle2), ABSOLUTE_ERROR);
        assertEquals(expectedSignedArea, Triangle2D.signedArea(point1, point2, point3), ABSOLUTE_ERROR);
        assertEquals(expectedSignedArea, triangle2.getSignedArea(), ABSOLUTE_ERROR);

        assertEquals(expectedArea, Triangle2D.area(triangle2), ABSOLUTE_ERROR);
        assertEquals(expectedArea, Triangle2D.area(point1, point2, point3), ABSOLUTE_ERROR);
        assertEquals(expectedArea, triangle2.getArea(), ABSOLUTE_ERROR);

        if (expectedArea > Triangle2D.DEFAULT_THRESHOLD) {
            assertFalse(triangle2.areVerticesColinear());
        } else {
            assertTrue(triangle2.areVerticesColinear());
        }

        // if threshold is large enough, points will always be considered to be
        // co-linear
        assertTrue(triangle2.areVerticesColinear(expectedArea + ABSOLUTE_ERROR));

        // If two points are coincident, then area must be zero or close to zero
        final var triangle3 = new Triangle2D(point1, point1, point2);
        assertEquals(0.0, Triangle2D.signedArea(triangle3), ABSOLUTE_ERROR);
        assertEquals(0.0, Triangle2D.signedArea(point1, point1, point2), ABSOLUTE_ERROR);
        assertEquals(0.0, triangle3.getSignedArea(), ABSOLUTE_ERROR);

        assertEquals(0.0, Triangle2D.area(triangle3), ABSOLUTE_ERROR);
        assertEquals(0.0, Triangle2D.area(point1, point1, point2), ABSOLUTE_ERROR);
        assertEquals(0.0, triangle3.getArea(), ABSOLUTE_ERROR);

        // because area is zero, then points are co-linear
        assertTrue(triangle3.areVerticesColinear());
        assertTrue(triangle3.areVerticesColinear(ABSOLUTE_ERROR));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> triangle3.areVerticesColinear(-ABSOLUTE_ERROR));
    }

    @Test
    void isInside_whenPointsAroundTriangle_shortestDistanceAndLocusAreConsistent() {
        for (var t = 0; t < TIMES; t++) {
            // Test for known values
            final var randomizer = new UniformRandomizer();
            double base;
            double height;
            double area;
            do {
                // we iterate until we ensure that triangle is not too small
                base = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                height = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                area = 0.5 * Math.abs(base * height);
            } while (area < 1.0);
            final var dist = randomizer.nextDouble(Triangle2D.DEFAULT_THRESHOLD, MAX_RANDOM_VALUE);

            // Test known and simple values
            final var point1 = new InhomogeneousPoint2D(0.0, 0.0);
            final var point2 = new InhomogeneousPoint2D(base, 0.0);
            final var point3 = new InhomogeneousPoint2D(base / 2.0, height);

            final var triangle = new Triangle2D(point1, point2, point3);
            var center = triangle.getCenter();

            // vertices and center lie inside the triangle
            assertTrue(triangle.isInside(point1));
            assertTrue(triangle.isInside(point2));
            assertTrue(triangle.isInside(point3));
            assertTrue(triangle.isInside(center));

            // test shortest distance
            assertEquals(0.0, triangle.getShortestDistance(point1), 0.0);
            assertEquals(0.0, triangle.getShortestDistance(point2), 0.0);
            assertEquals(0.0, triangle.getShortestDistance(point3), 0.0);
            var line1 = new Line2D(point1, point2);
            var line2 = new Line2D(point1, point3);
            var line3 = new Line2D(point2, point3);
            var dist1 = Math.abs(line1.signedDistance(center));
            var dist2 = Math.abs(line2.signedDistance(center));
            var dist3 = Math.abs(line3.signedDistance(center));
            var centerDist = Math.min(dist1, Math.min(dist2, dist3));
            assertEquals(triangle.getShortestDistance(center), centerDist, ABSOLUTE_ERROR);

            // test is locus (vertices will be locus, but not center)
            assertTrue(triangle.isLocus(point1));
            assertTrue(triangle.isLocus(point2));
            assertTrue(triangle.isLocus(point3));
            assertFalse(triangle.isLocus(center));

            assertTrue(Triangle2D.isInside(triangle, point1));
            assertTrue(Triangle2D.isInside(triangle, point2));
            assertTrue(Triangle2D.isInside(triangle, point3));
            assertTrue(Triangle2D.isInside(triangle, center));

            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point1), 0.0);
            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point2), 0.0);
            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point3), 0.0);
            assertEquals(centerDist, Triangle2D.shortestDistance(triangle, center), ABSOLUTE_ERROR);

            assertTrue(Triangle2D.isInside(point1, point2, point3, point1));
            assertTrue(Triangle2D.isInside(point1, point2, point3, point2));
            assertTrue(Triangle2D.isInside(point1, point2, point3, point3));
            assertTrue(Triangle2D.isInside(point1, point2, point3, center));

            assertEquals(0.0, Triangle2D.shortestDistance(point1, point2, point3, point1), 0.0);
            assertEquals(0.0, Triangle2D.shortestDistance(point1, point2, point3, point2), 0.0);
            assertEquals(0.0, Triangle2D.shortestDistance(point1, point2, point3, point3), 0.0);
            assertEquals(centerDist, Triangle2D.shortestDistance(point1, point2, point3, center), ABSOLUTE_ERROR);

            // the same is true for a small threshold
            assertTrue(triangle.isInside(point1, 0.0));
            assertTrue(triangle.isInside(point2, 0.0));
            assertTrue(triangle.isInside(point3, 0.0));

            // check is locus with a small threshold
            assertTrue(triangle.isLocus(point1, 0.0));
            assertTrue(triangle.isLocus(point1, 0.0));
            assertTrue(triangle.isLocus(point1, 0.0));
            assertFalse(triangle.isLocus(center, 0.0));

            assertTrue(Triangle2D.isInside(triangle, point1, 0.0));
            assertTrue(Triangle2D.isInside(triangle, point2, 0.0));
            assertTrue(Triangle2D.isInside(triangle, point3, 0.0));

            assertTrue(Triangle2D.isInside(point1, point2, point3, point1, 0.0));
            assertTrue(Triangle2D.isInside(point1, point2, point3, point2, 0.0));
            assertTrue(Triangle2D.isInside(point1, point2, point3, point3, 0.0));

            // Force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> triangle.isInside(point1, -ABSOLUTE_ERROR));
            assertThrows(IllegalArgumentException.class, () -> Triangle2D.isInside(triangle, point1, -ABSOLUTE_ERROR));
            assertThrows(IllegalArgumentException.class, () -> Triangle2D.isInside(point1, point2, point3, point1,
                    -ABSOLUTE_ERROR));
            assertThrows(IllegalArgumentException.class, () -> triangle.isLocus(point3, -ABSOLUTE_ERROR));

            // Check point outside
            final var outside = new InhomogeneousPoint2D(-dist, 0.0);

            assertFalse(triangle.isInside(outside));

            // point outside is not locus
            assertFalse(triangle.isLocus(outside));

            assertFalse(Triangle2D.isInside(triangle, outside));

            assertFalse(Triangle2D.isInside(point1, point2, point3, outside));

            // the same is true for a small threshold, but point is considered to
            // be inside when setting large threshold
            assertFalse(triangle.isInside(outside, 0.0));
            assertTrue(triangle.isInside(outside, 3.0 * MAX_RANDOM_VALUE * MAX_RANDOM_VALUE));

            assertEquals(triangle.getShortestDistance(outside), dist, ABSOLUTE_ERROR);

            assertFalse(Triangle2D.isInside(triangle, outside, 0.0));
            assertTrue(Triangle2D.isInside(triangle, outside, 3.0 * MAX_RANDOM_VALUE * MAX_RANDOM_VALUE));

            // check locus with a small and large threshold
            assertFalse(triangle.isLocus(outside, 0.0));
            assertTrue(triangle.isLocus(outside, 3.0 * MAX_RANDOM_VALUE * MAX_RANDOM_VALUE));

            assertEquals(Triangle2D.shortestDistance(triangle, outside), dist, ABSOLUTE_ERROR);

            assertFalse(Triangle2D.isInside(point1, point2, point3, outside, 0.0));
            assertTrue(Triangle2D.isInside(point1, point2, point3, outside,
                    3.0 * MAX_RANDOM_VALUE * MAX_RANDOM_VALUE));

            assertEquals(dist, Triangle2D.shortestDistance(point1, point2, point3, outside), ABSOLUTE_ERROR);

            // Testing for a random triangle we can see that vertices and center
            // lie inside the triangle
            InhomogeneousPoint2D point4;
            InhomogeneousPoint2D point5;
            InhomogeneousPoint2D point6;
            do {
                // we iterate until we ensure that triangle is not too small or flat, because the center of a very flat
                // triangle is considered locus of its sides, and rounding errors of its distances are larger
                point4 = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                point5 = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                point6 = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            } while (Triangle2D.area(point4, point5, point6) < MIN_RANDOM_TRIANGLE_AREA);

            triangle.setVertices(point4, point5, point6);
            center = triangle.getCenter();

            // vertices and center lie inside the triangle
            assertTrue(triangle.isInside(point4));
            assertTrue(triangle.isInside(point5));
            assertTrue(triangle.isInside(point6));
            assertTrue(triangle.isInside(center));

            //vertices are locus, but not center
            assertTrue(triangle.isLocus(point4, ABSOLUTE_ERROR));
            assertTrue(triangle.isLocus(point5, ABSOLUTE_ERROR));
            assertTrue(triangle.isLocus(point6, ABSOLUTE_ERROR));
            assertFalse(triangle.isLocus(center, ABSOLUTE_ERROR));

            assertEquals(0.0, triangle.getShortestDistance(point4), ABSOLUTE_ERROR);
            assertEquals(0.0, triangle.getShortestDistance(point5), ABSOLUTE_ERROR);
            assertEquals(0.0, triangle.getShortestDistance(point6), ABSOLUTE_ERROR);
            line1 = new Line2D(point4, point5);
            line2 = new Line2D(point4, point6);
            line3 = new Line2D(point5, point6);
            dist1 = Math.abs(line1.signedDistance(center));
            dist2 = Math.abs(line2.signedDistance(center));
            dist3 = Math.abs(line3.signedDistance(center));
            centerDist = Math.min(dist1, Math.min(dist2, dist3));
            assertEquals(centerDist, triangle.getShortestDistance(center), ABSOLUTE_ERROR);

            assertTrue(Triangle2D.isInside(triangle, point4));
            assertTrue(Triangle2D.isInside(triangle, point5));
            assertTrue(Triangle2D.isInside(triangle, point6));
            assertTrue(Triangle2D.isInside(triangle, center));

            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point4), ABSOLUTE_ERROR);
            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point5), ABSOLUTE_ERROR);
            assertEquals(0.0, Triangle2D.shortestDistance(triangle, point6), ABSOLUTE_ERROR);
            assertEquals(Triangle2D.shortestDistance(triangle, center), centerDist, ABSOLUTE_ERROR);

            assertTrue(Triangle2D.isInside(point4, point5, point6, point4));
            assertTrue(Triangle2D.isInside(point4, point5, point6, point5));
            assertTrue(Triangle2D.isInside(point4, point5, point6, point6));
            assertTrue(Triangle2D.isInside(point4, point5, point6, center));

            assertEquals(0.0, Triangle2D.shortestDistance(point4, point5, point6, point4), ABSOLUTE_ERROR);
            assertEquals(0.0, Triangle2D.shortestDistance(point4, point5, point6, point5), ABSOLUTE_ERROR);
            assertEquals(0.0, Triangle2D.shortestDistance(point4, point5, point6, point6), ABSOLUTE_ERROR);
            assertEquals(centerDist, Triangle2D.shortestDistance(point4, point5, point6, center), ABSOLUTE_ERROR);

            // the same is true for a small threshold
            assertTrue(triangle.isInside(point4, ABSOLUTE_ERROR));
            assertTrue(triangle.isInside(point5, ABSOLUTE_ERROR));
            assertTrue(triangle.isInside(point6, ABSOLUTE_ERROR));
            assertTrue(triangle.isInside(center, ABSOLUTE_ERROR));

            assertTrue(Triangle2D.isInside(triangle, point4, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(triangle, point5, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(triangle, point6, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(triangle, center, ABSOLUTE_ERROR));

            assertTrue(Triangle2D.isInside(point4, point5, point6, point4, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(point4, point5, point6, point5, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(point4, point5, point6, point6, ABSOLUTE_ERROR));
            assertTrue(Triangle2D.isInside(point4, point5, point6, center, ABSOLUTE_ERROR));
        }
    }

    @Test
    void getCenter_whenValid_returnsExpectedCenter() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        final var expectedCenter = new InhomogeneousPoint2D(
                (point1.getInhomX() + point2.getInhomX() + point3.getInhomX()) / 3.0,
                (point1.getInhomY() + point2.getInhomY() + point3.getInhomY()) / 3.0);

        assertTrue(triangle.getCenter().equals(expectedCenter, ABSOLUTE_ERROR));

        final var center = Point2D.create();
        triangle.center(center);
        assertTrue(center.equals(expectedCenter, ABSOLUTE_ERROR));

        assertTrue(expectedCenter.equals(Triangle2D.center(point1, point2, point3), ABSOLUTE_ERROR));
        assertTrue(expectedCenter.equals(Triangle2D.center(triangle), ABSOLUTE_ERROR));

        Triangle2D.center(point1, point2, point3, center);
        assertTrue(center.equals(expectedCenter, ABSOLUTE_ERROR));

        Triangle2D.center(triangle, center);
        assertTrue(center.equals(expectedCenter, ABSOLUTE_ERROR));
    }

    @Test
    void getPerimeter_whenValid_returnsExpectedPerimeter() {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle = new Triangle2D(point1, point2, point3);

        final var perimeter = point1.distanceTo(point2) + point1.distanceTo(point3) + point3.distanceTo(point2);

        assertEquals(perimeter, triangle.getPerimeter(), ABSOLUTE_ERROR);
        assertEquals(perimeter, Triangle2D.perimeter(triangle), ABSOLUTE_ERROR);
        assertEquals(perimeter, Triangle2D.perimeter(point1, point2, point3), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenPointsAroundTriangle_returnsClosestPoint() {
        // Test for known values
        final var randomizer = new UniformRandomizer();
        final var base = Math.abs(randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE));
        final var height = Math.abs(randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE));

        // Test known and simple values
        final var point1 = new InhomogeneousPoint2D(0.0, 0.0);
        final var point2 = new InhomogeneousPoint2D(base, 0.0);
        // (triangle is not isosceles, so that its center has a single closest point)
        final var point3 = new InhomogeneousPoint2D(base / 3.0, height);

        final var triangle = new Triangle2D(point1, point2, point3);

        // try for point1
        final var testPoint = Point2D.create();
        testPoint.setInhomogeneousCoordinates(-base, 0.0);
        assertTrue(triangle.getClosestPoint(testPoint).equals(point1, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(testPoint, ABSOLUTE_ERROR).equals(point1, ABSOLUTE_ERROR));

        final var closestPoint = Point2D.create();
        triangle.closestPoint(testPoint, closestPoint);
        assertTrue(closestPoint.equals(point1, ABSOLUTE_ERROR));
        triangle.closestPoint(testPoint, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point1, ABSOLUTE_ERROR));

        // try for point2
        testPoint.setInhomogeneousCoordinates(2.0 * base, 0.0);
        assertTrue(triangle.getClosestPoint(testPoint).equals(point2, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(testPoint, ABSOLUTE_ERROR).equals(point2, ABSOLUTE_ERROR));

        triangle.closestPoint(testPoint, closestPoint);
        assertTrue(closestPoint.equals(point2, ABSOLUTE_ERROR));
        triangle.closestPoint(testPoint, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point2, ABSOLUTE_ERROR));

        // try for point3
        testPoint.setInhomogeneousCoordinates(base / 3.0, 2.0 * height);
        assertTrue(triangle.getClosestPoint(testPoint).equals(point3, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(testPoint, ABSOLUTE_ERROR).equals(point3, ABSOLUTE_ERROR));

        triangle.closestPoint(testPoint, closestPoint);
        assertTrue(closestPoint.equals(point3, ABSOLUTE_ERROR));
        triangle.closestPoint(testPoint, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point3, ABSOLUTE_ERROR));

        // try for a point close to line1
        testPoint.setInhomogeneousCoordinates(base / 2.0, -height);
        final var basePoint = new InhomogeneousPoint2D(base / 2.0, 0.0);
        assertTrue(triangle.getClosestPoint(testPoint).equals(basePoint, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(testPoint, ABSOLUTE_ERROR).equals(basePoint, ABSOLUTE_ERROR));

        triangle.closestPoint(testPoint, closestPoint);
        assertTrue(closestPoint.equals(basePoint, ABSOLUTE_ERROR));
        triangle.closestPoint(testPoint, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(basePoint, ABSOLUTE_ERROR));

        // try with test point on vertices

        // vertex1
        assertTrue(triangle.getClosestPoint(point1).equals(point1, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(point1, ABSOLUTE_ERROR).equals(point1, ABSOLUTE_ERROR));
        triangle.closestPoint(point1, closestPoint);
        assertTrue(closestPoint.equals(point1, ABSOLUTE_ERROR));
        triangle.closestPoint(point1, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point1, ABSOLUTE_ERROR));

        // vertex2
        assertTrue(triangle.getClosestPoint(point2).equals(point2, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(point2, ABSOLUTE_ERROR).equals(point2, ABSOLUTE_ERROR));
        triangle.closestPoint(point2, closestPoint);
        assertTrue(closestPoint.equals(point2, ABSOLUTE_ERROR));
        triangle.closestPoint(point2, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point2, ABSOLUTE_ERROR));

        // vertex3
        assertTrue(triangle.getClosestPoint(point3).equals(point3, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(point3, ABSOLUTE_ERROR).equals(point3, ABSOLUTE_ERROR));
        triangle.closestPoint(point3, closestPoint);
        assertTrue(closestPoint.equals(point3, ABSOLUTE_ERROR));
        triangle.closestPoint(point3, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point3, ABSOLUTE_ERROR));

        // and now try for center
        final var center = triangle.getCenter();
        center.normalize();

        final var line1 = new Line2D(point1, point2);
        final var line2 = new Line2D(point1, point3);
        final var line3 = new Line2D(point2, point3);

        line1.normalize();
        line2.normalize();
        line3.normalize();

        final var pointLine1 = line1.getClosestPoint(center);
        final var pointLine2 = line2.getClosestPoint(center);
        final var pointLine3 = line3.getClosestPoint(center);

        pointLine1.normalize();
        pointLine2.normalize();
        pointLine3.normalize();

        // pick the closest point among the three above to center
        final var dist1 = pointLine1.distanceTo(center);
        final var dist2 = pointLine2.distanceTo(center);
        final var dist3 = pointLine3.distanceTo(center);

        final var linePoint = Point2D.create();

        if (dist1 < dist2 && dist1 < dist3) {
            // pick pointLine1
            linePoint.setCoordinates(pointLine1);
        } else if (dist2 < dist1 && dist2 < dist3) {
            // pick pointLine2
            linePoint.setCoordinates(pointLine2);
        } else {
            // pick pointLine3
            linePoint.setCoordinates(pointLine3);
        }

        // check correctness
        assertTrue(triangle.getClosestPoint(center).equals(linePoint, ABSOLUTE_ERROR));
        assertTrue(triangle.getClosestPoint(center, ABSOLUTE_ERROR).equals(linePoint, ABSOLUTE_ERROR));
        triangle.closestPoint(center, closestPoint);
        assertTrue(closestPoint.equals(linePoint, ABSOLUTE_ERROR));
        triangle.closestPoint(center, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(linePoint, ABSOLUTE_ERROR));
    }

    @Test
    void areVerticesClockwise_whenClockwiseAndNot_returnsExpectedResult() {

        final var randomizer = new UniformRandomizer();
        final var base = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var height = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // Test known and simple values
        var point1 = new InhomogeneousPoint2D(0.0, 0.0);
        var point2 = new InhomogeneousPoint2D(base, 0.0);
        var point3 = new InhomogeneousPoint2D(base / 2.0, height);

        var triangle1 = new Triangle2D(point1, point2, point3);
        var triangle2 = new Triangle2D(point3, point2, point1);
        // we know that triangle1 is counterclockwise and triangle2 is clockwise
        assertFalse(triangle1.areVerticesClockwise());
        assertTrue(triangle2.areVerticesClockwise());
        assertFalse(triangle1.areVerticesClockwise(0.0));
        assertTrue(triangle2.areVerticesClockwise(0.0));

        // now try with random vertices
        point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        triangle1 = new Triangle2D(point1, point2, point3);
        final var signedArea = triangle1.getSignedArea();

        // create triangle with vertices in reversed order
        triangle2 = new Triangle2D(point3, point2, point1);

        if (signedArea > 0.0) {
            // points are clockwise
            assertFalse(triangle1.areVerticesClockwise());
            assertTrue(triangle2.areVerticesClockwise());
        } else {
            assertTrue(triangle1.areVerticesClockwise());
            assertFalse(triangle2.areVerticesClockwise());
        }
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();

        final var point1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var point3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var triangle1 = new Triangle2D(point1, point2, point3);

        // check
        assertEquals(point1, triangle1.getVertex1());
        assertEquals(point2, triangle1.getVertex2());
        assertEquals(point3, triangle1.getVertex3());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(triangle1);
        final var triangle2 = SerializationHelper.<Triangle2D>deserialize(bytes);

        // check
        assertEquals(triangle1.getVertex1(), triangle2.getVertex1());
        assertEquals(triangle1.getVertex2(), triangle2.getVertex2());
        assertEquals(triangle1.getVertex3(), triangle2.getVertex3());
    }

    @Test
    void getCircumscribedCircle_whenRightTriangle_returnsCircleCenteredAtHypotenuse() throws ColinearPointsException {
        final var triangle = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(4.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));

        final var circle = triangle.getCircumscribedCircle();

        assertEquals(2.0, circle.getCenter().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.5, circle.getCenter().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(2.5, circle.getRadius(), ABSOLUTE_ERROR);
    }

    @Test
    void getCircumscribedCircle_whenEquilateralTriangle_returnsExpectedCircle() throws ColinearPointsException {
        final var h = Math.sqrt(3.0) / 2.0;
        final var triangle = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, h));

        final var circle = Triangle2D.circumscribedCircle(triangle);

        assertEquals(0.5, circle.getCenter().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(h / 3.0, circle.getCenter().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(1.0 / Math.sqrt(3.0), circle.getRadius(), ABSOLUTE_ERROR);
    }

    @Test
    void getCircumscribedCircle_whenRandomTriangles_returnsCircleThroughVertices() throws ColinearPointsException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var triangle = randomTriangle(randomizer);
            final var v1 = triangle.getVertex1();
            final var v2 = triangle.getVertex2();
            final var v3 = triangle.getVertex3();
            final var v1Copy = new InhomogeneousPoint2D(v1);
            final var v2Copy = new InhomogeneousPoint2D(v2);
            final var v3Copy = new InhomogeneousPoint2D(v3);

            final var circle = triangle.getCircumscribedCircle();

            // tolerance relative to the radius, since thin triangles may have very large circumcircles
            final var locusError = ABSOLUTE_ERROR * Math.max(1.0, circle.getRadius());
            assertTrue(circle.isLocus(v1, locusError));
            assertTrue(circle.isLocus(v2, locusError));
            assertTrue(circle.isLocus(v3, locusError));

            final var expected = new Circle(
                    new InhomogeneousPoint2D(v1Copy), new InhomogeneousPoint2D(v2Copy),
                    new InhomogeneousPoint2D(v3Copy));
            assertEquals(expected.getRadius(), circle.getRadius(), ABSOLUTE_ERROR * circle.getRadius());
            assertEquals(expected.getCenter().getInhomX(), circle.getCenter().getInhomX(),
                    ABSOLUTE_ERROR * circle.getRadius());
            assertEquals(expected.getCenter().getInhomY(), circle.getCenter().getInhomY(),
                    ABSOLUTE_ERROR * circle.getRadius());

            // variants agree
            final var result = new Circle();
            triangle.circumscribedCircle(result);
            final var result2 = new Circle();
            Triangle2D.circumscribedCircle(triangle, result2);
            final var result3 = new Circle();
            Triangle2D.circumscribedCircle(v1, v2, v3, result3, 1e-6);
            final var result4 = new Circle();
            triangle.circumscribedCircle(result4, 1e-6);
            final var result5 = Triangle2D.circumscribedCircle(v1, v2, v3);
            final var result6 = triangle.getCircumscribedCircle(1e-6);
            final var result7 = new Circle();
            Triangle2D.circumscribedCircle(triangle, result7, 1e-6);
            for (final var other : new Circle[]{result, result2, result3, result4, result5, result6, result7}) {
                assertEquals(circle.getRadius(), other.getRadius(), 0.0);
                assertEquals(circle.getCenter(), other.getCenter());
            }

            // vertices unchanged
            assertEquals(v1Copy, v1);
            assertEquals(v2Copy, v2);
            assertEquals(v3Copy, v3);
        }
    }

    @Test
    void getInscribedCircle_whenRightTriangle_returnsExpectedCircle() throws ColinearPointsException {
        final var triangle = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(4.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));

        final var circle = triangle.getInscribedCircle();

        assertEquals(1.0, circle.getCenter().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.0, circle.getCenter().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(1.0, circle.getRadius(), ABSOLUTE_ERROR);
    }

    @Test
    void getInscribedCircle_whenRandomTriangles_returnsCircleTangentToSides() throws ColinearPointsException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var triangle = randomTriangle(randomizer);
            final var v1 = triangle.getVertex1();
            final var v2 = triangle.getVertex2();
            final var v3 = triangle.getVertex3();
            final var v1Copy = new InhomogeneousPoint2D(v1);
            final var v2Copy = new InhomogeneousPoint2D(v2);
            final var v3Copy = new InhomogeneousPoint2D(v3);

            final var circle = triangle.getInscribedCircle();
            final var center = circle.getCenter();
            final var radius = circle.getRadius();

            assertEquals(triangle.getArea() / (triangle.getPerimeter() / 2.0), radius, ABSOLUTE_ERROR);
            assertTrue(triangle.isInside(center));
            assertEquals(radius, distanceToLine(center, v1, v2), ABSOLUTE_ERROR);
            assertEquals(radius, distanceToLine(center, v2, v3), ABSOLUTE_ERROR);
            assertEquals(radius, distanceToLine(center, v3, v1), ABSOLUTE_ERROR);

            // variants agree
            final var result = new Circle();
            triangle.inscribedCircle(result);
            final var result2 = new Circle();
            Triangle2D.inscribedCircle(triangle, result2);
            final var result3 = new Circle();
            Triangle2D.inscribedCircle(v1, v2, v3, result3, 1e-6);
            final var result4 = new Circle();
            triangle.inscribedCircle(result4, 1e-6);
            final var result5 = Triangle2D.inscribedCircle(v1, v2, v3);
            final var result6 = triangle.getInscribedCircle(1e-6);
            final var result7 = new Circle();
            Triangle2D.inscribedCircle(triangle, result7, 1e-6);
            final var result8 = Triangle2D.inscribedCircle(triangle);
            for (final var other : new Circle[]{result, result2, result3, result4, result5, result6, result7,
                    result8}) {
                assertEquals(radius, other.getRadius(), 0.0);
                assertEquals(center, other.getCenter());
            }

            assertEquals(v1Copy, v1);
            assertEquals(v2Copy, v2);
            assertEquals(v3Copy, v3);
        }
    }

    @Test
    void getCircumscribedCircle_whenColinearOrInvalidArguments_throwsException() {
        final var colinear = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(2.0, 2.0));
        final var coincident = new Triangle2D(
                new InhomogeneousPoint2D(1.0, 1.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 1.0));
        final var valid = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(4.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));
        final var result = new Circle();

        for (final var triangle : new Triangle2D[]{colinear, coincident}) {
            assertThrows(ColinearPointsException.class, triangle::getCircumscribedCircle);
            assertThrows(ColinearPointsException.class, triangle::getInscribedCircle);
            assertThrows(ColinearPointsException.class, () -> triangle.circumscribedCircle(result));
            assertThrows(ColinearPointsException.class, () -> triangle.inscribedCircle(result));
            assertThrows(ColinearPointsException.class, () -> Triangle2D.circumscribedCircle(triangle));
            assertThrows(ColinearPointsException.class, () -> Triangle2D.inscribedCircle(triangle));
        }

        assertThrows(IllegalArgumentException.class, () -> valid.getCircumscribedCircle(-1.0));
        assertThrows(IllegalArgumentException.class, () -> valid.getInscribedCircle(-1.0));
        assertThrows(IllegalArgumentException.class, () -> valid.circumscribedCircle(result, -1.0));
        assertThrows(IllegalArgumentException.class, () -> valid.inscribedCircle(result, -1.0));

        // a large threshold makes a valid triangle be considered degenerate
        assertThrows(ColinearPointsException.class, () -> valid.getCircumscribedCircle(10.0));
        assertThrows(ColinearPointsException.class, () -> valid.getInscribedCircle(10.0));

        assertEquals(new InhomogeneousPoint2D(0.0, 0.0), valid.getVertex1());
        assertEquals(new InhomogeneousPoint2D(4.0, 0.0), valid.getVertex2());
        assertEquals(new InhomogeneousPoint2D(0.0, 3.0), valid.getVertex3());
    }

    @Test
    void getCircumscribedCircle_whenNonFiniteVertices_throwsException() {
        final var atInfinity = new Triangle2D(
                new HomogeneousPoint2D(1.0, 0.0, 0.0), new InhomogeneousPoint2D(4.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));
        final var atInfinityXY = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new HomogeneousPoint2D(1.0, 1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));
        final var withNaN = new Triangle2D(
                new InhomogeneousPoint2D(Double.NaN, 0.0), new InhomogeneousPoint2D(4.0, 0.0),
                new InhomogeneousPoint2D(0.0, 3.0));

        for (final var triangle : new Triangle2D[]{atInfinity, atInfinityXY, withNaN}) {
            assertThrows(ColinearPointsException.class, triangle::getCircumscribedCircle);
            assertThrows(ColinearPointsException.class, triangle::getInscribedCircle);
            assertThrows(ColinearPointsException.class, () -> triangle.getCircumscribedCircle(0.0));
            assertThrows(ColinearPointsException.class, () -> triangle.getInscribedCircle(0.0));
        }
    }

    @Test
    void getCircumscribedCircle_whenSmallTriangleAndThreshold_returnsExpectedResult() throws ColinearPointsException {
        // area is 5e-11, below the default threshold, which is an absolute area
        final var small = new Triangle2D(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1e-5, 0.0),
                new InhomogeneousPoint2D(0.0, 1e-5));

        assertThrows(ColinearPointsException.class, small::getCircumscribedCircle);
        assertThrows(ColinearPointsException.class, small::getInscribedCircle);

        // a smaller threshold must be provided for very small triangles
        final var circumcircle = small.getCircumscribedCircle(0.0);
        assertEquals(0.5e-5, circumcircle.getCenter().getInhomX(), 1e-18);
        assertEquals(0.5e-5, circumcircle.getCenter().getInhomY(), 1e-18);
        assertEquals(Math.sqrt(2.0) * 0.5e-5, circumcircle.getRadius(), 1e-18);

        final var incircle = small.getInscribedCircle(0.0);
        final var expectedRadius = 1e-5 / (2.0 + Math.sqrt(2.0));
        assertEquals(expectedRadius, incircle.getCenter().getInhomX(), 1e-18);
        assertEquals(expectedRadius, incircle.getCenter().getInhomY(), 1e-18);
        assertEquals(expectedRadius, incircle.getRadius(), 1e-18);
    }

    /**
     * Checks that the smallest angle of an equilateral triangle is pi / 3.
     */
    @Test
    void smallestAngle_whenEquilateral_returnsPiOverThree() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, Math.sqrt(3.0) / 2.0));

        assertEquals(Math.PI / 3.0, triangle.getSmallestAngle(), ABSOLUTE_ERROR);
        assertEquals(Math.PI / 3.0, Triangle2D.smallestAngle(triangle), ABSOLUTE_ERROR);
        assertEquals(Math.PI / 3.0, Triangle2D.smallestAngle(triangle.getVertex1(), triangle.getVertex2(),
                triangle.getVertex3()), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the smallest angle of a right isosceles triangle is pi / 4.
     */
    @Test
    void smallestAngle_whenRightIsosceles_returnsPiOverFour() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 1.0));

        assertEquals(Math.PI / 4.0, triangle.getSmallestAngle(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a thin sliver triangle has a very small smallest angle.
     */
    @Test
    void smallestAngle_whenSliver_returnsSmallAngle() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, 1e-4));

        assertEquals(Math.atan2(1e-4, 0.5), triangle.getSmallestAngle(), ABSOLUTE_ERROR);
        assertTrue(triangle.getSmallestAngle() < 1e-3);
    }

    /**
     * Checks that colinear or repeated vertices yield a zero smallest angle.
     */
    @Test
    void smallestAngle_whenDegenerate_returnsZero() {
        final var colinear = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(2.0, 0.0));
        final var repeated = new Triangle2D(new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(3.0, 2.0));

        assertEquals(0.0, colinear.getSmallestAngle(), ABSOLUTE_ERROR);
        assertEquals(0.0, repeated.getSmallestAngle(), 0.0);
    }

    /**
     * Checks that non-finite coordinates are treated as a degenerate triangle.
     */
    @Test
    void smallestAngle_whenNonFiniteCoordinates_returnsZero() {
        final var vertex1 = new InhomogeneousPoint2D(Double.NaN, 0.0);
        final var vertex2 = new InhomogeneousPoint2D(1.0, 0.0);
        final var vertex3 = new InhomogeneousPoint2D(0.0, 1.0);

        assertEquals(0.0, Triangle2D.smallestAngle(vertex1, vertex2, vertex3), 0.0);
    }

    /**
     * Checks that the aspect ratio of an equilateral triangle is one.
     */
    @Test
    void aspectRatio_whenEquilateral_returnsOne() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, Math.sqrt(3.0) / 2.0));

        assertEquals(1.0, triangle.getAspectRatio(), ABSOLUTE_ERROR);
        assertEquals(1.0, Triangle2D.aspectRatio(triangle), ABSOLUTE_ERROR);
        assertEquals(1.0, Triangle2D.aspectRatio(triangle.getVertex1(), triangle.getVertex2(),
                triangle.getVertex3()), ABSOLUTE_ERROR);
    }

    /**
     * Checks the aspect ratio of a right isosceles triangle, which is 1 / (2 (sqrt(2) - 1)).
     */
    @Test
    void aspectRatio_whenRightIsosceles_returnsExpectedValue() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 1.0));

        assertEquals(1.0 / (2.0 * (Math.sqrt(2.0) - 1.0)), triangle.getAspectRatio(), ABSOLUTE_ERROR);
        assertEquals(1.2071, triangle.getAspectRatio(), 1e-4);
    }

    /**
     * Checks that a thin sliver triangle has a large aspect ratio.
     */
    @Test
    void aspectRatio_whenSliver_returnsLargeValue() {
        final var triangle = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, 1e-4));

        assertTrue(triangle.getAspectRatio() > 1e3);
    }

    /**
     * Checks that colinear or repeated vertices yield an infinite aspect ratio.
     */
    @Test
    void aspectRatio_whenDegenerate_returnsPositiveInfinity() {
        final var colinear = new Triangle2D(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(2.0, 0.0));
        final var repeated = new Triangle2D(new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(3.0, 2.0));

        assertEquals(Double.POSITIVE_INFINITY, colinear.getAspectRatio());
        assertEquals(Double.POSITIVE_INFINITY, repeated.getAspectRatio());
    }

    /**
     * Checks that the aspect ratio matches circumradius / (2 * inradius) for random triangles.
     */
    @Test
    void getAspectRatio_whenRandomTriangle_isConsistentWithCircles() throws ColinearPointsException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < TIMES; i++) {
            final var triangle = randomTriangle(randomizer);

            final var expected = triangle.getCircumscribedCircle().getRadius()
                    / (2.0 * triangle.getInscribedCircle().getRadius());

            assertEquals(expected, triangle.getAspectRatio(), 1e-6 * expected);
            assertTrue(triangle.getAspectRatio() >= 1.0 - ABSOLUTE_ERROR);
            assertTrue(triangle.getSmallestAngle() <= Math.PI / 3.0 + ABSOLUTE_ERROR);
        }
    }

    @Test
    void getShortestDistance_whenRandomPoints_returnsDistanceToClosestSide() throws Exception {
        final var random = new Random(DISTANCE_SEED);
        for (var t = 0; t < 1000; t++) {
            final var vertices = new ArrayList<Point2D>();
            for (var i = 0; i < 3; i++) {
                vertices.add(new InhomogeneousPoint2D(-10.0 + 20.0 * random.nextDouble(),
                        -10.0 + 20.0 * random.nextDouble()));
            }
            final var triangle = new Triangle2D(vertices.get(0), vertices.get(1), vertices.get(2));
            final var point = new InhomogeneousPoint2D(-10.0 + 20.0 * random.nextDouble(),
                    -10.0 + 20.0 * random.nextDouble());

            final var expected = boundaryDistance(point, vertices);
            assertEquals(expected, triangle.getShortestDistance(point), DISTANCE_ERROR);

            final var closest = triangle.getClosestPoint(point);
            assertEquals(expected, closest.distanceTo(point), DISTANCE_ERROR);
            assertEquals(0.0, boundaryDistance(closest, vertices), DISTANCE_ERROR);
        }
    }

    @Test
    void getShortestDistance_whenPointIsOnExtensionOfSide_returnsDistanceToClosestSide() {
        final var vertices = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(-5.0, 1.0));
        final var point = new InhomogeneousPoint2D(-1.0, 0.0);
        final var expected = 1.0 / Math.sqrt(26.0);

        // each side is tested at each position
        for (var i = 0; i < 3; i++) {
            final var triangle = new Triangle2D(vertices.get(i), vertices.get((i + 1) % 3), vertices.get((i + 2) % 3));
            assertEquals(expected, triangle.getShortestDistance(point), DISTANCE_ERROR);
            assertEquals(expected, triangle.getClosestPoint(point).distanceTo(point), DISTANCE_ERROR);
        }
    }

    @Test
    void getShortestDistance_whenVerticesAreCoincident_returnsDistanceToSegmentOrPoint() {
        final var point1 = new InhomogeneousPoint2D(0.0, 0.0);
        final var point2 = new InhomogeneousPoint2D(2.0, 0.0);
        final var point = new InhomogeneousPoint2D(1.0, 3.0);

        final var segment = new Triangle2D(point1, point1, point2);
        assertEquals(3.0, segment.getShortestDistance(point), DISTANCE_ERROR);
        assertEquals(3.0, segment.getClosestPoint(point).distanceTo(point), DISTANCE_ERROR);

        final var single = new Triangle2D(point1, point1, point1);
        assertEquals(Math.sqrt(10.0), single.getShortestDistance(point), DISTANCE_ERROR);
        assertEquals(Math.sqrt(10.0), single.getClosestPoint(point).distanceTo(point), DISTANCE_ERROR);
    }

    @Test
    void constructor_whenTriangle_copiesVertices() {
        final var triangle = createTriangle();

        final var copy = new Triangle2D(triangle);

        assertNotSame(triangle, copy);
        assertSameValuesDifferentInstances(triangle, copy);
    }

    @Test
    void constructor_whenNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Triangle2D(null));
    }

    @Test
    void copy_whenTriangle_returnsDeepCopyOfSameClass() {
        final var triangle = createTriangle();

        final var copy = triangle.copy();

        assertSame(Triangle2D.class, copy.getClass());
        assertSameValuesDifferentInstances(triangle, copy);

        // independence in both directions
        copy.getVertex1().setInhomogeneousCoordinates(9.0, 9.0);
        assertEquals(new InhomogeneousPoint2D(1.0, 2.0), triangle.getVertex1());
        triangle.getVertex2().setInhomogeneousCoordinates(9.0, 9.0);
        assertEquals(new InhomogeneousPoint2D(4.0, -1.0), copy.getVertex2());
    }

    @Test
    void copyFrom_whenTriangle_replacesVerticesWithoutModifyingPreviousOnes() {
        final var source = createTriangle();
        final var previous1 = new InhomogeneousPoint2D(10.0, 10.0);
        final var previous2 = new InhomogeneousPoint2D(20.0, 20.0);
        final var previous3 = new InhomogeneousPoint2D(30.0, 30.0);
        final var destination = new Triangle2D(previous1, previous2, previous3);

        destination.copyFrom(source);

        assertSameValuesDifferentInstances(source, destination);
        assertNotSame(previous1, destination.getVertex1());
        assertEquals(new InhomogeneousPoint2D(10.0, 10.0), previous1);
        assertEquals(new InhomogeneousPoint2D(20.0, 20.0), previous2);
        assertEquals(new InhomogeneousPoint2D(30.0, 30.0), previous3);
    }

    @Test
    void copyFrom_whenSubclass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() {
        final var source = new Triangle2D(new InhomogeneousPoint2D(1.0, 2.0), new InhomogeneousPoint2D(4.0, -1.0), new InhomogeneousPoint2D(-2.0, 5.0)) {
        };
        final var destination = createTriangle();
        final var vertex1 = destination.getVertex1();

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(source));

        assertSame(vertex1, destination.getVertex1());
        assertEquals(new InhomogeneousPoint2D(1.0, 2.0), destination.getVertex1());
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var triangle = createTriangle();

        assertThrows(NullPointerException.class, () -> triangle.copyFrom(null));
    }

    @Test
    void copyFrom_whenItself_hasNoEffect() {
        final var triangle = createTriangle();

        triangle.copyFrom(triangle);

        assertEquals(new InhomogeneousPoint2D(1.0, 2.0), triangle.getVertex1());
        assertEquals(new InhomogeneousPoint2D(4.0, -1.0), triangle.getVertex2());
        assertEquals(new InhomogeneousPoint2D(-2.0, 5.0), triangle.getVertex3());
    }

    @Test
    void copyTo_whenTriangle_copiesIntoResult() {
        final var triangle = createTriangle();
        final var result = new Triangle2D(new InhomogeneousPoint2D(10.0, 10.0), new InhomogeneousPoint2D(20.0, 20.0), new InhomogeneousPoint2D(30.0, 30.0));

        triangle.copyTo(result);

        assertSameValuesDifferentInstances(triangle, result);
    }

    @Test
    void copyTo_whenSubclass_throwsIllegalArgumentExceptionAndLeavesResultUnmodified() {
        final var triangle = createTriangle();
        final var result = new Triangle2D(new InhomogeneousPoint2D(10.0, 10.0), new InhomogeneousPoint2D(20.0, 20.0), new InhomogeneousPoint2D(30.0, 30.0)) {
        };

        assertThrows(IllegalArgumentException.class, () -> triangle.copyTo(result));

        assertEquals(new InhomogeneousPoint2D(10.0, 10.0), result.getVertex1());
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var triangle = createTriangle();

        assertThrows(NullPointerException.class, () -> triangle.copyTo(null));
    }

    private static Triangle2D createTriangle() {
        return new Triangle2D(new InhomogeneousPoint2D(1.0, 2.0), new InhomogeneousPoint2D(4.0, -1.0), new InhomogeneousPoint2D(-2.0, 5.0));
    }

    private static void assertSameValuesDifferentInstances(final Triangle2D expected, final Triangle2D actual) {
        assertEquals(expected.getVertex1(), actual.getVertex1());
        assertEquals(expected.getVertex2(), actual.getVertex2());
        assertEquals(expected.getVertex3(), actual.getVertex3());
        assertNotSame(expected.getVertex1(), actual.getVertex1());
        assertNotSame(expected.getVertex2(), actual.getVertex2());
        assertNotSame(expected.getVertex3(), actual.getVertex3());
    }

    private static Triangle2D randomTriangle(final UniformRandomizer randomizer) {
        while (true) {
            final var triangle = new Triangle2D(
                    new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)),
                    new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)),
                    new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            // avoid nearly degenerate (very thin) triangles to keep numerical errors small
            if (triangle.getArea() > 100.0) {
                return triangle;
            }
        }
    }

    private static double distanceToLine(final Point2D p, final Point2D a, final Point2D b) {
        final var dx = b.getInhomX() - a.getInhomX();
        final var dy = b.getInhomY() - a.getInhomY();
        return Math.abs(dx * (p.getInhomY() - a.getInhomY()) - dy * (p.getInhomX() - a.getInhomX()))
                / Math.hypot(dx, dy);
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
