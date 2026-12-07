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

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiFace3D}.
 */
class VoronoiFace3DTest {

    /**
     * Absolute error tolerated when comparing coordinates.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Index of the left site used by the tests.
     */
    private static final int LEFT = 2;

    /**
     * Index of the right site used by the tests.
     */
    private static final int RIGHT = 5;

    /**
     * Checks the getters of a bounded square face lying on the plane z = 0.
     *
     * @throws VoronoiException if the face cannot be converted to a polygon (never happens).
     */
    @Test
    void constructor_whenBoundedFace_exposesProvidedValues() throws VoronoiException {
        final var face = boundedFace();

        assertEquals(LEFT, face.getLeftSite());
        assertEquals(RIGHT, face.getRightSite());
        assertEquals(List.of(0, 1, 2, 3), face.getVertexIndices());
        assertEquals(4, face.getVertices().size());
        assertNull(face.getStartRayDirection());
        assertNull(face.getEndRayDirection());
        assertNull(face.getExtrusionDirection());
        assertTrue(face.isBounded());
        assertEquals(1.0, face.getArea(), ABSOLUTE_ERROR);
        assertEquals(4, face.toPolygon().getVertices().size());
    }

    /**
     * Checks that the bisector plane contains the face and its normal points from the left to the right site.
     */
    @Test
    void getBisector_whenBoundedFace_containsFaceAndPointsToRightSite() {
        final var face = boundedFace();
        final var plane = face.getBisector();

        final var norm = Math.sqrt(plane.getA() * plane.getA() + plane.getB() * plane.getB()
                + plane.getC() * plane.getC());
        for (final var vertex : face.getVertices()) {
            final var distance = (plane.getA() * vertex.getInhomX() + plane.getB() * vertex.getInhomY()
                    + plane.getC() * vertex.getInhomZ() + plane.getD()) / norm;
            assertEquals(0.0, distance, ABSOLUTE_ERROR);
        }
        final var right = new InhomogeneousPoint3D(0.5, 0.5, 1.0);
        final var side = plane.getA() * right.getInhomX() + plane.getB() * right.getInhomY()
                + plane.getC() * right.getInhomZ() + plane.getD();
        assertTrue(side > 0.0);
        assertNotSame(plane, face.getBisector());
    }

    /**
     * Checks that returned vertices are copies.
     */
    @Test
    void getVertices_whenModified_doesNotAffectFace() {
        final var face = boundedFace();

        final var vertices = face.getVertices();
        vertices.getFirst().setInhomogeneousCoordinates(10.0, 10.0, 10.0);

        assertEquals(0.0, face.getVertices().getFirst().getInhomX(), ABSOLUTE_ERROR);
        assertNotSame(face.getVertices().getFirst(), face.getVertices().getFirst());
    }

    /**
     * Checks that a face with rays is unbounded, has infinite area and cannot be converted to a polygon.
     */
    @Test
    void isBounded_whenFaceHasRays_returnsFalse() {
        final var start = new double[]{1.0, 0.0, 0.0};
        final var end = new double[]{0.0, 1.0, 0.0};
        final var face = new VoronoiFace3D(LEFT, RIGHT, new InhomogeneousPoint3D(0.5, 0.5, -1.0),
                new InhomogeneousPoint3D(0.5, 0.5, 1.0), List.of(0, 1),
                List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0), new InhomogeneousPoint3D(1.0, 0.0, 0.0)), start,
                end, null);

        assertFalse(face.isBounded());
        assertEquals(Double.POSITIVE_INFINITY, face.getArea());
        assertArrayEquals(start, face.getStartRayDirection());
        assertArrayEquals(end, face.getEndRayDirection());
        assertNotSame(start, face.getStartRayDirection());
        assertThrows(VoronoiException.class, face::toPolygon);
    }

    /**
     * Checks that an extruded face is unbounded and exposes its extrusion direction.
     */
    @Test
    void getExtrusionDirection_whenFaceIsExtruded_returnsCopyOfDirection() {
        final var direction = new double[]{0.0, 0.0, 1.0};
        final var face = new VoronoiFace3D(LEFT, RIGHT, new InhomogeneousPoint3D(-1.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), List.of(), List.of(), null, null, direction);

        assertFalse(face.isBounded());
        assertArrayEquals(direction, face.getExtrusionDirection());
        assertNotSame(direction, face.getExtrusionDirection());
        assertNotNull(face.getBisector());
        assertEquals(Double.POSITIVE_INFINITY, face.getArea());
    }

    /**
     * Checks that a bounded face with less than 3 vertices has no area and cannot be converted to a polygon.
     */
    @Test
    void toPolygon_whenBoundedFaceHasLessThanThreeVertices_throwsVoronoiException() {
        final var face = new VoronoiFace3D(LEFT, RIGHT, new InhomogeneousPoint3D(0.5, 0.5, -1.0),
                new InhomogeneousPoint3D(0.5, 0.5, 1.0), List.of(0, 1),
                List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0), new InhomogeneousPoint3D(1.0, 0.0, 0.0)), null,
                null, null);

        assertTrue(face.isBounded());
        assertEquals(0.0, face.getArea(), ABSOLUTE_ERROR);
        assertThrows(VoronoiException.class, face::toPolygon);
    }

    /**
     * Builds a unit square face on the plane z = 0 between two sites at z = -1 and z = 1.
     *
     * @return the face.
     */
    private static VoronoiFace3D boundedFace() {
        return new VoronoiFace3D(LEFT, RIGHT, new InhomogeneousPoint3D(0.5, 0.5, -1.0),
                new InhomogeneousPoint3D(0.5, 0.5, 1.0), List.of(0, 1, 2, 3),
                List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0), new InhomogeneousPoint3D(1.0, 0.0, 0.0),
                        new InhomogeneousPoint3D(1.0, 1.0, 0.0), new InhomogeneousPoint3D(0.0, 1.0, 0.0)), null,
                null, null);
    }
}
