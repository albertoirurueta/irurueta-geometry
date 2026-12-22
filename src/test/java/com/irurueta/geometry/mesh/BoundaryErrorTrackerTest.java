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
package com.irurueta.geometry.mesh;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link BoundaryErrorTracker}.
 */
class BoundaryErrorTrackerTest {

    /**
     * Maximum error of the tests.
     */
    private static final double MAXIMUM_ERROR = 1e-9;

    /**
     * Every boundary vertex is assigned to a boundary edge, and interior ones are not assigned.
     */
    @Test
    void constructor_whenCreated_assignsBoundaryVertices() {
        final var mesh = square();
        final var tracker = new BoundaryErrorTracker(mesh, MAXIMUM_ERROR);

        assertEquals(8, assignedToAllEdges(mesh, tracker));
        assertEquals(0, tracker.assignedCount(1, 4));
    }

    /**
     * Collapsing along a straight side is accepted, and its vertices are reassigned.
     */
    @Test
    void commit_whenCollapseAlongSide_reassignsVertices() {
        final var mesh = square();
        final var tracker = new BoundaryErrorTracker(mesh, MAXIMUM_ERROR);
        final var position = new double[3];
        mesh.position(0, position);

        // vertex 1 is in the middle of the side from 0 to 2
        assertTrue(tracker.test(0, 1, position));
        tracker.commit(0, 1);
        mesh.collapse(0, 1, position, 0.0);

        assertEquals(1, mesh.edgeTriangleCount(0, 2));
        assertEquals(8, assignedToAllEdges(mesh, tracker));
        assertTrue(tracker.assignedCount(0, 2) > 0);
    }

    /**
     * Collapsing a corner cuts the boundary, so it is rejected and nothing is reassigned.
     */
    @Test
    void test_whenCornerIsCut_returnsFalse() {
        final var mesh = square();
        final var tracker = new BoundaryErrorTracker(mesh, MAXIMUM_ERROR);
        final var position = new double[3];
        mesh.position(1, position);

        assertFalse(tracker.test(1, 2, position));

        assertEquals(8, assignedToAllEdges(mesh, tracker));
    }

    /**
     * Interior edges do not affect the boundary.
     */
    @Test
    void test_whenInteriorEdge_returnsTrue() {
        final var mesh = new CollapseMesh(MeshTestData.unitSquareGrid(3, 3), false, false);
        final var tracker = new BoundaryErrorTracker(mesh, 0.0);

        assertTrue(tracker.test(5, 6, new double[]{0.5, 0.4, 0.0}));
    }

    /**
     * Creates a unit square of 2x2 quads, with 8 boundary vertices and vertex 4 in the middle.
     *
     * @return connectivity of the square.
     */
    private static CollapseMesh square() {
        return new CollapseMesh(MeshTestData.unitSquareGrid(2, 2), false, false);
    }

    /**
     * Counts the vertices assigned to all the edges of a mesh.
     *
     * @param mesh    mesh.
     * @param tracker tracker.
     * @return number of assigned vertices.
     */
    private static int assignedToAllEdges(final CollapseMesh mesh, final BoundaryErrorTracker tracker) {
        var result = 0;
        for (var v = 0; v < mesh.vertexCount(); v++) {
            for (final var u : mesh.neighbors(v)) {
                if (v < u) {
                    result += tracker.assignedCount(v, u);
                }
            }
        }
        return result;
    }
}
