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
 * Tests of {@link CollapseErrorTracker}.
 */
class CollapseErrorTrackerTest {

    /**
     * Every vertex in use is assigned to one of its triangles.
     */
    @Test
    void constructor_whenCreated_assignsEveryVertex() {
        final var tracker = new CollapseErrorTracker(square(), 0.1);

        assertEquals(4, tracker.assignedCount(0) + tracker.assignedCount(1));
    }

    /**
     * A change leaving a vertex too far is rejected, and assignments are not modified.
     */
    @Test
    void test_whenVertexTooFar_returnsFalse() {
        final var mesh = square();
        final var tracker = new CollapseErrorTracker(mesh, 0.1);
        final var corners = new double[TriangleDistance.VALUES_PER_TRIANGLE];
        mesh.triangleCoordinates(0, -1, null, corners);

        assertFalse(tracker.test(new int[]{0, 1}, 2, new int[]{0}, corners, 1));

        assertEquals(4, tracker.assignedCount(0) + tracker.assignedCount(1));
    }

    /**
     * An accepted change reassigns the vertices to the remaining triangles when committed.
     */
    @Test
    void commit_whenChangeAccepted_reassignsVertices() {
        final var mesh = square();
        final var tracker = new CollapseErrorTracker(mesh, 2.0);
        final var corners = new double[TriangleDistance.VALUES_PER_TRIANGLE];
        mesh.triangleCoordinates(1, -1, null, corners);

        assertTrue(tracker.test(new int[]{0, 1}, 2, new int[]{1}, corners, 1));
        tracker.commit();

        assertEquals(0, tracker.assignedCount(0));
        assertEquals(4, tracker.assignedCount(1));
    }

    /**
     * Creates a unit square made of two triangles.
     *
     * @return connectivity of the square.
     */
    private static CollapseMesh square() {
        return new CollapseMesh(MeshTestData.unitSquareGrid(1, 1), false, false);
    }
}
