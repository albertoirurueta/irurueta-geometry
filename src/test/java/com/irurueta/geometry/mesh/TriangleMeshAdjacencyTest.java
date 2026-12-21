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

import com.irurueta.geometry.SerializationHelper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TriangleMeshAdjacencyTest {

    @Test
    void constructor_whenUnitCube_returnsClosedManifoldSingleComponent() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        assertEquals(18, adjacency.getNumberOfEdges());
        assertEquals(36, adjacency.getEdgeVertices().length);
        assertEquals(0, adjacency.getNumberOfBoundaryEdges());
        assertEquals(0, adjacency.getBoundaryEdges().length);
        assertTrue(adjacency.isManifold());
        assertTrue(adjacency.isClosed());
        assertEquals(1, adjacency.getNumberOfComponents());
        for (var i = 0; i < 12; i++) {
            assertEquals(0, adjacency.getTriangleComponents()[i]);
        }
    }

    @Test
    void getVertexTriangles_whenUnitCube_returnsBetween3And6() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        for (var v = 0; v < 8; v++) {
            final var expected = (v == 0 || v == 6) ? 6 : 4;
            assertEquals(expected, adjacency.getVertexTriangles(v).length);
        }
    }

    @Test
    void getVertexNeighbors_whenUnitCube_returnsSortedNeighbors() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        assertArrayEquals(new int[]{0, 1, 4, 6}, adjacency.getVertexNeighbors(5));
    }

    @Test
    void getEdgeTriangles_whenUnitCubeDiagonal_returnsTwoTriangles() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        final var edge = adjacency.findEdge(0, 2);
        assertTrue(edge >= 0);
        assertArrayEquals(new int[]{0, 1}, adjacency.getEdgeTriangles(edge));
        assertEquals(edge, adjacency.findEdge(2, 0));
    }

    @Test
    void findEdge_whenVerticesAreNotJoined_returnsMinusOne() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        assertEquals(-1, adjacency.findEdge(1, 3));
        assertEquals(-1, adjacency.findEdge(0, 0));
        assertEquals(-1, adjacency.findEdge(6, 7 + 1));
    }

    @Test
    void constructor_whenGrid2x2_returnsOpenManifold() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.gridIndices(2, 2), 9);

        assertEquals(16, adjacency.getNumberOfEdges());
        assertEquals(8, adjacency.getNumberOfBoundaryEdges());
        assertEquals(16, adjacency.getBoundaryEdges().length);
        assertTrue(adjacency.isManifold());
        assertFalse(adjacency.isClosed());
        assertEquals(1, adjacency.getNumberOfComponents());
    }

    @Test
    void constructor_whenTwoCubes_returnsTwoComponents() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.twoCubesIndices(), 16);

        assertEquals(36, adjacency.getNumberOfEdges());
        assertEquals(2, adjacency.getNumberOfComponents());
        assertTrue(adjacency.isManifold());
        assertTrue(adjacency.isClosed());
        assertEquals(0, adjacency.getTriangleComponents()[0]);
        assertEquals(1, adjacency.getTriangleComponents()[12]);
    }

    @Test
    void constructor_whenThreeTrianglesShareEdge_isNotManifold() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.sharedEdgeIndices(), 5);

        assertFalse(adjacency.isManifold());
        assertEquals(3, adjacency.getEdgeTriangles(adjacency.findEdge(0, 1)).length);
        assertEquals(6, adjacency.getNumberOfBoundaryEdges());
        assertFalse(adjacency.isClosed());
        assertEquals(1, adjacency.getNumberOfComponents());
    }

    @Test
    void constructor_whenTrianglesShareOnlyOneVertex_isNotManifoldWithTwoComponents() {
        final var adjacency = new TriangleMeshAdjacency(new int[]{0, 1, 2, 0, 3, 4}, 5);

        assertFalse(adjacency.isManifold());
        assertEquals(2, adjacency.getNumberOfComponents());
        assertEquals(2, adjacency.getVertexTriangles(0).length);
    }

    @Test
    void constructor_whenTriangleRepeatsIndex_skipsTriangle() {
        final var adjacency = new TriangleMeshAdjacency(new int[]{0, 1, 2, 3, 3, 1}, 4);

        assertEquals(3, adjacency.getNumberOfEdges());
        assertEquals(1, adjacency.getNumberOfComponents());
        assertArrayEquals(new int[]{0, -1}, adjacency.getTriangleComponents());
        assertEquals(0, adjacency.getVertexTriangles(3).length);
        assertEquals(1, adjacency.getVertexTriangles(1).length);
        assertTrue(adjacency.isManifold());
    }

    @Test
    void constructor_whenNoTriangles_returnsEmptyAdjacency() {
        final var adjacency = new TriangleMeshAdjacency(new int[0], 3);

        assertEquals(0, adjacency.getNumberOfEdges());
        assertTrue(adjacency.isManifold());
        assertFalse(adjacency.isClosed());
        assertEquals(0, adjacency.getNumberOfComponents());
        assertEquals(0, adjacency.getVertexNeighbors(0).length);
    }

    @Test
    void constructor_whenCopy_sharesNoArray() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);
        final var copy = new TriangleMeshAdjacency(adjacency);

        assertNotSame(adjacency, copy);
        assertArrayEquals(adjacency.getEdgeVertices(), copy.getEdgeVertices());
        assertArrayEquals(adjacency.getTriangleComponents(), copy.getTriangleComponents());
        assertEquals(adjacency.isManifold(), copy.isManifold());
        assertEquals(adjacency.getNumberOfBoundaryEdges(), copy.getNumberOfBoundaryEdges());
        assertEquals(adjacency.getNumberOfComponents(), copy.getNumberOfComponents());
        assertArrayEquals(adjacency.getVertexTriangles(0), copy.getVertexTriangles(0));
        assertNotSame(adjacency.getEdgeVertices(), copy.getEdgeVertices());
    }

    @Test
    void serialization_whenRoundTrip_keepsAnswers() throws IOException, ClassNotFoundException {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.cubeIndices(), 8);

        final var bytes = SerializationHelper.serialize(adjacency);
        final TriangleMeshAdjacency deserialized = SerializationHelper.deserialize(bytes);

        assertArrayEquals(adjacency.getEdgeVertices(), deserialized.getEdgeVertices());
        assertEquals(adjacency.isManifold(), deserialized.isManifold());
        assertEquals(adjacency.getNumberOfComponents(), deserialized.getNumberOfComponents());
    }

    @Test
    @Timeout(5)
    void constructor_whenGridHas200000Triangles_buildsWithinTimeout() {
        final var adjacency = new TriangleMeshAdjacency(MeshTestData.gridIndices(400, 250), 401 * 251);

        assertEquals(300_650, adjacency.getNumberOfEdges());
        assertEquals(1_300, adjacency.getNumberOfBoundaryEdges());
        assertTrue(adjacency.isManifold());
    }
}
