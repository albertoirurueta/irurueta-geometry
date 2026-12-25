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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link TriangleGroupSplitter}.
 */
class TriangleGroupSplitterTest {

    /**
     * Coordinates of a unit square: two triangles sharing the edge between vertices 0 and 2.
     */
    private static final double[] SQUARE_COORDINATES = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0};

    /**
     * Indices of the unit square.
     */
    private static final int[] SQUARE_INDICES = {0, 1, 2, 0, 2, 3};

    /**
     * Coordinates of a fan of three triangles around vertex 0.
     */
    private static final double[] FAN_COORDINATES = {
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0};

    /**
     * Indices of the fan.
     */
    private static final int[] FAN_INDICES = {0, 1, 2, 0, 2, 3, 0, 3, 4};

    /**
     * A mesh without groups is returned as is.
     */
    @Test
    void split_whenMeshHasNoGroups_returnsSameInstance() {
        final var mesh = new TriangleMesh3D(SQUARE_COORDINATES, SQUARE_INDICES);

        assertSame(mesh, TriangleGroupSplitter.split(mesh));
    }

    /**
     * A mesh whose groups do not share vertices is returned as is.
     */
    @Test
    void split_whenNoVertexIsShared_returnsSameInstance() {
        final var mesh = new TriangleMesh3D(new double[]{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                2.0, 0.0, 0.0, 3.0, 0.0, 0.0, 2.0, 1.0, 0.0}, new int[]{0, 1, 2, 3, 4, 5});
        mesh.setTriangleGroups(new int[]{1, 2});

        assertSame(mesh, TriangleGroupSplitter.split(mesh));
    }

    /**
     * The second group of a shared edge gets copies of its vertices.
     */
    @Test
    void split_whenTwoGroupsShareAnEdge_copiesBothVertices() {
        final var mesh = new TriangleMesh3D(SQUARE_COORDINATES, SQUARE_INDICES);
        mesh.setTriangleGroups(new int[]{0, Integer.MIN_VALUE});

        final var result = TriangleGroupSplitter.split(mesh);

        assertNotSame(mesh, result);
        assertArrayEquals(new int[]{0, 1, 2, 4, 5, 3}, result.getIndices());
        assertArrayEquals(new double[]{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0, 1.0, 0.0}, result.getCoordinates());
        assertArrayEquals(new int[]{0, Integer.MIN_VALUE}, result.getTriangleGroups());
        assertNull(result.getNormals());
        assertNull(result.getColors());
        assertNull(result.getTextureCoordinates());
        assertNull(result.getTextureCoordinates2());
        assertNull(result.getExtraAttributes());
    }

    /**
     * Every group other than the first one gets one copy of a vertex, shared by all its triangles.
     */
    @Test
    void split_whenThreeGroupsShareAVertex_createsOneCopyPerGroup() {
        final var mesh = new TriangleMesh3D(FAN_COORDINATES, FAN_INDICES);
        mesh.setTriangleGroups(new int[]{-1, 5, 7});

        final var result = TriangleGroupSplitter.split(mesh);

        assertArrayEquals(new int[]{0, 1, 2, 5, 6, 3, 7, 8, 4}, result.getIndices());
        assertEquals(9, result.getNumberOfVertices());
        assertArrayEquals(new int[]{-1, -1, -1, 5, 7, 5, 5, 7, 7}, TriangleGroupSplitter.vertexGroups(result));
    }

    /**
     * Triangles of the same group reuse the copy of a vertex.
     */
    @Test
    void split_whenGroupUsesAVertexTwice_reusesTheCopy() {
        final var mesh = new TriangleMesh3D(FAN_COORDINATES, FAN_INDICES);
        mesh.setTriangleGroups(new int[]{1, 2, 2});

        final var result = TriangleGroupSplitter.split(mesh);

        assertArrayEquals(new int[]{0, 1, 2, 5, 6, 3, 5, 3, 4}, result.getIndices());
        assertEquals(7, result.getNumberOfVertices());
    }

    /**
     * Copies have all the attributes of the original vertex.
     */
    @Test
    void split_whenMeshHasAttributes_copiesThem() {
        final var mesh = new TriangleMesh3D(SQUARE_COORDINATES, SQUARE_INDICES,
                new double[]{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0},
                new float[]{1.0f, 2.0f, 3.0f, 4.0f}, 1,
                new float[]{1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f},
                new float[]{8.0f, 7.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.0f, 1.0f});
        mesh.setTriangleGroups(new int[]{0, 1});
        mesh.setExtraAttributes(new float[]{1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f}, 2);

        final var result = TriangleGroupSplitter.split(mesh);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
                1.0, 2.0, 3.0, 7.0, 8.0, 9.0}, result.getNormals());
        assertArrayEquals(new float[]{1.0f, 2.0f, 3.0f, 4.0f, 1.0f, 3.0f}, result.getColors());
        assertEquals(1, result.getColorComponents());
        assertArrayEquals(new float[]{1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 1.0f, 2.0f, 5.0f, 6.0f},
                result.getTextureCoordinates());
        assertArrayEquals(new float[]{8.0f, 7.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.0f, 1.0f, 8.0f, 7.0f, 4.0f, 3.0f},
                result.getTextureCoordinates2());
        assertArrayEquals(new float[]{1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 1.0f, 2.0f, 5.0f, 6.0f},
                result.getExtraAttributes());
        assertEquals(2, result.getExtraAttributeComponents());
    }

    /**
     * Vertices not used by any triangle keep their position and copies are appended after them.
     */
    @Test
    void split_whenMeshHasUnusedVertices_keepsThemBeforeTheCopies() {
        final var mesh = new TriangleMesh3D(FAN_COORDINATES, SQUARE_INDICES);
        mesh.setTriangleGroups(new int[]{3, 4});

        final var result = TriangleGroupSplitter.split(mesh);

        assertArrayEquals(new int[]{0, 1, 2, 5, 6, 3}, result.getIndices());
        assertArrayEquals(new int[]{3, 3, 3, 4, 0, 4, 4}, TriangleGroupSplitter.vertexGroups(result));
    }

    /**
     * The provided mesh is not modified.
     */
    @Test
    void split_whenVerticesAreSplit_doesNotChangeTheInput() {
        final var mesh = new TriangleMesh3D(SQUARE_COORDINATES, SQUARE_INDICES);
        mesh.setTriangleGroups(new int[]{0, 1});

        TriangleGroupSplitter.split(mesh);

        assertArrayEquals(SQUARE_COORDINATES, mesh.getCoordinates());
        assertArrayEquals(SQUARE_INDICES, mesh.getIndices());
        assertArrayEquals(new int[]{0, 1}, mesh.getTriangleGroups());
    }

    /**
     * A mesh without groups has no vertex groups.
     */
    @Test
    void vertexGroups_whenMeshHasNoGroups_returnsNull() {
        final var mesh = new TriangleMesh3D(SQUARE_COORDINATES, SQUARE_INDICES);

        assertNull(TriangleGroupSplitter.vertexGroups(mesh));
    }
}
