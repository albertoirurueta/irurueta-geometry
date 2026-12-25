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

import java.util.Arrays;
import java.util.HashMap;

/**
 * Splits the vertices of a {@link TriangleMesh3D} that are shared by triangles of several groups, so that every vertex
 * is used by the triangles of a single group.
 */
final class TriangleGroupSplitter {

    /**
     * Constructor. Prevents instantiation.
     */
    private TriangleGroupSplitter() {
    }

    /**
     * Splits the vertices shared by several groups. The first group using a vertex (in triangle and corner order) keeps
     * it, and every other group gets its own copy of it, with all its attributes, appended after the vertices of the
     * provided mesh in the order in which they are first needed. The order of triangles and corners, and the groups,
     * do not change. The provided mesh is not modified.
     *
     * @param mesh mesh to be split.
     * @return provided instance when it has no groups or no vertex is shared by two groups, otherwise a new mesh.
     * @throws NullPointerException if provided mesh is {@code null}.
     */
    static TriangleMesh3D split(final TriangleMesh3D mesh) {
        final var groups = mesh.getTriangleGroups();
        if (groups == null) {
            return mesh;
        }

        final var indices = mesh.getIndices();
        final var numVertices = mesh.getNumberOfVertices();
        final var used = new boolean[numVertices];
        final var owners = new int[numVertices];
        // vertex copied by each appended vertex: there is at most one per corner
        final var copied = new int[indices.length];
        // copy of each (vertex, group) pair. It is only used for lookups, so its iteration order is irrelevant
        final var copies = new HashMap<Long, Integer>();
        var numCopies = 0;
        for (var corner = 0; corner < indices.length; corner++) {
            final var vertex = indices[corner];
            final var group = groups[corner / TriangleMesh3D.VERTICES_PER_TRIANGLE];
            if (!used[vertex]) {
                used[vertex] = true;
                owners[vertex] = group;
            } else if (owners[vertex] != group) {
                final var key = Long.valueOf((long) vertex << Integer.SIZE | Integer.toUnsignedLong(group));
                var copy = copies.get(key);
                if (copy == null) {
                    copy = numVertices + numCopies;
                    copied[numCopies] = vertex;
                    numCopies++;
                    copies.put(key, copy);
                }
                indices[corner] = copy;
            }
        }

        return numCopies == 0 ? mesh : build(mesh, indices, groups, copied, numCopies);
    }

    /**
     * Gets the group of each vertex of a mesh whose vertices are not shared by several groups, such as the ones returned
     * by {@link #split(TriangleMesh3D)}.
     *
     * @param splitMesh mesh already split.
     * @return group of each vertex (0 for vertices not used by any triangle), or {@code null} when the mesh has no
     * groups.
     * @throws NullPointerException if provided mesh is {@code null}.
     */
    static int[] vertexGroups(final TriangleMesh3D splitMesh) {
        final var groups = splitMesh.getTriangleGroups();
        if (groups == null) {
            return null;
        }

        final var indices = splitMesh.getIndices();
        final var result = new int[splitMesh.getNumberOfVertices()];
        for (var corner = 0; corner < indices.length; corner++) {
            result[indices[corner]] = groups[corner / TriangleMesh3D.VERTICES_PER_TRIANGLE];
        }
        return result;
    }

    /**
     * Builds the split mesh.
     *
     * @param mesh      mesh being split.
     * @param indices   indices of the split mesh.
     * @param groups    triangle groups.
     * @param copied    vertex of the input mesh copied by each appended vertex.
     * @param numCopies number of appended vertices.
     * @return the split mesh.
     */
    private static TriangleMesh3D build(final TriangleMesh3D mesh, final int[] indices, final int[] groups,
                                        final int[] copied, final int numCopies) {
        final var colorComponents = mesh.getColorComponents();
        final var result = new TriangleMesh3D(
                append(mesh.getCoordinates(), TriangleMesh3D.COORDINATES_PER_VERTEX, copied, numCopies), indices,
                append(mesh.getNormals(), TriangleMesh3D.NORMAL_COMPONENTS, copied, numCopies),
                append(mesh.getColors(), colorComponents, copied, numCopies), colorComponents,
                append(mesh.getTextureCoordinates(), TriangleMesh3D.TEXTURE_COMPONENTS, copied, numCopies),
                append(mesh.getTextureCoordinates2(), TriangleMesh3D.TEXTURE_COMPONENTS, copied, numCopies));
        result.setTriangleGroups(groups);
        final var extraComponents = mesh.getExtraAttributeComponents();
        result.setExtraAttributes(append(mesh.getExtraAttributes(), extraComponents, copied, numCopies),
                extraComponents);
        return result;
    }

    /**
     * Appends the values of the copied vertices to an array of vertex attributes.
     *
     * @param values     values of the input vertices, or {@code null} when not available.
     * @param components number of values per vertex.
     * @param copied     vertex copied by each appended vertex.
     * @param numCopies  number of appended vertices.
     * @return the extended array, or {@code null} when the values are not available.
     */
    private static double[] append(final double[] values, final int components, final int[] copied,
                                   final int numCopies) {
        if (values == null) {
            return null;
        }
        final var result = Arrays.copyOf(values, values.length + numCopies * components);
        fill(result, values.length, components, copied, numCopies);
        return result;
    }

    /**
     * Appends the values of the copied vertices to an array of vertex attributes.
     *
     * @param values     values of the input vertices, or {@code null} when not available.
     * @param components number of values per vertex.
     * @param copied     vertex copied by each appended vertex.
     * @param numCopies  number of appended vertices.
     * @return the extended array, or {@code null} when the values are not available.
     */
    private static float[] append(final float[] values, final int components, final int[] copied,
                                  final int numCopies) {
        if (values == null) {
            return null;
        }
        final var result = Arrays.copyOf(values, values.length + numCopies * components);
        fill(result, values.length, components, copied, numCopies);
        return result;
    }

    /**
     * Fills the appended part of an array of vertex attributes.
     *
     * @param array      array of primitive values to be filled.
     * @param start      position of the first appended value.
     * @param components number of values per vertex.
     * @param copied     vertex copied by each appended vertex.
     * @param numCopies  number of appended vertices.
     */
    private static void fill(final Object array, final int start, final int components, final int[] copied,
                             final int numCopies) {
        for (var i = 0; i < numCopies; i++) {
            System.arraycopy(array, copied[i] * components, array, start + i * components, components);
        }
    }
}
