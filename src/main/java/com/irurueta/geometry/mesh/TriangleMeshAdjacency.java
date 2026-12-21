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

import com.irurueta.sorting.Sorter;
import com.irurueta.sorting.SortingException;

import java.io.Serializable;
import java.util.Arrays;

/**
 * Adjacency information of an indexed triangle mesh, stored as an edge table.
 * <p>
 * Every distinct edge is stored once, together with all the triangles that contain it, so edges shared by more than
 * two triangles are completely described. Half-edge {@code h = 3 * t + k} of triangle {@code t} goes from
 * {@code indices[h]} to {@code indices[3 * t + (k + 1) % 3]}.
 * <p>
 * Triangles that repeat a vertex index are skipped: they have no edges, are not listed around their vertices and
 * belong to component {@code -1}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance
 * reasons.
 */
final class TriangleMeshAdjacency implements Serializable {

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Number of vertices of a triangle.
     */
    private static final int SIDES = 3;

    /**
     * Lower and higher vertex of each edge, sorted by lower and then by higher.
     */
    private final int[] edgeVertices;

    /**
     * Start of each edge in {@link #edgeHalfEdges}.
     */
    private final int[] edgeOffsets;

    /**
     * Half-edges of each edge.
     */
    private final int[] edgeHalfEdges;

    /**
     * Edge of each half-edge, or -1 for skipped triangles.
     */
    private final int[] halfEdgeEdges;

    /**
     * Start of each vertex in {@link #vertexTriangles}.
     */
    private final int[] vertexOffsets;

    /**
     * Triangles around each vertex.
     */
    private final int[] vertexTriangles;

    /**
     * Component of each triangle, or -1 for skipped triangles.
     */
    private final int[] triangleComponents;

    /**
     * Number of edges that belong to exactly one triangle.
     */
    private final int numberOfBoundaryEdges;

    /**
     * Number of connected components.
     */
    private final int numberOfComponents;

    /**
     * Indicates whether the mesh is manifold.
     */
    private final boolean manifold;

    /**
     * Builds the adjacency of a set of triangles. The indices are read and no reference to them is kept.
     *
     * @param indices          triangle indices (three per triangle), all of them between 0 and
     *                         {@code numberOfVertices - 1}.
     * @param numberOfVertices number of vertices of the mesh.
     */
    TriangleMeshAdjacency(final int[] indices, final int numberOfVertices) {
        final var numTriangles = indices.length / SIDES;

        // valid half-edges
        final var valid = new boolean[numTriangles];
        var numHalfEdges = 0;
        for (var t = 0; t < numTriangles; t++) {
            final var a = indices[SIDES * t];
            final var b = indices[SIDES * t + 1];
            final var c = indices[SIDES * t + 2];
            if (a != b && b != c && a != c) {
                valid[t] = true;
                numHalfEdges += SIDES;
            }
        }

        // one key per half-edge: (lower << 32) | higher
        final var keys = new long[numHalfEdges];
        final var halfEdgeIds = new int[numHalfEdges];
        var pos = 0;
        for (var t = 0; t < numTriangles; t++) {
            if (!valid[t]) {
                continue;
            }
            for (var k = 0; k < SIDES; k++) {
                final var from = indices[SIDES * t + k];
                final var to = indices[SIDES * t + (k + 1) % SIDES];
                keys[pos] = ((long) Math.min(from, to) << Integer.SIZE) | Math.max(from, to);
                halfEdgeIds[pos] = SIDES * t + k;
                pos++;
            }
        }

        final var order = sortKeys(keys);

        // group equal keys into edges
        halfEdgeEdges = new int[SIDES * numTriangles];
        Arrays.fill(halfEdgeEdges, -1);
        edgeHalfEdges = new int[numHalfEdges];
        var numEdges = 0;
        for (var i = 0; i < numHalfEdges; i++) {
            if (i == 0 || keys[i] != keys[i - 1]) {
                numEdges++;
            }
        }
        edgeVertices = new int[2 * numEdges];
        edgeOffsets = new int[numEdges + 1];
        var edge = -1;
        var boundary = 0;
        var nonManifoldEdge = false;
        for (var i = 0; i < numHalfEdges; i++) {
            if (i == 0 || keys[i] != keys[i - 1]) {
                edge++;
                edgeOffsets[edge] = i;
                edgeVertices[2 * edge] = (int) (keys[i] >>> Integer.SIZE);
                edgeVertices[2 * edge + 1] = (int) (keys[i] & 0xFFFFFFFFL);
            }
            final var halfEdge = halfEdgeIds[order[i]];
            edgeHalfEdges[i] = halfEdge;
            halfEdgeEdges[halfEdge] = edge;
        }
        edgeOffsets[numEdges] = numHalfEdges;
        for (var e = 0; e < numEdges; e++) {
            Arrays.sort(edgeHalfEdges, edgeOffsets[e], edgeOffsets[e + 1]);
            final var count = edgeOffsets[e + 1] - edgeOffsets[e];
            if (count == 1) {
                boundary++;
            } else if (count > 2) {
                nonManifoldEdge = true;
            }
        }
        numberOfBoundaryEdges = boundary;

        // triangles around each vertex (counting sort)
        vertexOffsets = new int[numberOfVertices + 1];
        for (var t = 0; t < numTriangles; t++) {
            if (valid[t]) {
                for (var k = 0; k < SIDES; k++) {
                    vertexOffsets[indices[SIDES * t + k] + 1]++;
                }
            }
        }
        for (var v = 0; v < numberOfVertices; v++) {
            vertexOffsets[v + 1] += vertexOffsets[v];
        }
        vertexTriangles = new int[numHalfEdges];
        final var next = Arrays.copyOf(vertexOffsets, numberOfVertices);
        for (var t = 0; t < numTriangles; t++) {
            if (valid[t]) {
                for (var k = 0; k < SIDES; k++) {
                    vertexTriangles[next[indices[SIDES * t + k]]++] = t;
                }
            }
        }

        // connected components through shared edges
        final var parent = new int[numTriangles];
        for (var t = 0; t < numTriangles; t++) {
            parent[t] = t;
        }
        for (var e = 0; e < numEdges; e++) {
            final var first = edgeHalfEdges[edgeOffsets[e]] / SIDES;
            for (var i = edgeOffsets[e] + 1; i < edgeOffsets[e + 1]; i++) {
                union(parent, first, edgeHalfEdges[i] / SIDES);
            }
        }
        triangleComponents = new int[numTriangles];
        final var labels = new int[numTriangles];
        Arrays.fill(labels, -1);
        var components = 0;
        for (var t = 0; t < numTriangles; t++) {
            if (!valid[t]) {
                triangleComponents[t] = -1;
                continue;
            }
            final var root = find(parent, t);
            if (labels[root] < 0) {
                labels[root] = components++;
            }
            triangleComponents[t] = labels[root];
        }
        numberOfComponents = components;

        manifold = !nonManifoldEdge && areVertexFansConnected(indices, numberOfVertices);
    }

    /**
     * Copy constructor. Every array is cloned.
     *
     * @param other instance to copy from.
     */
    TriangleMeshAdjacency(final TriangleMeshAdjacency other) {
        edgeVertices = other.edgeVertices.clone();
        edgeOffsets = other.edgeOffsets.clone();
        edgeHalfEdges = other.edgeHalfEdges.clone();
        halfEdgeEdges = other.halfEdgeEdges.clone();
        vertexOffsets = other.vertexOffsets.clone();
        vertexTriangles = other.vertexTriangles.clone();
        triangleComponents = other.triangleComponents.clone();
        numberOfBoundaryEdges = other.numberOfBoundaryEdges;
        numberOfComponents = other.numberOfComponents;
        manifold = other.manifold;
    }

    /**
     * Gets the number of distinct edges.
     *
     * @return number of edges.
     */
    int getNumberOfEdges() {
        return edgeVertices.length / 2;
    }

    /**
     * Gets the vertices of every edge.
     *
     * @return copy of the (lower, higher) vertex pairs, sorted by lower and then higher.
     */
    int[] getEdgeVertices() {
        return edgeVertices.clone();
    }

    /**
     * Finds an edge.
     *
     * @param vertex1 first vertex.
     * @param vertex2 second vertex.
     * @return index of the edge, or -1 if the vertices are not joined by an edge.
     */
    int findEdge(final int vertex1, final int vertex2) {
        final var lower = Math.min(vertex1, vertex2);
        final var higher = Math.max(vertex1, vertex2);
        var lo = 0;
        var hi = getNumberOfEdges() - 1;
        while (lo <= hi) {
            final var mid = (lo + hi) >>> 1;
            final var midLower = edgeVertices[2 * mid];
            final var midHigher = edgeVertices[2 * mid + 1];
            if (midLower < lower || (midLower == lower && midHigher < higher)) {
                lo = mid + 1;
            } else if (midLower == lower && midHigher == higher) {
                return mid;
            } else {
                hi = mid - 1;
            }
        }
        return -1;
    }

    /**
     * Gets the triangles that contain an edge.
     *
     * @param edge edge index.
     * @return triangles of the edge, in increasing order.
     */
    int[] getEdgeTriangles(final int edge) {
        final var start = edgeOffsets[edge];
        final var result = new int[edgeOffsets[edge + 1] - start];
        for (var i = 0; i < result.length; i++) {
            result[i] = edgeHalfEdges[start + i] / SIDES;
        }
        return result;
    }

    /**
     * Gets the triangles around a vertex.
     *
     * @param vertex vertex index.
     * @return triangles around the vertex, in increasing order.
     */
    int[] getVertexTriangles(final int vertex) {
        return Arrays.copyOfRange(vertexTriangles, vertexOffsets[vertex], vertexOffsets[vertex + 1]);
    }

    /**
     * Gets the vertices joined to a vertex by an edge.
     *
     * @param vertex vertex index.
     * @return sorted neighbours without repeats.
     */
    int[] getVertexNeighbors(final int vertex) {
        final var start = vertexOffsets[vertex];
        final var end = vertexOffsets[vertex + 1];
        final var tmp = new int[2 * (end - start)];
        var count = 0;
        for (var i = start; i < end; i++) {
            final var triangle = vertexTriangles[i];
            for (var k = 0; k < SIDES; k++) {
                final var edge = halfEdgeEdges[SIDES * triangle + k];
                final var lower = edgeVertices[2 * edge];
                final var higher = edgeVertices[2 * edge + 1];
                if (lower == vertex) {
                    tmp[count++] = higher;
                } else if (higher == vertex) {
                    tmp[count++] = lower;
                }
            }
        }
        Arrays.sort(tmp, 0, count);
        var unique = 0;
        for (var i = 0; i < count; i++) {
            if (i == 0 || tmp[i] != tmp[i - 1]) {
                tmp[unique++] = tmp[i];
            }
        }
        return Arrays.copyOf(tmp, unique);
    }

    /**
     * Gets the edges that belong to exactly one triangle.
     *
     * @return two vertices (lower, higher) per boundary edge.
     */
    int[] getBoundaryEdges() {
        final var result = new int[2 * numberOfBoundaryEdges];
        var pos = 0;
        for (var e = 0; e < getNumberOfEdges(); e++) {
            if (edgeOffsets[e + 1] - edgeOffsets[e] == 1) {
                result[pos++] = edgeVertices[2 * e];
                result[pos++] = edgeVertices[2 * e + 1];
            }
        }
        return result;
    }

    /**
     * Gets the number of edges that belong to exactly one triangle.
     *
     * @return number of boundary edges.
     */
    int getNumberOfBoundaryEdges() {
        return numberOfBoundaryEdges;
    }

    /**
     * Indicates whether the mesh is manifold.
     *
     * @return true if no edge has more than two triangles and the triangles around every vertex form one fan.
     */
    boolean isManifold() {
        return manifold;
    }

    /**
     * Indicates whether the mesh is closed.
     *
     * @return true if there is at least one edge and no boundary edge.
     */
    boolean isClosed() {
        return getNumberOfEdges() > 0 && numberOfBoundaryEdges == 0;
    }

    /**
     * Gets the number of connected components.
     *
     * @return number of components.
     */
    int getNumberOfComponents() {
        return numberOfComponents;
    }

    /**
     * Gets the component of every triangle.
     *
     * @return copy of the components, -1 for skipped triangles.
     */
    int[] getTriangleComponents() {
        return triangleComponents.clone();
    }

    /**
     * Sorts the keys in place.
     * Uses irurueta-sorting, which sorts primitive {@code long} arrays and returns the original positions.
     *
     * @param keys keys to be sorted.
     * @return original position of each sorted key.
     */
    private static int[] sortKeys(final long[] keys) {
        if (keys.length == 0) {
            return new int[0];
        }
        try {
            return Sorter.create().sortWithIndices(keys);
        } catch (final SortingException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Checks that the triangles around every vertex form a single group when joined through the edges that
     * contain that vertex.
     *
     * @param indices          triangle indices.
     * @param numberOfVertices number of vertices.
     * @return true if every vertex has a single fan.
     */
    private boolean areVertexFansConnected(final int[] indices, final int numberOfVertices) {
        final var position = new int[triangleComponents.length];
        for (var v = 0; v < numberOfVertices; v++) {
            final var start = vertexOffsets[v];
            final var count = vertexOffsets[v + 1] - start;
            if (count < 2) {
                continue;
            }
            final var local = new int[count];
            for (var i = 0; i < count; i++) {
                local[i] = i;
                position[vertexTriangles[start + i]] = i;
            }
            var groups = count;
            for (var i = 0; i < count; i++) {
                final var triangle = vertexTriangles[start + i];
                var corner = 0;
                while (indices[SIDES * triangle + corner] != v) {
                    corner++;
                }
                final var edge1 = halfEdgeEdges[SIDES * triangle + corner];
                final var edge2 = halfEdgeEdges[SIDES * triangle + (corner + SIDES - 1) % SIDES];
                groups -= joinEdge(local, position, edge1, i);
                groups -= joinEdge(local, position, edge2, i);
            }
            if (groups != 1) {
                return false;
            }
        }
        return true;
    }

    /**
     * Joins all the triangles of an edge with a triangle around a vertex.
     *
     * @param local    union-find over the triangles around the vertex.
     * @param position position of each triangle in the list of triangles around the vertex.
     * @param edge     edge index.
     * @param item     position of the triangle to join with.
     * @return number of unions that merged different groups.
     */
    private int joinEdge(final int[] local, final int[] position, final int edge, final int item) {
        var merged = 0;
        for (var i = edgeOffsets[edge]; i < edgeOffsets[edge + 1]; i++) {
            if (union(local, item, position[edgeHalfEdges[i] / SIDES])) {
                merged++;
            }
        }
        return merged;
    }

    /**
     * Finds the root of an element of a union-find structure.
     *
     * @param parent parents.
     * @param item   element.
     * @return root.
     */
    private static int find(final int[] parent, final int item) {
        var current = item;
        while (parent[current] != current) {
            parent[current] = parent[parent[current]];
            current = parent[current];
        }
        return current;
    }

    /**
     * Joins two elements of a union-find structure.
     *
     * @param parent parents.
     * @param a      first element.
     * @param b      second element.
     * @return true if they were in different groups.
     */
    private static boolean union(final int[] parent, final int a, final int b) {
        final var rootA = find(parent, a);
        final var rootB = find(parent, b);
        if (rootA == rootB) {
            return false;
        }
        parent[Math.max(rootA, rootB)] = Math.min(rootA, rootB);
        return true;
    }
}
