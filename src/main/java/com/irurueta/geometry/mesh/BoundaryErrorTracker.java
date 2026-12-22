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

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Keeps every original boundary vertex of a mesh being simplified assigned to a current boundary edge, so that a
 * collapse can be rejected when it would leave one of them farther than a maximum error from the boundary.
 * <p>
 * It complements {@link CollapseErrorTracker}, which only checks distances to the surface: an area covering a hole or a
 * concave part of the boundary contains all the original vertices, so it would be accepted.
 * <p>
 * A collapse is first tried with {@link #test(int, int, double[])} and, if accepted, applied with
 * {@link #commit(int, int)}. Edge flips do not need to be tracked, because they only change interior edges.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class BoundaryErrorTracker {

    /**
     * Shared list of edges without assigned vertices.
     */
    private static final int[] NONE = new int[0];

    /**
     * Mesh being simplified.
     */
    private final CollapseMesh mesh;

    /**
     * Square of the maximum error.
     */
    private final double squaredMaximumError;

    /**
     * Original positions (x, y, z) of the vertices.
     */
    private final double[] points;

    /**
     * Original boundary vertices assigned to each boundary edge having any. It is never iterated.
     */
    private final Map<Long, int[]> assigned = new HashMap<>();

    /**
     * Boundary edges replaced by the tested collapse.
     */
    private final List<Long> testedEdges = new ArrayList<>();

    /**
     * Vertices joined to the merged vertex by a boundary edge after the tested collapse.
     */
    private int[] survivors = NONE;

    /**
     * Number of surviving boundary edges.
     */
    private int survivorCount;

    /**
     * Vertices assigned to each surviving boundary edge by the tested collapse.
     */
    private int[][] pending = new int[0][];

    /**
     * Scratch position of a vertex.
     */
    private final double[] end = new double[3];

    /**
     * Constructor. Assigns every boundary vertex to one of its boundary edges.
     *
     * @param mesh         mesh before any change.
     * @param maximumError maximum distance from an original boundary vertex to the boundary.
     */
    BoundaryErrorTracker(final CollapseMesh mesh, final double maximumError) {
        this.mesh = mesh;
        squaredMaximumError = maximumError * maximumError;

        final var vertices = mesh.vertexCount();
        points = new double[3 * vertices];
        for (var v = 0; v < vertices; v++) {
            mesh.position(v, end);
            System.arraycopy(end, 0, points, 3 * v, 3);
            if (mesh.isBoundary(v)) {
                assignToFirstEdge(v);
            }
        }
    }

    /**
     * Checks whether collapsing an edge keeps the original boundary vertices of the affected boundary edges within the
     * maximum error of the resulting ones. It must be called before the mesh is changed.
     *
     * @param p        end of the edge that remains.
     * @param q        end of the edge that is removed.
     * @param position position of the merged vertex.
     * @return {@code true} if the collapse keeps all those vertices within the maximum error.
     */
    boolean test(final int p, final int q, final double[] position) {
        testedEdges.clear();
        survivorCount = 0;
        if (!mesh.isBoundary(p) && !mesh.isBoundary(q)) {
            return true;
        }

        final var ringP = mesh.neighbors(p);
        final var ringQ = mesh.neighbors(q);
        if (survivors.length < ringP.length + ringQ.length) {
            survivors = new int[2 * (ringP.length + ringQ.length)];
        }
        for (final var u : ringP) {
            final var triangles = mesh.edgeTriangleCount(p, u);
            if (triangles == 1) {
                testedEdges.add(key(p, u));
            }
            if (u != q) {
                addSurvivor(u, triangles, mesh.edgeTriangleCount(q, u));
            }
        }
        for (final var u : ringQ) {
            if (u == p) {
                continue;
            }
            final var triangles = mesh.edgeTriangleCount(q, u);
            if (triangles == 1) {
                testedEdges.add(key(q, u));
            }
            if (mesh.edgeTriangleCount(p, u) == 0) {
                addSurvivor(u, triangles, 0);
            }
        }

        pending = new int[survivorCount][];
        Arrays.fill(pending, NONE);
        for (final var edge : testedEdges) {
            for (final var point : assigned.getOrDefault(edge, NONE)) {
                final var target = closest(point, position);
                if (target < 0) {
                    return false;
                }
                final var list = pending[target];
                pending[target] = Arrays.copyOf(list, list.length + 1);
                pending[target][list.length] = point;
            }
        }
        return true;
    }

    /**
     * Reassigns the vertices as computed by the last successful call to {@link #test(int, int, double[])}.
     *
     * @param p end of the edge that remains.
     * @param q end of the edge that is removed.
     */
    void commit(final int p, final int q) {
        for (final var edge : testedEdges) {
            assigned.remove(edge);
        }
        for (var i = 0; i < survivorCount; i++) {
            if (pending[i].length > 0) {
                assigned.put(key(p, survivors[i]), pending[i]);
            }
        }
        assigned.remove(key(p, q));
    }

    /**
     * Gets the number of original boundary vertices assigned to an edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return number of assigned vertices.
     */
    int assignedCount(final int p, final int q) {
        return assigned.getOrDefault(key(p, q), NONE).length;
    }

    /**
     * Assigns a boundary vertex to the first of its boundary edges.
     *
     * @param v boundary vertex.
     */
    private void assignToFirstEdge(final int v) {
        for (final var u : mesh.neighbors(v)) {
            if (mesh.edgeTriangleCount(v, u) == 1) {
                final var list = assigned.getOrDefault(key(v, u), NONE);
                final var extended = Arrays.copyOf(list, list.length + 1);
                extended[list.length] = v;
                assigned.put(key(v, u), extended);
                return;
            }
        }
    }

    /**
     * Adds the edge from the merged vertex to another one, if it is on the boundary after the collapse. When the vertex
     * is a neighbor of both ends, it is opposite to the collapsed edge, whose triangle disappears from both edges.
     *
     * @param u              neighbor of the merged vertex.
     * @param triangles      number of triangles of the edge from one end.
     * @param otherTriangles number of triangles of the edge from the other end.
     */
    private void addSurvivor(final int u, final int triangles, final int otherTriangles) {
        final var removed = otherTriangles > 0 ? 2 : 0;
        if (triangles + otherTriangles - removed == 1) {
            survivors[survivorCount++] = u;
        }
    }

    /**
     * Finds the surviving boundary edge closest to an original vertex.
     *
     * @param point    vertex.
     * @param position position of the merged vertex, where all surviving edges start.
     * @return position of the closest edge, or -1 if all are farther than the maximum error.
     */
    private int closest(final int point, final double[] position) {
        var best = Double.POSITIVE_INFINITY;
        var result = -1;
        for (var i = 0; i < survivorCount && best > 0.0; i++) {
            mesh.position(survivors[i], end);
            final var distance = TriangleDistance.squaredDistanceToSegment(points[3 * point] - position[0],
                    points[3 * point + 1] - position[1], points[3 * point + 2] - position[2], end[0] - position[0],
                    end[1] - position[1], end[2] - position[2]);
            if (distance <= squaredMaximumError && distance < best) {
                best = distance;
                result = i;
            }
        }
        return result;
    }

    /**
     * Gets the key of an edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return a value identifying the edge regardless of the order of its ends.
     */
    private static long key(final int p, final int q) {
        return ((long) Math.min(p, q) << Integer.SIZE) | Math.max(p, q);
    }
}
