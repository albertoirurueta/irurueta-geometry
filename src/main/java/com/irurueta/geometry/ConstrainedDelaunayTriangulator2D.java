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

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Boundary preserving, near-Delaunay triangulator of simple 2D polygons (convex or concave).
 * <p>
 * The polygon is first triangulated using ear clipping ({@link VanGoghTriangulator2D}), which preserves the
 * polygon boundary. Then an iterative Lawson edge-flip pass is run over interior diagonals only (polygon boundary
 * edges are locked and never flipped): a diagonal is flipped when the vertex opposite to it in the adjacent
 * triangle lies strictly inside the circumcircle and the quadrilateral formed by both triangles is strictly
 * convex. No Steiner points are added, so the result is Delaunay only where the polygon boundary allows it.
 * <p>
 * Reference: Mei, Tipper, Xu, "Ear-clipping Based Algorithms of Generating High-quality Polygon Triangulation"
 * (arXiv:1212.6038).
 * <p>
 * Vertices are always considered as an ordered polygon boundary (like {@link VanGoghTriangulator2D}).
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
public class ConstrainedDelaunayTriangulator2D extends Triangulator2D {

    /**
     * Relative tolerance (respect to the squared polygon scale) of the minimum area of flipped triangles.
     */
    private static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Factor multiplying the number of triangles to obtain the maximum number of flip sweeps.
     */
    private static final int SWEEPS_PER_TRIANGLE = 10;

    /**
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles preserving its boundary.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon) throws TriangulatorException {
        return triangulate(polygon.getVertices(), null);
    }

    /**
     * Triangulates a polygon formed by provided ordered vertices preserving its boundary.
     *
     * @param vertices List of points considered as ordered vertices of a polygon.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, degenerate polygon or numerical instability).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a polygon formed by provided ordered vertices preserving its boundary.
     *
     * @param vertices List of points considered as ordered vertices of a polygon.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first),
     *                 counter-clockwise. If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated. Triangles use the original
     * vertex instances.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, degenerate polygon or numerical instability).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        final var x = new double[n];
        final var y = new double[n];
        var minX = Double.MAX_VALUE;
        var maxX = -Double.MAX_VALUE;
        var minY = Double.MAX_VALUE;
        var maxY = -Double.MAX_VALUE;
        for (var i = 0; i < n; i++) {
            x[i] = vertices.get(i).getInhomX();
            y[i] = vertices.get(i).getInhomY();
            minX = Math.min(minX, x[i]);
            maxX = Math.max(maxX, x[i]);
            minY = Math.min(minY, y[i]);
            maxY = Math.max(maxY, y[i]);
        }
        final var scale = Math.max(maxX - minX, maxY - minY);
        final var minArea = RELATIVE_TOLERANCE * scale * scale;

        final var earIndices = earClip(vertices, x, y);
        final var tris = new ArrayList<int[]>(earIndices.size());
        for (final var t : earIndices) {
            final var tri = t.clone();
            if (area(x, y, tri[0], tri[1], tri[2]) < 0.0) {
                tri[1] = t[2];
                tri[2] = t[1];
            }
            tris.add(tri);
        }

        final Set<Long> locked = new HashSet<>();
        for (var i = 0; i < n; i++) {
            locked.add(undirectedKey(i, (i + 1) % n));
        }

        flip(tris, locked, x, y, minArea);

        final var result = new ArrayList<Triangle2D>(tris.size());
        if (indices != null) {
            indices.clear();
        }
        for (final var tri : tris) {
            result.add(new Triangle2D(vertices.get(tri[0]), vertices.get(tri[1]), vertices.get(tri[2])));
            if (indices != null) {
                indices.add(tri);
            }
        }
        return result;
    }

    /**
     * Triangulates the polygon using ear clipping, which requires counter-clockwise vertices. Clockwise polygons
     * are reversed and the resulting indices are mapped back to the original order.
     *
     * @param vertices polygon vertices.
     * @param x        X coordinates of vertices.
     * @param y        Y coordinates of vertices.
     * @return index triplets of the original vertices of each triangle.
     * @throws TriangulatorException if ear clipping fails.
     */
    private static List<int[]> earClip(final List<Point2D> vertices, final double[] x, final double[] y)
            throws TriangulatorException {
        final var n = x.length;
        var polygonArea = 0.0;
        for (var i = 0; i < n; i++) {
            final var j = (i + 1) % n;
            polygonArea += x[i] * y[j] - x[j] * y[i];
        }

        final var earIndices = new ArrayList<int[]>();
        if (polygonArea >= 0.0) {
            new VanGoghTriangulator2D().triangulate(vertices, earIndices);
            return earIndices;
        }

        final var reversed = new ArrayList<Point2D>(n);
        for (var i = n - 1; i >= 0; i--) {
            reversed.add(vertices.get(i));
        }
        new VanGoghTriangulator2D().triangulate(reversed, earIndices);
        for (final var tri : earIndices) {
            for (var k = 0; k < 3; k++) {
                tri[k] = n - 1 - tri[k];
            }
        }
        return earIndices;
    }

    /**
     * Runs the Lawson flip loop over unlocked edges. Triangles must be counter-clockwise.
     *
     * @param tris    triangles as vertex index triplets, modified in place.
     * @param locked  keys of boundary edges that cannot be flipped.
     * @param x       X coordinates of vertices.
     * @param y       Y coordinates of vertices.
     * @param minArea minimum area of triangles resulting of a flip.
     */
    private static void flip(final List<int[]> tris, final Set<Long> locked, final double[] x,
                             final double[] y, final double minArea) {
        final Map<Long, Integer> edges = new HashMap<>();
        for (var t = 0; t < tris.size(); t++) {
            addEdges(edges, tris.get(t), t);
        }

        final var maxSweeps = SWEEPS_PER_TRIANGLE * tris.size();
        for (var sweep = 0; sweep < maxSweeps; sweep++) {
            var flipped = false;
            for (var t = 0; t < tris.size(); t++) {
                for (var k = 0; k < 3; k++) {
                    if (tryFlip(tris, edges, locked, x, y, minArea, t, k)) {
                        flipped = true;
                        break;
                    }
                }
            }
            if (!flipped) {
                break;
            }
        }
    }

    /**
     * Flips the edge of a triangle if it is not locked, the opposite vertex of the adjacent triangle lies strictly
     * inside its circumcircle and the quadrilateral is strictly convex.
     *
     * @param tris    triangles.
     * @param edges   directed edges to triangle index map.
     * @param locked  locked edges.
     * @param x       X coordinates of vertices.
     * @param y       Y coordinates of vertices.
     * @param minArea minimum area of resulting triangles.
     * @param t       triangle index.
     * @param k       edge position within the triangle.
     * @return true if the edge was flipped.
     */
    private static boolean tryFlip(final List<int[]> tris, final Map<Long, Integer> edges,
                                   final Set<Long> locked, final double[] x, final double[] y,
                                   final double minArea, final int t, final int k) {
        final var tri = tris.get(t);
        final var i = tri[k];
        final var j = tri[(k + 1) % 3];
        final var a = tri[(k + 2) % 3];
        if (locked.contains(undirectedKey(i, j))) {
            return false;
        }
        final var u = edges.get(key(j, i));
        if (u == null) {
            return false;
        }
        final var other = tris.get(u);
        var b = -1;
        for (final var v : other) {
            if (v != i && v != j) {
                b = v;
            }
        }
        // inCircle is the in-circle predicate shared with the pure Delaunay algorithm
        if (DelaunayEngine.inCircle(x[i], y[i], x[j], y[j], x[a], y[a], x[b], y[b]) <= 0.0
                || area(x, y, i, b, a) <= minArea || area(x, y, b, j, a) <= minArea) {
            return false;
        }

        removeEdges(edges, tri);
        removeEdges(edges, other);
        final var first = new int[]{i, b, a};
        final var second = new int[]{b, j, a};
        tris.set(t, first);
        tris.set(u, second);
        addEdges(edges, first, t);
        addEdges(edges, second, u);
        return true;
    }

    /**
     * Registers the directed edges of a triangle.
     *
     * @param edges edges map.
     * @param tri   triangle.
     * @param t     triangle index.
     */
    private static void addEdges(final Map<Long, Integer> edges, final int[] tri, final int t) {
        for (var k = 0; k < 3; k++) {
            edges.put(key(tri[k], tri[(k + 1) % 3]), t);
        }
    }

    /**
     * Removes the directed edges of a triangle.
     *
     * @param edges edges map.
     * @param tri   triangle.
     */
    private static void removeEdges(final Map<Long, Integer> edges, final int[] tri) {
        for (var k = 0; k < 3; k++) {
            edges.remove(key(tri[k], tri[(k + 1) % 3]));
        }
    }

    /**
     * Computes twice the signed area of a triangle.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @param i first vertex.
     * @param j second vertex.
     * @param k third vertex.
     * @return twice the signed area.
     */
    private static double area(final double[] x, final double[] y, final int i, final int j, final int k) {
        return (x[j] - x[i]) * (y[k] - y[i]) - (x[k] - x[i]) * (y[j] - y[i]);
    }

    /**
     * Builds the key of a directed edge.
     *
     * @param i start vertex.
     * @param j end vertex.
     * @return key.
     */
    private static long key(final int i, final int j) {
        return ((long) i << 32) | (j & 0xffffffffL);
    }

    /**
     * Builds the key of an undirected edge.
     *
     * @param i first vertex.
     * @param j second vertex.
     * @return key.
     */
    private static long undirectedKey(final int i, final int j) {
        return i < j ? key(i, j) : key(j, i);
    }
}
