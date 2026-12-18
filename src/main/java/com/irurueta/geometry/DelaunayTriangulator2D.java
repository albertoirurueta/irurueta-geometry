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

import com.irurueta.algebra.RobustPredicates;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Triangulator of 2D point sets using a Delaunay triangulation.
 * <p>
 * The implementation is a port of the algorithm described in the Delaunay triangulation section of Numerical
 * Recipes 3rd edition (Press et al., 2007, {@code delaunay.h}): a super-triangle, random order insertion,
 * a triangle tree with daughters and edge flips using an in-circle test, with fuzzing of degenerate points.
 * <p>
 * Semantics:
 * <ul>
 *     <li>The {@link #triangulate(List)} and {@link #triangulate(List, List)} overloads always treat the list as
 *     an unordered point set. The result is the Delaunay triangulation of the convex hull of the points (triangles
 *     are counter-clockwise and satisfy the empty circumcircle property).</li>
 *     <li>{@link #triangulate(Polygon2D)} first checks whether the polygon is convex. A convex polygon is
 *     triangulated with the pure algorithm (the convex hull is the polygon itself, so its boundary is preserved).
 *     A non-convex polygon cannot be triangulated by a pure Delaunay triangulation without altering its
 *     boundary, so it is triangulated using a boundary preserving algorithm.</li>
 * </ul>
 * The triangles always cover the convex hull of the distinct points: the result of the algorithm above is checked,
 * and if it misses area (thin inputs can lose hull triangles, because the finite super-triangle is thin too and
 * many circumcircles contain its vertices) the hull is triangulated again with a sweep followed by edge flips
 * (see de Berg et al., Computational Geometry, 3rd ed., chapters 1 and 9, only as background). If it still cannot
 * be covered a {@link TriangulatorException} is thrown instead of returning an incomplete result.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-delaunay.html">Triangulation: Delaunay</a>.
 */
public class DelaunayTriangulator2D extends Triangulator2D {

    /**
     * Relative tolerance used to detect colinear points and convex corners.
     */
    static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Factor bounding the area error of a triangle caused by the rounding of its coordinates.
     */
    private static final double ROUNDING_FACTOR = 4.0;

    /**
     * Tolerance, relative to the area of the convex hull, of the area covered by the triangles of the Delaunay
     * engine for them to be accepted. It is strict because the engine only loses area when it discards hull
     * triangles, which is a defect and not a rounding effect.
     */
    private static final double ENGINE_COVERAGE_TOLERANCE = 1e-9;

    /**
     * Tolerance, relative to the area of the convex hull, of the area covered by the triangles of the sweep for
     * them to be accepted. It is looser than {@link #ENGINE_COVERAGE_TOLERANCE} because the sweep only misses the
     * triangles discarded as degenerate after the flips, and in dense inputs (e.g. a circle of 100000 points)
     * they add up to about 4e-9 of the hull, so a single strict value would make valid inputs throw.
     */
    private static final double SWEEP_COVERAGE_TOLERANCE = 1e-6;

    /**
     * Triangulator used for non-convex polygons, reused between calls.
     */
    private final ConstrainedDelaunayTriangulator2D constrainedTriangulator =
            new ConstrainedDelaunayTriangulator2D();

    /**
     * Constructor.
     */
    public DelaunayTriangulator2D() {
        // no action needed
    }

    /**
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.DELAUNAY_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles.
     * Convex polygons are triangulated using the pure Delaunay algorithm, non-convex polygons use a boundary
     * preserving algorithm, so the polygon boundary is always preserved.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon) throws TriangulatorException {
        return triangulate(polygon, null);
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles, also providing the indices of the
     * vertices of each triangle.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original polygon vertices will be stored (cleared first, one
     *                {@code int[3]} per returned triangle, in the same order). If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon, final List<int[]> indices)
            throws TriangulatorException {
        return triangulatePolygon(polygon.getVertices(), indices);
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull.
     *
     * @param vertices List of points.
     * @return List of triangles.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               points, colinear or coincident points, or non-finite points).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull.
     * Duplicated points are merged (triangles refer to the first occurrence of each point), degenerate triangles
     * (zero or negative area in the original coordinates, which may appear when degenerate points are fuzzed)
     * are discarded, and the thin triangles along the convex hull that the finite super-triangle of the
     * Numerical Recipes algorithm can miss are restored (and made Delaunay with edge flips). If the result still
     * does not cover the convex hull, it is rebuilt with a sweep and edge flips, so the whole convex hull is always
     * covered or an exception is thrown.
     *
     * @param vertices List of points.
     * @param indices  List where indices of original points of each triangle will be stored (cleared first),
     *                 counter-clockwise. If null, indices won't be stored.
     * @return List of triangles. Triangles use the original point instances.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               points, colinear or coincident points, non-finite points, or points so thin
     *                               that the convex hull cannot be covered by non-degenerate triangles).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        return buildTriangles(vertices, triangulateForVoronoi(vertices).triangles(), indices);
    }

    /**
     * Triangulates a set of points exposing the repaired triangulation together with the mapping between merged
     * (unique) points and original points. This is the code path shared by
     * {@link #triangulate(List, List)} and the Voronoi diagram code.
     * Duplicated points are merged (duplicate points map to the first occurrence), degenerate triangles are
     * discarded and thin hull triangles are restored and flipped to be Delaunay. The result is checked to cover the
     * convex hull, and otherwise rebuilt with a sweep and edge flips.
     *
     * @param vertices List of points.
     * @return counter-clockwise triangles in original point indices and unique to original index mapping.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               points, colinear or coincident points, non-finite points, or points so thin
     *                               that the convex hull cannot be covered by non-degenerate triangles).
     */
    Triangulation2D triangulateForVoronoi(final List<Point2D> vertices) throws TriangulatorException {
        final var n = vertices.size();
        final var coordinates = readCoordinates(vertices);
        final var x = coordinates[0];
        final var y = coordinates[1];
        if (areColinear(x, y)) {
            throw new TriangulatorException("colinear or coincident points");
        }

        // merge duplicated points so that they are not fuzzed into degenerate triangles
        final var uniqueToOriginal = new ArrayList<Integer>(n);
        final var firstOccurrence = new HashMap<Coordinates, Integer>();
        for (var i = 0; i < n; i++) {
            if (firstOccurrence.putIfAbsent(new Coordinates(x[i] + 0.0, y[i] + 0.0), i) == null) {
                uniqueToOriginal.add(i);
            }
        }
        final var m = uniqueToOriginal.size();
        final var ux = new double[m];
        final var uy = new double[m];
        for (var i = 0; i < m; i++) {
            ux[i] = x[uniqueToOriginal.get(i)];
            uy[i] = y[uniqueToOriginal.get(i)];
        }

        final var engine = new DelaunayEngine(ux, uy);
        final var minArea = minArea(x, y);
        final var tris = new ArrayList<int[]>();
        final var size = engine.getTreeSize();
        for (var t = 0; t < size; t++) {
            if (!engine.isResultTriangle(t)) {
                continue;
            }
            final var a = uniqueToOriginal.get(engine.getVertex(t, 0));
            final var b = uniqueToOriginal.get(engine.getVertex(t, 1));
            final var c = uniqueToOriginal.get(engine.getVertex(t, 2));
            // fuzzed points may produce degenerate triangles in original coordinates
            if (area(x, y, a, b, c) > minArea) {
                tris.add(new int[]{a, b, c});
            }
        }

        fillHullPockets(tris, x, y, minArea);
        ConstrainedDelaunayTriangulator2D.flip(tris, Set.of(), x, y, minArea);

        return ensureCoverage(tris, uniqueToOriginal, x, y, minArea);
    }

    /**
     * Triangulates an ordered polygon. Convex polygons use the pure Delaunay algorithm, non-convex ones use the
     * boundary preserving algorithm.
     *
     * @param vertices ordered polygon vertices.
     * @param indices  list where indices of each triangle will be stored, or null.
     * @return list of triangles.
     * @throws TriangulatorException if triangulation fails.
     */
    List<Triangle2D> triangulatePolygon(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        if (isConvex(vertices)) {
            return triangulate(vertices, indices);
        }
        return constrainedTriangulator.triangulate(vertices, indices);
    }

    /**
     * Checks whether a polygon is strictly convex: all corners turn to the same side (using a relative
     * tolerance, so colinear consecutive vertices are not convex) and the boundary winds once around its
     * interior.
     *
     * @param vertices ordered polygon vertices.
     * @return true if the polygon is convex, false otherwise.
     */
    static boolean isConvex(final List<Point2D> vertices) {
        return Polygon2D.isConvex(vertices, RELATIVE_TOLERANCE);
    }

    /**
     * Reads the inhomogeneous coordinates of provided points, checking that there are enough points and that they
     * are finite.
     *
     * @param vertices points.
     * @return array containing the X coordinates (position 0) and Y coordinates (position 1).
     * @throws TriangulatorException if there are less than {@link #MIN_VERTICES} points, or any point is at
     *                               infinity or has non-finite coordinates.
     */
    static double[][] readCoordinates(final List<Point2D> vertices) throws TriangulatorException {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            throw new TriangulatorException();
        }
        final var x = new double[n];
        final var y = new double[n];
        for (var i = 0; i < n; i++) {
            final var point = vertices.get(i);
            if (point.isAtInfinity()) {
                throw new TriangulatorException("point at infinity");
            }
            x[i] = point.getInhomX();
            y[i] = point.getInhomY();
            if (!Double.isFinite(x[i]) || !Double.isFinite(y[i])) {
                throw new TriangulatorException("non finite point");
            }
        }
        return new double[][]{x, y};
    }

    /**
     * Computes the minimum area of a non-degenerate triangle relative to the size of the bounding box of the
     * points.
     *
     * @param coordinates coordinates of the points, one array per axis (e.g. X and Y for 2D, or X, Y and Z for 3D).
     * @return minimum area ({@link #RELATIVE_TOLERANCE} times the squared size of the bounding box).
     */
    static double minArea(final double[]... coordinates) {
        final var size = size(coordinates);
        return RELATIVE_TOLERANCE * size * size;
    }

    /**
     * Computes the area tolerance used by ear clipping: {@link #minArea(double[]...)}, or the area error caused by
     * the rounding of the coordinates when it is larger, which happens when points are far from the origin compared
     * to the size of their bounding box. Rounding moves each coordinate up to half a unit in the last place, so the
     * area error is at most {@code 4 * u * M * L}, being {@code u} the machine epsilon, {@code M} the largest
     * absolute coordinate and {@code L} the size of the bounding box.
     *
     * @param coordinates coordinates of the points, one array per axis (2 or 3 axes).
     * @return area tolerance.
     */
    static double areaTolerance(final double[]... coordinates) {
        var max = 0.0;
        for (final var axis : coordinates) {
            for (final var value : axis) {
                max = Math.max(max, Math.abs(value));
            }
        }
        return Math.max(minArea(coordinates), ROUNDING_FACTOR * Math.ulp(1.0) * max * size(coordinates));
    }

    /**
     * Computes the size of the axis-aligned bounding box of the points, which is the length of its longest side.
     * If any coordinate is {@code NaN} the result is {@code NaN}.
     *
     * @param coordinates coordinates of the points, one array per axis.
     * @return size of the bounding box.
     */
    static double size(final double[]... coordinates) {
        var size = 0.0;
        for (final var axis : coordinates) {
            var min = Double.MAX_VALUE;
            var max = -Double.MAX_VALUE;
            for (final var value : axis) {
                min = Math.min(min, value);
                max = Math.max(max, value);
            }
            size = Math.max(size, max - min);
        }
        return size;
    }

    /**
     * Twice the signed area of triangle (i, j, k): positive when counter-clockwise.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @param i first vertex.
     * @param j second vertex.
     * @param k third vertex.
     * @return twice the signed area.
     */
    static double area(final double[] x, final double[] y, final int i, final int j, final int k) {
        return (x[j] - x[i]) * (y[k] - y[i]) - (x[k] - x[i]) * (y[j] - y[i]);
    }

    /**
     * Builds the key of a directed edge.
     *
     * @param i start vertex.
     * @param j end vertex.
     * @return key.
     */
    static long key(final int i, final int j) {
        return ((long) i << 32) | (j & 0xffffffffL);
    }

    /**
     * Builds the resulting triangles from vertex index triplets.
     *
     * @param vertices original vertices.
     * @param tris     vertex index triplets.
     * @param indices  list where index triplets are stored (cleared first), or null.
     * @return triangles using the original vertex instances.
     */
    static List<Triangle2D> buildTriangles(final List<Point2D> vertices, final List<int[]> tris,
                                           final List<int[]> indices) {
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
     * Checks that the triangles cover the convex hull of the distinct points, use all of them and have a boundary
     * that is a single simple loop (otherwise flat triangles were discarded inside the hull, and an edge can face
     * several shorter ones instead of a single triangle). If they do not, the hull is triangulated again with a
     * sweep followed by edge flips, which needs no super-triangle and so cannot lose hull triangles. Background: de Berg et al., Computational Geometry, 3rd ed., chapters 1 (hull by
     * incremental sweep) and 9 (edge flips).
     *
     * @param tris             triangles of the Delaunay engine.
     * @param uniqueToOriginal indices of the distinct points.
     * @param x                X coordinates of the original points.
     * @param y                Y coordinates of the original points.
     * @param minArea          minimum area of a non-degenerate triangle.
     * @return triangulation covering the convex hull.
     * @throws TriangulatorException if the convex hull cannot be covered.
     */
    private static Triangulation2D ensureCoverage(
            final List<int[]> tris, final List<Integer> uniqueToOriginal, final double[] x, final double[] y,
            final double minArea) throws TriangulatorException {
        final var swept = sweep(uniqueToOriginal, x, y);
        final var hullArea = totalArea(swept, x, y);
        if (isCovered(tris, x, y, hullArea, ENGINE_COVERAGE_TOLERANCE) && usesAllPoints(tris, uniqueToOriginal)
                && !boundaryLoop(tris).isEmpty()) {
            return new Triangulation2D(tris, uniqueToOriginal);
        }
        // flat triangles take part in the flips, otherwise they would block them, and are discarded afterwards
        ConstrainedDelaunayTriangulator2D.flip(swept, Set.of(), x, y, 0.0);
        swept.removeIf(tri -> area(x, y, tri[0], tri[1], tri[2]) <= minArea);
        if (!isCovered(swept, x, y, hullArea, SWEEP_COVERAGE_TOLERANCE)) {
            throw new TriangulatorException("convex hull cannot be covered");
        }
        return new Triangulation2D(swept, uniqueToOriginal);
    }

    /**
     * Triangulates the convex hull of the points with a sweep in lexicographic order: each new point is joined to
     * the hull edges that it sees. It needs no super-triangle, so it cannot lose hull triangles. Triangles can be
     * flat when points are (almost) colinear. Orientations use exact predicates so that triangles are consistent
     * with each other however thin the input is.
     *
     * @param points indices of the distinct points.
     * @param x      X coordinates of the original points.
     * @param y      Y coordinates of the original points.
     * @return counter-clockwise triangles tiling the convex hull.
     */
    private static List<int[]> sweep(final List<Integer> points, final double[] x, final double[] y) {
        // a comparator is needed because ties in X must be broken by Y, which the sorters of irurueta-sorting
        // do not do
        final var sorted = new ArrayList<>(points);
        sorted.sort((i, j) -> {
            final var cmp = Double.compare(x[i], x[j]);
            return cmp != 0 ? cmp : Double.compare(y[i], y[j]);
        });

        final var result = new ArrayList<int[]>();
        final var lower = new int[sorted.size()];
        final var upper = new int[sorted.size()];
        var lowerSize = 0;
        var upperSize = 0;
        final var buffer = new double[6];
        for (final int p : sorted) {
            while (lowerSize >= 2 && orientSign(buffer, x, y, lower[lowerSize - 2], lower[lowerSize - 1], p) < 0) {
                result.add(new int[]{lower[lowerSize - 2], p, lower[lowerSize - 1]});
                lowerSize--;
            }
            while (upperSize >= 2 && orientSign(buffer, x, y, upper[upperSize - 2], upper[upperSize - 1], p) > 0) {
                result.add(new int[]{upper[upperSize - 2], upper[upperSize - 1], p});
                upperSize--;
            }
            lower[lowerSize++] = p;
            upper[upperSize++] = p;
        }
        return result;
    }

    /**
     * Exact orientation of three points.
     *
     * @param buffer reused buffer of 6 values.
     * @param x      X coordinates.
     * @param y      Y coordinates.
     * @param a      first point.
     * @param b      second point.
     * @param c      third point.
     * @return positive if counter-clockwise, negative if clockwise, zero if colinear.
     */
    private static int orientSign(final double[] buffer, final double[] x, final double[] y, final int a,
                                  final int b, final int c) {
        buffer[0] = x[a];
        buffer[1] = y[a];
        buffer[2] = x[b];
        buffer[3] = y[b];
        buffer[4] = x[c];
        buffer[5] = y[c];
        return RobustPredicates.orientSign(buffer, 2);
    }

    /**
     * Computes twice the total area of triangles.
     *
     * @param tris counter-clockwise triangles.
     * @param x    X coordinates.
     * @param y    Y coordinates.
     * @return sum of {@link #area(double[], double[], int, int, int)}.
     */
    private static double totalArea(final List<int[]> tris, final double[] x, final double[] y) {
        var sum = 0.0;
        for (final var tri : tris) {
            sum += area(x, y, tri[0], tri[1], tri[2]);
        }
        return sum;
    }

    /**
     * Checks that every distinct point is a vertex of some triangle. The engine can return large triangles that
     * add up to the area of the hull but contain other points when thin inputs make it discard triangles, and the
     * area alone cannot detect it.
     *
     * @param tris             triangles.
     * @param uniqueToOriginal indices of the distinct points.
     * @return true if all distinct points are used.
     */
    private static boolean usesAllPoints(final List<int[]> tris, final List<Integer> uniqueToOriginal) {
        final var used = new HashSet<Integer>();
        for (final var tri : tris) {
            used.add(tri[0]);
            used.add(tri[1]);
            used.add(tri[2]);
        }
        return used.size() == uniqueToOriginal.size();
    }

    /**
     * Checks that triangles cover the convex hull.
     *
     * @param tris      triangles.
     * @param x         X coordinates.
     * @param y         Y coordinates.
     * @param hullArea  twice the area of the convex hull.
     * @param tolerance tolerance relative to the area of the hull.
     * @return true if the difference of areas is not larger than the tolerance (false for NaN).
     */
    private static boolean isCovered(final List<int[]> tris, final double[] x, final double[] y,
                                     final double hullArea, final double tolerance) {
        return Math.abs(hullArea - totalArea(tris, x, y)) <= tolerance * hullArea;
    }

    /**
     * Adds the triangles missing along the convex hull. The finite super-triangle of the Numerical Recipes
     * algorithm can discard thin hull triangles (those whose circumcircle encloses a super-triangle vertex),
     * leaving reflex vertices on the outer boundary. Each reflex boundary vertex whose ear contains no other
     * boundary vertex is cut off until the boundary is convex.
     * If the boundary is not a single simple loop nothing is done. Incomplete results left by this method are
     * detected by the caller, which checks the covered area, the used points and the boundary.
     *
     * @param tris    counter-clockwise triangles (modified).
     * @param x       X coordinates.
     * @param y       Y coordinates.
     * @param minArea minimum area of a non-degenerate triangle.
     */
    private static void fillHullPockets(final List<int[]> tris, final double[] x, final double[] y,
                                        final double minArea) {
        final var loop = boundaryLoop(tris);

        var changed = true;
        while (changed && loop.size() > 3) {
            changed = false;
            final var size = loop.size();
            for (var i = 0; i < size; i++) {
                final var a = loop.get((i + size - 1) % size);
                final var b = loop.get(i);
                final var c = loop.get((i + 1) % size);
                if (area(x, y, a, b, c) < -minArea && isEmptyEar(loop, x, y, a, c, b)) {
                    tris.add(new int[]{a, c, b});
                    loop.remove(i);
                    changed = true;
                    break;
                }
            }
        }
    }

    /**
     * Finds the boundary of a triangulation, which is formed by the edges that belong to a single triangle.
     *
     * @param tris counter-clockwise triangles.
     * @return boundary vertices in counter-clockwise order, or an empty list if there are no triangles, two of them
     * overlap along an edge, or the boundary is not a single simple loop.
     */
    private static List<Integer> boundaryLoop(final List<int[]> tris) {
        final var directed = new HashSet<Long>();
        for (final var tri : tris) {
            for (var k = 0; k < 3; k++) {
                if (!directed.add(key(tri[k], tri[(k + 1) % 3]))) {
                    // two triangles on the same side of an edge
                    return new ArrayList<>();
                }
            }
        }
        final var next = new HashMap<Integer, Integer>();
        for (final var tri : tris) {
            for (var k = 0; k < 3; k++) {
                final var a = tri[k];
                final var b = tri[(k + 1) % 3];
                if (!directed.contains(key(b, a)) && next.put(a, b) != null) {
                    // pinched boundary, not a simple loop
                    return new ArrayList<>();
                }
            }
        }
        final var loop = new ArrayList<Integer>(next.size());
        if (next.isEmpty()) {
            return loop;
        }
        final var first = next.keySet().iterator().next();
        var current = first;
        do {
            loop.add(current);
            current = next.get(current);
        } while (current != null && current.intValue() != first && loop.size() <= next.size());
        return current != null && loop.size() == next.size() ? loop : new ArrayList<>();
    }

    /**
     * Checks that no boundary vertex other than the triangle ones lies inside or on counter-clockwise triangle
     * (a, b, c).
     *
     * @param loop boundary vertices.
     * @param x    X coordinates.
     * @param y    Y coordinates.
     * @param a    first vertex.
     * @param b    second vertex.
     * @param c    third vertex.
     * @return true if the ear is empty.
     */
    private static boolean isEmptyEar(final List<Integer> loop, final double[] x, final double[] y,
                                      final int a, final int b, final int c) {
        for (final int p : loop) {
            if (p != a && p != b && p != c && area(x, y, a, b, p) >= 0.0 && area(x, y, b, c, p) >= 0.0
                    && area(x, y, c, a, p) >= 0.0) {
                return false;
            }
        }
        return true;
    }

    /**
     * Checks whether all points are colinear (or coincident) using a relative tolerance.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @return true if colinear.
     */
    private static boolean areColinear(final double[] x, final double[] y) {
        final var n = x.length;
        var far = 0;
        var maxDist = 0.0;
        for (var i = 1; i < n; i++) {
            final var dist = Math.hypot(x[i] - x[0], y[i] - y[0]);
            if (dist > maxDist) {
                maxDist = dist;
                far = i;
            }
        }
        if (maxDist == 0.0) {
            return true;
        }
        final var dx = x[far] - x[0];
        final var dy = y[far] - y[0];
        var maxCross = 0.0;
        for (var i = 1; i < n; i++) {
            maxCross = Math.max(maxCross, Math.abs(dx * (y[i] - y[0]) - dy * (x[i] - x[0])));
        }
        return maxCross <= RELATIVE_TOLERANCE * maxDist * maxDist;
    }

    /**
     * Exact coordinates of a point, used to merge duplicated points.
     *
     * @param x X coordinate.
     * @param y Y coordinate.
     */
    private record Coordinates(double x, double y) {
    }
}
