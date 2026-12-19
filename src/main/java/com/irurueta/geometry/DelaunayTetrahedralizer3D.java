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

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Queue;

/**
 * Computes the Delaunay tetrahedralization of a set of 3D points, that is, the decomposition of their convex hull
 * into tetrahedra whose circumscribed spheres contain no other point of the set.
 * <p>
 * This class differs from {@link DelaunayTriangulator3D}: that class triangulates a (nearly) planar surface by
 * projecting it onto its best fitting plane and returns triangles, whereas this class is volumetric and returns
 * tetrahedra filling the whole convex hull of the points.
 * <p>
 * The tetrahedralization is computed with an incremental Bowyer-Watson algorithm (see {@link DelaunayEngine3D}).
 * Because that algorithm uses a finite super-tetrahedron, thin tetrahedra lying along the convex hull (whose
 * circumsphere would contain a super-tetrahedron vertex) can be missing. This class restores them: every face of
 * the boundary of the computed region that is not a face of the convex hull is completed with the Delaunay
 * tetrahedron on its outer side (gift wrapping: the outer point whose circumsphere with the face is empty), until
 * the boundary is exactly the convex hull. If the engine loses every tetrahedron or the repair does not end because of
 * rounding errors (nearly coplanar points), the tetrahedralization is computed again by gift wrapping with exact
 * predicates (see {@code DelaunayGiftWrapper3D}). The result is never empty: it is the tetrahedralization or an
 * exception. Hence the union of the tetrahedra always equals the convex hull and the Delaunay property holds (for cospherical points, which have several valid tetrahedralizations, one of them is
 * returned).
 * <p>
 * Additionally:
 * <ul>
 *     <li>Duplicated points are merged: tetrahedra refer to the first occurrence of each point.</li>
 *     <li>Degenerate (zero volume) tetrahedra, which might appear when degenerate points are fuzzed, are
 *     discarded.</li>
 *     <li>Tetrahedra are positively oriented: the determinant {@code (a - d) . ((b - d) x (c - d))} of their
 *     vertices (a, b, c, d) is positive.</li>
 *     <li>For each tetrahedron, the neighbour at position {@code i} is the one sharing the face opposite to the
 *     vertex at position {@code i}, or -1 if that face lies on the convex hull.</li>
 * </ul>
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * Voronoi diagrams</a> for an explanation of the algorithm.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-bowyer">bib-bowyer</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-watson">bib-watson</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-shewchuk">bib-shewchuk</a>.
 * </p>
 */
public class DelaunayTetrahedralizer3D {

    /**
     * Minimum number of points required to tetrahedralize.
     */
    public static final int MIN_POINTS = 4;

    /**
     * Tolerance, relative to the cube of the size of the bounding box of the points, used to consider a
     * determinant (six times a volume) as zero.
     */
    static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Maximum number of hull repair steps per point before giving up and using {@code DelaunayGiftWrapper3D}. Usual
     * tetrahedralizations have less than 10 tetrahedra per point, so a larger number of steps means that rounding
     * errors prevent the repair from ending.
     */
    private static final int MAX_REPAIR_STEPS_PER_POINT = 20;

    /**
     * Number of vertices (and faces) of a tetrahedron.
     */
    private static final int N = 4;

    /**
     * Constructor.
     */
    public DelaunayTetrahedralizer3D() {
        // no action needed
    }

    /**
     * Tetrahedralizes a set of points. The result is the Delaunay tetrahedralization of their convex hull, never
     * empty (nearly coplanar points are tetrahedralized by gift wrapping).
     *
     * @param points points to be tetrahedralized.
     * @return tetrahedralization of the points, using indices of the provided list.
     * @throws TriangulatorException    if there are less than {@link #MIN_POINTS} points, any point is at infinity
     *                                  or has non-finite coordinates, or the tetrahedralization cannot be
     *                                  computed.
     * @throws CoplanarPointsException if all points (after merging duplicates) are coplanar, so that they do not
     *                                  enclose any volume.
     */
    public Tetrahedralization tetrahedralize(final List<Point3D> points)
            throws TriangulatorException, CoplanarPointsException {
        return tetrahedralize(points, null);
    }

    /**
     * Tetrahedralizes a set of points. The result is the Delaunay tetrahedralization of their convex hull.
     * Duplicated points are merged (tetrahedra refer to the first occurrence of each point), degenerate
     * tetrahedra are discarded and the thin tetrahedra along the convex hull that the finite super-tetrahedron of
     * the algorithm can miss are restored, so the whole convex hull is always covered. If all of them are missing
     * (nearly coplanar points), or they cannot be restored because of rounding errors, the tetrahedralization is
     * computed by gift wrapping, so the result is never empty. Gift wrapping takes a time proportional to the number of
     * tetrahedra times the number of points, so it is slow for large clouds of nearly coplanar points.
     *
     * @param points  points to be tetrahedralized.
     * @param indices list where the indices of the points of each tetrahedron will be stored (cleared first),
     *                positively oriented. If null, indices are not stored (they are still available in the
     *                returned result).
     * @return tetrahedralization of the points, using indices of the provided list.
     * @throws TriangulatorException    if there are less than {@link #MIN_POINTS} points, any point is at infinity
     *                                  or has non-finite coordinates, or the tetrahedralization cannot be
     *                                  computed.
     * @throws CoplanarPointsException if all points (after merging duplicates) are coplanar, so that they do not
     *                                  enclose any volume.
     */
    public Tetrahedralization tetrahedralize(final List<Point3D> points, final List<int[]> indices)
            throws TriangulatorException, CoplanarPointsException {
        final var coordinates = readCoordinates(points);
        final var x = coordinates[0];
        final var y = coordinates[1];
        final var z = coordinates[2];
        final var n = x.length;

        // merge duplicated points so that they are not fuzzed into degenerate tetrahedra
        final var uniqueToOriginal = new ArrayList<Integer>(n);
        final var firstOccurrence = new HashMap<Coordinates, Integer>();
        for (var i = 0; i < n; i++) {
            if (firstOccurrence.putIfAbsent(new Coordinates(x[i] + 0.0, y[i] + 0.0, z[i] + 0.0), i) == null) {
                uniqueToOriginal.add(i);
            }
        }
        final var m = uniqueToOriginal.size();
        final var ux = new double[m];
        final var uy = new double[m];
        final var uz = new double[m];
        for (var i = 0; i < m; i++) {
            ux[i] = x[uniqueToOriginal.get(i)];
            uy[i] = y[uniqueToOriginal.get(i)];
            uz[i] = z[uniqueToOriginal.get(i)];
        }

        final var tolerance = RELATIVE_TOLERANCE * cube(size(ux, uy, uz));
        if (m < MIN_POINTS || areCoplanar(ux, uy, uz, tolerance)) {
            throw new CoplanarPointsException("coplanar or coincident points");
        }

        final var engine = new DelaunayEngine3D(ux, uy, uz);
        final var tetrahedra = new ArrayList<int[]>();
        final var size = engine.getTreeSize();
        for (var t = 0; t < size; t++) {
            if (!engine.isResultTetrahedron(t)) {
                continue;
            }
            final var tetrahedron = new int[]{engine.getVertex(t, 0), engine.getVertex(t, 1),
                    engine.getVertex(t, 2), engine.getVertex(t, 3)};
            // fuzzed points may produce degenerate tetrahedra
            if (orient(ux, uy, uz, tetrahedron[0], tetrahedron[1], tetrahedron[2], tetrahedron[3]) > tolerance) {
                tetrahedra.add(tetrahedron);
            }
        }

        if (!repairHull(tetrahedra, ux, uy, uz, tolerance) || tetrahedra.isEmpty()) {
            // nearly coplanar points: the repair did not end because of rounding errors, or every tetrahedron was
            // lost to the super-tetrahedron and there was nothing to repair
            tetrahedra.clear();
            tetrahedra.addAll(new DelaunayGiftWrapper3D(ux, uy, uz).tetrahedralize());
        }

        final var neighbours = buildNeighbours(tetrahedra);
        final var result = new ArrayList<int[]>(tetrahedra.size());
        for (final var tetrahedron : tetrahedra) {
            final var original = new int[N];
            for (var i = 0; i < N; i++) {
                original[i] = uniqueToOriginal.get(tetrahedron[i]);
            }
            result.add(original);
        }

        if (indices != null) {
            indices.clear();
            indices.addAll(result);
        }
        return new Tetrahedralization(result, neighbours, uniqueToOriginal);
    }

    /**
     * Adds the faces of a tetrahedron to the set of boundary faces, removing the ones that were already there
     * (they become interior faces).
     *
     * @param tetrahedron tetrahedron vertices.
     * @param id          tetrahedron id.
     * @param boundary    boundary faces, mapped to tetrahedron id and face position.
     * @param pending     queue of boundary faces to be checked, where newly added faces are appended.
     */
    static void toggleFaces(final int[] tetrahedron, final int id, final Map<FaceKey, int[]> boundary,
                            final Queue<FaceKey> pending) {
        for (var f = 0; f < N; f++) {
            final var key = faceKey(tetrahedron, f);
            if (boundary.remove(key) == null) {
                boundary.put(key, new int[]{id, f});
                pending.add(key);
            }
        }
    }

    /**
     * Builds the key of a face of a tetrahedron.
     *
     * @param tetrahedron tetrahedron vertices.
     * @param face        face position (opposite to the vertex at the same position).
     * @return face key.
     */
    static FaceKey faceKey(final int[] tetrahedron, final int face) {
        final var vertices = new int[N - 1];
        var k = 0;
        for (var i = 0; i < N; i++) {
            if (i != face) {
                vertices[k++] = tetrahedron[i];
            }
        }
        Arrays.sort(vertices);
        return new FaceKey(vertices[0], vertices[1], vertices[2]);
    }

    /**
     * Reads the inhomogeneous coordinates of provided points, checking that there are enough points and that they
     * are finite.
     *
     * @param points points.
     * @return array containing the X (position 0), Y (position 1) and Z (position 2) coordinates.
     * @throws TriangulatorException if there are less than {@link #MIN_POINTS} points, or any point is at
     *                               infinity or has non-finite coordinates.
     */
    private static double[][] readCoordinates(final List<Point3D> points) throws TriangulatorException {
        final var n = points.size();
        if (n < MIN_POINTS) {
            throw new TriangulatorException("not enough points");
        }
        final var x = new double[n];
        final var y = new double[n];
        final var z = new double[n];
        for (var i = 0; i < n; i++) {
            final var point = points.get(i);
            if (point.isAtInfinity()) {
                throw new TriangulatorException("point at infinity");
            }
            x[i] = point.getInhomX();
            y[i] = point.getInhomY();
            z[i] = point.getInhomZ();
            if (!Double.isFinite(x[i]) || !Double.isFinite(y[i]) || !Double.isFinite(z[i])) {
                throw new TriangulatorException("non finite point");
            }
        }
        return new double[][]{x, y, z};
    }

    /**
     * Computes the largest size of the bounding box of the points.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @param z Z coordinates.
     * @return largest bounding box size.
     */
    private static double size(final double[] x, final double[] y, final double[] z) {
        return Math.max(range(x), Math.max(range(y), range(z)));
    }

    /**
     * Computes the range of values of an array.
     *
     * @param values values.
     * @return maximum minus minimum.
     */
    private static double range(final double[] values) {
        var min = Double.MAX_VALUE;
        var max = -Double.MAX_VALUE;
        for (final var value : values) {
            min = Math.min(min, value);
            max = Math.max(max, value);
        }
        return max - min;
    }

    /**
     * Computes the cube of a value.
     *
     * @param value value.
     * @return cube.
     */
    private static double cube(final double value) {
        return value * value * value;
    }

    /**
     * Orientation determinant of four points, see {@link DelaunayEngine3D#orient3D}.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @param z Z coordinates.
     * @param a index of first point.
     * @param b index of second point.
     * @param c index of third point.
     * @param d index of fourth point.
     * @return determinant, positive for positively oriented tetrahedra.
     */
    private static double orient(final double[] x, final double[] y, final double[] z,
                                 final int a, final int b, final int c, final int d) {
        return DelaunayEngine3D.orient3D(x[a], y[a], z[a], x[b], y[b], z[b], x[c], y[c], z[c], x[d], y[d], z[d]);
    }

    /**
     * Checks whether all points lie on a plane (or a line or a single location).
     *
     * @param x         X coordinates.
     * @param y         Y coordinates.
     * @param z         Z coordinates.
     * @param tolerance tolerance of the orientation determinant.
     * @return true if no four points enclose a volume above the tolerance.
     */
    private static boolean areCoplanar(final double[] x, final double[] y, final double[] z,
                                       final double tolerance) {
        final var n = x.length;
        // second point: farthest from the first one
        var p1 = 0;
        var best = -1.0;
        for (var i = 1; i < n; i++) {
            final var d = squaredDistance(x, y, z, 0, i);
            if (d > best) {
                best = d;
                p1 = i;
            }
        }
        // third point: maximizing the area of the triangle
        var p2 = -1;
        best = 0.0;
        for (var i = 1; i < n; i++) {
            final var ux = x[p1] - x[0];
            final var uy = y[p1] - y[0];
            final var uz = z[p1] - z[0];
            final var vx = x[i] - x[0];
            final var vy = y[i] - y[0];
            final var vz = z[i] - z[0];
            final var cx = uy * vz - uz * vy;
            final var cy = uz * vx - ux * vz;
            final var cz = ux * vy - uy * vx;
            final var d = cx * cx + cy * cy + cz * cz;
            if (d > best) {
                best = d;
                p2 = i;
            }
        }
        if (p2 < 0) {
            return true;
        }
        // fourth point: maximizing the volume
        for (var i = 1; i < n; i++) {
            if (Math.abs(orient(x, y, z, 0, p1, p2, i)) > tolerance) {
                return false;
            }
        }
        return true;
    }

    /**
     * Computes the squared distance between two points.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @param z Z coordinates.
     * @param i first point.
     * @param j second point.
     * @return squared distance.
     */
    private static double squaredDistance(final double[] x, final double[] y, final double[] z,
                                          final int i, final int j) {
        final var dx = x[i] - x[j];
        final var dy = y[i] - y[j];
        final var dz = z[i] - z[j];
        return dx * dx + dy * dy + dz * dz;
    }

    /**
     * Restores the tetrahedra missing along the convex hull. The boundary faces of the current region are
     * tracked; each one that is not a face of the convex hull (there are points strictly on its outer side) is
     * completed with the Delaunay tetrahedron on its outer side, which may create new boundary faces to be
     * processed in turn. Without any tetrahedron there are no faces, so nothing is repaired: the caller computes the
     * tetrahedralization by gift wrapping in that case.
     *
     * @param tetrahedra  positively oriented tetrahedra (modified in place).
     * @param x           X coordinates.
     * @param y           Y coordinates.
     * @param z           Z coordinates.
     * @param tolerance   tolerance of the orientation determinant.
     * @return true if the hull has been repaired, false if the repair does not end because of rounding errors.
     */
    private static boolean repairHull(final List<int[]> tetrahedra, final double[] x, final double[] y,
                                   final double[] z, final double tolerance) {
        final var boundary = new HashMap<FaceKey, int[]>();
        final var pending = new ArrayDeque<FaceKey>();
        for (var t = 0; t < tetrahedra.size(); t++) {
            toggleFaces(tetrahedra.get(t), t, boundary, pending);
        }

        var steps = 0;
        final var maxSteps = MAX_REPAIR_STEPS_PER_POINT * x.length;
        while (!pending.isEmpty()) {
            final var key = pending.poll();
            final var owner = boundary.get(key);
            if (owner == null) {
                continue;
            }
            final var tetrahedron = tetrahedra.get(owner[0]);
            final var a = key.a();
            final var b = key.b();
            final var c = key.c();
            final var inside = tetrahedron[owner[1]];
            final var insideSign = orient(x, y, z, a, b, c, inside);

            var best = -1;
            var bestOrientation = 0.0;
            for (var p = 0; p < x.length; p++) {
                if (p == a || p == b || p == c) {
                    continue;
                }
                final var o = orient(x, y, z, a, b, c, p);
                if (o * insideSign >= 0.0 || Math.abs(o) <= tolerance) {
                    continue;
                }
                if (best < 0) {
                    best = p;
                    bestOrientation = o;
                    continue;
                }
                final var positive = bestOrientation > 0.0;
                final var s = DelaunayEngine3D.inSphere(
                        x[positive ? a : b], y[positive ? a : b], z[positive ? a : b],
                        x[positive ? b : a], y[positive ? b : a], z[positive ? b : a],
                        x[c], y[c], z[c], x[best], y[best], z[best], x[p], y[p], z[p]);
                if (s > 0.0) {
                    best = p;
                    bestOrientation = o;
                }
            }
            if (best < 0) {
                // convex hull face
                continue;
            }
            steps++;
            if (steps > maxSteps) {
                return false;
            }
            final var created = bestOrientation > 0.0 ? new int[]{a, b, c, best} : new int[]{b, a, c, best};
            tetrahedra.add(created);
            toggleFaces(created, tetrahedra.size() - 1, boundary, pending);
        }
        return true;
    }

    /**
     * Computes the neighbours of each tetrahedron.
     *
     * @param tetrahedra tetrahedra.
     * @return neighbour of each tetrahedron through each face, or -1 on the convex hull.
     */
    private static List<int[]> buildNeighbours(final List<int[]> tetrahedra) {
        final var neighbours = new ArrayList<int[]>(tetrahedra.size());
        final var faces = new HashMap<FaceKey, int[]>();
        for (var t = 0; t < tetrahedra.size(); t++) {
            final var current = new int[N];
            Arrays.fill(current, -1);
            neighbours.add(current);
            for (var f = 0; f < N; f++) {
                final var key = faceKey(tetrahedra.get(t), f);
                final var other = faces.remove(key);
                if (other == null) {
                    faces.put(key, new int[]{t, f});
                } else {
                    current[f] = other[0];
                    neighbours.get(other[0])[other[1]] = t;
                }
            }
        }
        return neighbours;
    }

    /**
     * Result of a tetrahedralization.
     *
     * @param tetrahedra       positively oriented tetrahedra, each one containing four indices of the points
     *                         provided by the caller (arrays are shared, not copied).
     * @param neighbours       for each tetrahedron, the index of the tetrahedron sharing the face opposite to the
     *                         vertex at each position, or -1 if that face lies on the convex hull.
     * @param uniqueToOriginal index of the first occurrence in the provided list of each distinct point.
     *                         Duplicated points are merged, so any duplicate is represented by its first
     *                         occurrence.
     */
    public record Tetrahedralization(List<int[]> tetrahedra, List<int[]> neighbours,
                                     List<Integer> uniqueToOriginal) {

        /**
         * Constructor. Lists are defensively copied (arrays are shared).
         */
        public Tetrahedralization {
            tetrahedra = List.copyOf(tetrahedra);
            neighbours = List.copyOf(neighbours);
            uniqueToOriginal = List.copyOf(uniqueToOriginal);
        }
    }

    /**
     * Key of a face, made of its three vertex indices in ascending order.
     *
     * @param a lowest vertex index.
     * @param b middle vertex index.
     * @param c highest vertex index.
     */
    record FaceKey(int a, int b, int c) {
    }

    /**
     * Coordinates of a point, used to detect duplicates.
     *
     * @param x X coordinate.
     * @param y Y coordinate.
     * @param z Z coordinate.
     */
    private record Coordinates(double x, double y, double z) {
    }
}
