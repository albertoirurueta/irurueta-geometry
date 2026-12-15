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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.InPlaceLU;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.RobustPredicates;
import com.irurueta.algebra.SingularValueDecomposer;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Queue;

/**
 * Computes the Delaunay triangulation of a set of points in any number of dimensions {@code d}, that is, the
 * decomposition of their convex hull into {@code d}-simplices whose circumscribed hyperspheres contain no other
 * point of the set.
 * <p>
 * Points can be of any type implementing {@link Point} (e.g. {@link Point2D}, {@link Point3D} or
 * {@link InhomogeneousPointND}). Only their dimension and inhomogeneous coordinates are read. The supported
 * range of dimensions goes from {@link #MIN_DIMENSIONS} to {@link #MAX_DIMENSIONS}: the upper limit comes from
 * the exact in-sphere predicate used by the algorithm (see
 * {@link RobustPredicates#inSphereSign(double[], double[], int)}), and the cost of the triangulation grows
 * quickly with the dimension (the number of simplices can be {@code O(n^ceil(d/2))}).
 * <p>
 * The triangulation is computed with an incremental Bowyer-Watson algorithm (see {@link DelaunayEngineND}).
 * Because that algorithm uses a finite super-simplex, thin simplices lying along the convex hull (whose
 * circumsphere would contain a super-simplex vertex) can be missing. This class restores them: every facet of the
 * boundary of the computed region that is not a facet of the convex hull is completed with the Delaunay simplex
 * on its outer side (gift wrapping: the outer point whose circumsphere with the facet is empty), until the
 * boundary is exactly the convex hull. Hence the union of the simplices always equals the convex hull and the
 * Delaunay property holds (for cospherical points, which have several valid triangulations, one of them is
 * returned).
 * <p>
 * Additionally:
 * <ul>
 *     <li>Duplicated points are merged: simplices refer to the first occurrence of each point.</li>
 *     <li>Degenerate (zero volume) simplices, which might appear when degenerate points are fuzzed, are
 *     discarded.</li>
 *     <li>Simplices are positively oriented: the determinant of the vectors {@code p_i - p_d} of their vertices
 *     is positive.</li>
 *     <li>For each simplex, the neighbour at position {@code i} is the one sharing the facet opposite to the
 *     vertex at position {@code i}, or -1 if that facet lies on the convex hull.</li>
 *     <li>Results are deterministic: the same points always produce the same simplices.</li>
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
 *
 * @param <P> type of the points.
 */
public class DelaunayTriangulatorND<P extends Point<P>> {

    /**
     * Minimum supported number of dimensions.
     */
    public static final int MIN_DIMENSIONS = DelaunayEngineND.MIN_DIMENSIONS;

    /**
     * Maximum supported number of dimensions. It is limited by the exact in-sphere predicate of
     * {@link RobustPredicates}.
     */
    public static final int MAX_DIMENSIONS = DelaunayEngineND.MAX_DIMENSIONS;

    /**
     * Tolerance, relative to the size of the bounding box of the points (to the power of the number of
     * dimensions for determinants), used to consider a distance or a determinant ({@code d!} times a volume) as
     * zero.
     */
    static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Maximum number of hull repair steps per point before giving up.
     */
    private static final int MAX_REPAIR_STEPS_PER_POINT = 1000;

    /**
     * Message of the exception raised when points contain null elements.
     */
    private static final String NULL_ELEMENTS_MESSAGE = "points must not contain null elements";

    /**
     * Constructor.
     */
    public DelaunayTriangulatorND() {
        // no action needed
    }

    /**
     * Gets the minimum number of points needed to triangulate in a given number of dimensions.
     *
     * @param dimensions number of dimensions, between {@link #MIN_DIMENSIONS} and {@link #MAX_DIMENSIONS}.
     * @return minimum number of points ({@code dimensions + 1}).
     * @throws IllegalArgumentException if dimensions are out of range.
     */
    public static int minPoints(final int dimensions) {
        checkDimensions(dimensions);
        return dimensions + 1;
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull.
     *
     * @param points points to be triangulated.
     * @return triangulation of the points, using indices of the provided list.
     * @throws IllegalArgumentException   if points are null or empty, contain null elements, do not share the
     *                                    same number of dimensions, or their dimension is not between
     *                                    {@link #MIN_DIMENSIONS} and {@link #MAX_DIMENSIONS}.
     * @throws TriangulatorException      if there are less than {@code d + 1} points, any point has non-finite
     *                                    coordinates, or the triangulation cannot be computed.
     * @throws DegeneratePointsException if all points (after merging duplicates) lie in an affine subspace of
     *                                    dimension lower than {@code d}, so that they do not enclose any volume.
     */
    public Triangulation triangulate(final List<P> points) throws TriangulatorException {
        return triangulate(points, null);
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull. Duplicated
     * points are merged (simplices refer to the first occurrence of each point), degenerate simplices are
     * discarded and the thin simplices along the convex hull that the finite super-simplex of the algorithm can
     * miss are restored, so the whole convex hull is always covered.
     *
     * @param points  points to be triangulated.
     * @param indices list where the indices of the points of each simplex will be stored (cleared first),
     *                positively oriented. If null, indices are not stored (they are still available in the
     *                returned result).
     * @return triangulation of the points, using indices of the provided list.
     * @throws IllegalArgumentException   if points are null or empty, contain null elements, do not share the
     *                                    same number of dimensions, or their dimension is not between
     *                                    {@link #MIN_DIMENSIONS} and {@link #MAX_DIMENSIONS}.
     * @throws TriangulatorException      if there are less than {@code d + 1} points, any point has non-finite
     *                                    coordinates, or the triangulation cannot be computed.
     * @throws DegeneratePointsException if all points (after merging duplicates) lie in an affine subspace of
     *                                    dimension lower than {@code d}, so that they do not enclose any volume.
     */
    public Triangulation triangulate(final List<P> points, final List<int[]> indices)
            throws TriangulatorException {
        final var d = readDimensions(points);
        final var n = points.size();
        if (n < d + 1) {
            throw new TriangulatorException("not enough points");
        }
        final var raw = readCoordinates(points, d);

        // merge duplicated points so that they are not fuzzed into degenerate simplices
        final var uniqueToOriginal = new ArrayList<Integer>(n);
        final var firstOccurrence = new HashMap<PointKey, Integer>();
        for (var i = 0; i < n; i++) {
            final var key = new PointKey(Arrays.copyOfRange(raw, i * d, (i + 1) * d));
            if (firstOccurrence.putIfAbsent(key, i) == null) {
                uniqueToOriginal.add(i);
            }
        }
        final var m = uniqueToOriginal.size();
        if (m < d + 1) {
            throw new DegeneratePointsException("not enough distinct points");
        }
        final var coordinates = new double[m * d];
        for (var i = 0; i < m; i++) {
            System.arraycopy(raw, uniqueToOriginal.get(i) * d, coordinates, i * d, d);
        }
        final var size = translateToCentre(coordinates, m, d);

        final var tolerance = RELATIVE_TOLERANCE * Math.pow(size, d);
        final int rank;
        try {
            rank = affineRank(coordinates, m, d, RELATIVE_TOLERANCE * size);
        } catch (final AlgebraException e) {
            throw new TriangulatorException("affine rank of the points cannot be computed", e);
        }
        if (rank < d) {
            throw new DegeneratePointsException("points lie in an affine subspace of lower dimension");
        }

        final var geometry = new Geometry(coordinates, d);
        final var engine = new DelaunayEngineND(coordinates, m, d);
        final var simplices = new ArrayList<int[]>();
        final var dropped = new ArrayList<int[]>();
        final var treeSize = engine.getTreeSize();
        for (var s = 0; s < treeSize; s++) {
            if (!engine.isResultSimplex(s)) {
                continue;
            }
            final var simplex = new int[d + 1];
            for (var i = 0; i <= d; i++) {
                simplex[i] = engine.getVertex(s, i);
            }
            // fuzzed points may produce degenerate or wrongly oriented simplices
            if (geometry.determinant(simplex) > tolerance) {
                simplices.add(simplex);
            } else {
                dropped.add(simplex);
            }
        }
        if (simplices.isEmpty()) {
            throw new DegeneratePointsException("points do not enclose any volume");
        }

        repairHull(simplices, dropped, m, geometry, tolerance);

        final var neighbours = buildNeighbours(simplices, d);
        final var result = new ArrayList<int[]>(simplices.size());
        for (final var simplex : simplices) {
            final var original = new int[d + 1];
            for (var i = 0; i <= d; i++) {
                original[i] = uniqueToOriginal.get(simplex[i]);
            }
            result.add(original);
        }

        if (indices != null) {
            indices.clear();
            indices.addAll(result);
        }
        return new Triangulation(result, neighbours, uniqueToOriginal);
    }

    /**
     * Computes the affine rank of a set of points: the dimension of the smallest affine subspace containing them,
     * up to a tolerance. It is the numerical rank of the matrix of the points centred at their centroid, computed
     * with the singular value decomposition of {@code irurueta-algebra}: a singular value is negligible when it
     * does not exceed {@code threshold}. Since the smallest singular value is the root of the sum of squared
     * distances of the points to the best fitting hyperplane through the centroid, points are reported as
     * degenerate only when all of them lie within {@code threshold} of a common hyperplane.
     *
     * @param coordinates row-major coordinates of the points.
     * @param m           number of points.
     * @param d           number of dimensions.
     * @param threshold   distance below which a singular value is considered zero.
     * @return affine rank, between 0 and {@code d}.
     * @throws AlgebraException if the singular value decomposition fails.
     */
    static int affineRank(final double[] coordinates, final int m, final int d, final double threshold)
            throws AlgebraException {
        if (m < 2) {
            return 0;
        }
        final var centroid = new double[d];
        for (var i = 0; i < m; i++) {
            for (var j = 0; j < d; j++) {
                centroid[j] += coordinates[i * d + j];
            }
        }
        for (var j = 0; j < d; j++) {
            centroid[j] /= m;
        }
        // extra zero rows (when there are fewer points than dimensions) do not change the rank
        final var matrix = new Matrix(Math.max(m, d), d);
        for (var i = 0; i < m; i++) {
            for (var j = 0; j < d; j++) {
                matrix.setElementAt(i, j, coordinates[i * d + j] - centroid[j]);
            }
        }
        final var decomposer = new SingularValueDecomposer(matrix);
        decomposer.decompose();
        return decomposer.getRank(threshold);
    }

    /**
     * Checks that a number of dimensions is supported.
     *
     * @param dimensions number of dimensions.
     * @throws IllegalArgumentException if dimensions are out of range.
     */
    private static void checkDimensions(final int dimensions) {
        if (dimensions < MIN_DIMENSIONS || dimensions > MAX_DIMENSIONS) {
            throw new IllegalArgumentException("dimensions must be between " + MIN_DIMENSIONS + " and "
                    + MAX_DIMENSIONS);
        }
    }

    /**
     * Reads and validates the common number of dimensions of the points.
     *
     * @param points points.
     * @param <P>    type of the points.
     * @return number of dimensions.
     * @throws IllegalArgumentException if points are null or empty, contain null elements, do not share the same
     *                                  number of dimensions, or dimensions are out of range.
     */
    private static <P extends Point<P>> int readDimensions(final List<P> points) {
        if (points == null || points.isEmpty()) {
            throw new IllegalArgumentException("points must not be null or empty");
        }
        final var first = points.get(0);
        if (first == null) {
            throw new IllegalArgumentException(NULL_ELEMENTS_MESSAGE);
        }
        final var d = first.getDimensions();
        checkDimensions(d);
        for (final var point : points) {
            if (point == null) {
                throw new IllegalArgumentException(NULL_ELEMENTS_MESSAGE);
            }
            if (point.getDimensions() != d) {
                throw new IllegalArgumentException("all points must have the same number of dimensions");
            }
        }
        return d;
    }

    /**
     * Reads the inhomogeneous coordinates of provided points, checking that they are finite.
     *
     * @param points points.
     * @param d      number of dimensions.
     * @param <P>    type of the points.
     * @return row-major coordinates.
     * @throws TriangulatorException if any point has non-finite coordinates.
     */
    private static <P extends Point<P>> double[] readCoordinates(final List<P> points, final int d)
            throws TriangulatorException {
        final var coordinates = new double[points.size() * d];
        var k = 0;
        for (final var point : points) {
            for (var j = 0; j < d; j++) {
                final var value = point.getInhomogeneousCoordinate(j);
                if (!Double.isFinite(value)) {
                    throw new TriangulatorException("non finite point");
                }
                coordinates[k++] = value;
            }
        }
        return coordinates;
    }

    /**
     * Translates points to the centre of their bounding box (in place), so that coordinates stay well
     * conditioned for the exact predicates.
     *
     * @param coordinates row-major coordinates (modified).
     * @param m           number of points.
     * @param d           number of dimensions.
     * @return largest extent of the bounding box.
     */
    private static double translateToCentre(final double[] coordinates, final int m, final int d) {
        var size = 0.0;
        for (var j = 0; j < d; j++) {
            var lo = coordinates[j];
            var hi = lo;
            for (var i = 1; i < m; i++) {
                final var v = coordinates[i * d + j];
                lo = Math.min(lo, v);
                hi = Math.max(hi, v);
            }
            size = Math.max(size, hi - lo);
            final var centre = 0.5 * (lo + hi);
            for (var i = 0; i < m; i++) {
                coordinates[i * d + j] -= centre;
            }
        }
        return size;
    }

    /**
     * Restores the simplices missing along the convex hull. The boundary facets of the current region are
     * tracked; each one that is not a facet of the convex hull (there are points strictly on its outer side) is
     * completed with the Delaunay simplex on its outer side, which may create new boundary facets to be
     * processed in turn.
     * <p>
     * Checking whether a facet has points on its outer side scans every point, so only suspicious facets are
     * scanned: facets of discarded degenerate simplices, facets where the boundary is not locally convex (a
     * neighbouring boundary facet across one of its ridges has its opposite vertex strictly outside, or the ridge
     * is not shared by exactly two boundary facets), facets created while repairing and the boundary facets
     * sharing a ridge with them. A closed boundary that is locally convex at every ridge is the boundary of a
     * convex region, which is the convex hull of the vertices of the kept simplices. That is the convex hull of
     * all the points only when every point is a vertex of some kept simplex, so when any point is not (all its
     * simplices were lost to the super-simplex or discarded), every boundary facet is scanned instead. Otherwise
     * the remaining facets already lie on the convex hull, and the cost of the repair is proportional to the
     * number of suspicious facets times the number of points instead of the number of boundary facets times the
     * number of points.
     *
     * @param simplices positively oriented simplices (modified in place).
     * @param dropped   discarded degenerate simplices.
     * @param m         number of points.
     * @param geometry  geometric predicates.
     * @param tolerance tolerance of the orientation determinant.
     * @throws TriangulatorException if the hull cannot be restored.
     */
    private static void repairHull(final List<int[]> simplices, final List<int[]> dropped, final int m,
                                   final Geometry geometry, final double tolerance) throws TriangulatorException {
        final var d = geometry.dimensions;
        final var boundary = new HashMap<FacetKey, int[]>();
        final var ridges = new HashMap<FacetKey, List<FacetKey>>();
        for (var s = 0; s < simplices.size(); s++) {
            toggleFacets(simplices.get(s), s, boundary, ridges, null);
        }

        final var droppedFacets = new HashSet<FacetKey>();
        for (final var simplex : dropped) {
            for (var f = 0; f <= d; f++) {
                droppedFacets.add(facetKey(simplex, f));
            }
        }

        final var candidate = new int[d + 1];
        final var pending = new ArrayDeque<FacetKey>();
        final var scanAll = hasUnusedPoints(simplices, m);
        for (final var entry : boundary.entrySet()) {
            final var key = entry.getKey();
            if (scanAll || droppedFacets.contains(key)
                    || !isLocallyConvex(key, entry.getValue(), simplices, ridges, geometry, candidate)) {
                pending.add(key);
            }
        }

        final var creator = new int[d + 1];
        var steps = 0;
        final var maxSteps = MAX_REPAIR_STEPS_PER_POINT * m;
        while (!pending.isEmpty()) {
            final var key = pending.poll();
            final var owner = boundary.get(key);
            if (owner == null) {
                continue;
            }
            final var facet = key.vertices();
            candidate[d] = simplices.get(owner[0])[owner[1]];
            System.arraycopy(facet, 0, candidate, 0, d);
            final var insideSign = geometry.orientSign(candidate);

            var best = -1;
            var bestSign = 0;
            for (var p = 0; p < m; p++) {
                if (Arrays.binarySearch(facet, p) >= 0) {
                    continue;
                }
                candidate[d] = p;
                final var sign = geometry.orientSign(candidate);
                if (sign == 0 || sign == insideSign || Math.abs(geometry.determinant(candidate)) <= tolerance) {
                    continue;
                }
                if (best < 0) {
                    best = p;
                    bestSign = sign;
                    continue;
                }
                // p replaces the best point when it lies strictly inside the sphere through the facet and best
                System.arraycopy(facet, 0, creator, 0, d);
                creator[d] = best;
                if (geometry.inSphere(creator, bestSign, p) > 0) {
                    best = p;
                    bestSign = sign;
                }
            }
            if (best < 0) {
                // convex hull facet
                continue;
            }
            steps++;
            if (steps > maxSteps) {
                throw new TriangulatorException("convex hull cannot be restored");
            }
            final var created = new int[d + 1];
            System.arraycopy(facet, 0, created, 0, d);
            created[d] = best;
            if (bestSign < 0) {
                final var tmp = created[0];
                created[0] = created[1];
                created[1] = tmp;
            }
            simplices.add(created);
            toggleFacets(created, simplices.size() - 1, boundary, ridges, pending);
        }
    }

    /**
     * Checks whether any point is not a vertex of the provided simplices.
     *
     * @param simplices simplices.
     * @param m         number of points.
     * @return true if some point is not used by any simplex, false otherwise.
     */
    private static boolean hasUnusedPoints(final List<int[]> simplices, final int m) {
        final var used = new boolean[m];
        var count = 0;
        for (final var simplex : simplices) {
            for (final var vertex : simplex) {
                if (!used[vertex]) {
                    used[vertex] = true;
                    count++;
                }
            }
        }
        return count < m;
    }

    /**
     * Checks whether the boundary is locally convex around a boundary facet: every ridge of the facet must be
     * shared by exactly one other boundary facet, whose vertex opposite to the ridge must not lie strictly on the
     * outer side of the facet.
     *
     * @param key       boundary facet.
     * @param owner     simplex id and facet position of the simplex owning the facet.
     * @param simplices simplices.
     * @param ridges    boundary facets containing each ridge.
     * @param geometry  geometric predicates.
     * @param candidate buffer of {@code d + 1} vertex indices.
     * @return true if the boundary is locally convex around the facet, false otherwise.
     */
    private static boolean isLocallyConvex(final FacetKey key, final int[] owner, final List<int[]> simplices,
                                           final Map<FacetKey, List<FacetKey>> ridges, final Geometry geometry,
                                           final int[] candidate) {
        final var d = geometry.dimensions;
        final var facet = key.vertices();
        System.arraycopy(facet, 0, candidate, 0, d);
        candidate[d] = simplices.get(owner[0])[owner[1]];
        final var insideSign = geometry.orientSign(candidate);
        if (insideSign == 0) {
            return false;
        }
        for (var r = 0; r < d; r++) {
            final var sharing = ridges.get(facetKey(facet, r));
            if (sharing.size() != 2) {
                return false;
            }
            final var other = sharing.get(0).equals(key) ? sharing.get(1) : sharing.get(0);
            candidate[d] = oppositeVertex(other.vertices(), facet);
            final var sign = geometry.orientSign(candidate);
            if (sign != 0 && sign != insideSign) {
                return false;
            }
        }
        return true;
    }

    /**
     * Finds the vertex of a facet that does not belong to another facet sharing a ridge with it.
     *
     * @param facet     sorted vertices of the facet.
     * @param reference sorted vertices of the other facet.
     * @return vertex of facet not contained in reference.
     */
    private static int oppositeVertex(final int[] facet, final int[] reference) {
        for (final var vertex : facet) {
            if (Arrays.binarySearch(reference, vertex) < 0) {
                return vertex;
            }
        }
        throw new IllegalStateException("facets are equal");
    }

    /**
     * Adds the facets of a simplex to the set of boundary facets, removing the ones that were already there (they
     * become interior facets), and keeps the ridges of the boundary facets updated.
     *
     * @param simplex  simplex vertices.
     * @param id       simplex id.
     * @param boundary boundary facets, mapped to simplex id and facet position.
     * @param ridges   boundary facets containing each ridge.
     * @param pending  queue of boundary facets to be checked, where newly added facets and the boundary facets
     *                 sharing a ridge with them are appended, or null if nothing has to be queued.
     */
    private static void toggleFacets(final int[] simplex, final int id, final Map<FacetKey, int[]> boundary,
                                     final Map<FacetKey, List<FacetKey>> ridges, final Queue<FacetKey> pending) {
        for (var f = 0; f < simplex.length; f++) {
            final var key = facetKey(simplex, f);
            final var vertices = key.vertices();
            if (boundary.remove(key) == null) {
                boundary.put(key, new int[]{id, f});
                if (pending != null) {
                    pending.add(key);
                }
                for (var r = 0; r < vertices.length; r++) {
                    final var sharing = ridges.computeIfAbsent(facetKey(vertices, r), k -> new ArrayList<>());
                    if (pending != null) {
                        pending.addAll(sharing);
                    }
                    sharing.add(key);
                }
            } else {
                for (var r = 0; r < vertices.length; r++) {
                    final var ridge = facetKey(vertices, r);
                    final var sharing = ridges.get(ridge);
                    sharing.remove(key);
                    if (sharing.isEmpty()) {
                        ridges.remove(ridge);
                    } else if (pending != null) {
                        pending.addAll(sharing);
                    }
                }
            }
        }
    }

    /**
     * Builds the key of a facet of a simplex.
     *
     * @param simplex simplex vertices.
     * @param facet   facet position (opposite to the vertex at the same position).
     * @return facet key.
     */
    private static FacetKey facetKey(final int[] simplex, final int facet) {
        final var vertices = new int[simplex.length - 1];
        var k = 0;
        for (var i = 0; i < simplex.length; i++) {
            if (i != facet) {
                vertices[k++] = simplex[i];
            }
        }
        Arrays.sort(vertices);
        return new FacetKey(vertices);
    }

    /**
     * Computes the neighbours of each simplex.
     *
     * @param simplices simplices.
     * @param d         number of dimensions.
     * @return neighbour of each simplex through each facet, or -1 on the convex hull.
     */
    private static List<int[]> buildNeighbours(final List<int[]> simplices, final int d) {
        final var neighbours = new ArrayList<int[]>(simplices.size());
        final var facets = new HashMap<FacetKey, int[]>();
        for (var s = 0; s < simplices.size(); s++) {
            final var current = new int[d + 1];
            Arrays.fill(current, -1);
            neighbours.add(current);
            for (var f = 0; f <= d; f++) {
                final var key = facetKey(simplices.get(s), f);
                final var other = facets.remove(key);
                if (other == null) {
                    facets.put(key, new int[]{s, f});
                } else {
                    current[f] = other[0];
                    neighbours.get(other[0])[other[1]] = s;
                }
            }
        }
        return neighbours;
    }

    /**
     * Result of a triangulation.
     *
     * @param simplices        positively oriented simplices, each one containing {@code d + 1} indices of the
     *                         points provided by the caller (arrays are shared, not copied).
     * @param neighbours       for each simplex, the index of the simplex sharing the facet opposite to the
     *                         vertex at each position, or -1 if that facet lies on the convex hull.
     * @param uniqueToOriginal index of the first occurrence in the provided list of each distinct point.
     *                         Duplicated points are merged, so any duplicate is represented by its first
     *                         occurrence.
     */
    public record Triangulation(List<int[]> simplices, List<int[]> neighbours, List<Integer> uniqueToOriginal) {

        /**
         * Constructor. Lists are defensively copied (arrays are shared).
         */
        public Triangulation {
            simplices = List.copyOf(simplices);
            neighbours = List.copyOf(neighbours);
            uniqueToOriginal = List.copyOf(uniqueToOriginal);
        }
    }

    /**
     * Geometric predicates over the (translated) points, using reusable buffers.
     */
    private static final class Geometry {

        /**
         * Number of dimensions.
         */
        private final int dimensions;

        /**
         * Row-major coordinates of the points.
         */
        private final double[] coordinates;

        /**
         * Buffer containing the vertices of a simplex (row-major).
         */
        private final double[] simplexBuffer;

        /**
         * Buffer containing the coordinates of a query point.
         */
        private final double[] queryBuffer;

        /**
         * Column-major matrix buffer used to compute determinants.
         */
        private final double[] matrix;

        /**
         * Constructor.
         *
         * @param coordinates row-major coordinates of the points.
         * @param dimensions  number of dimensions.
         */
        private Geometry(final double[] coordinates, final int dimensions) {
            this.coordinates = coordinates;
            this.dimensions = dimensions;
            simplexBuffer = new double[(dimensions + 1) * dimensions];
            queryBuffer = new double[dimensions];
            matrix = new double[dimensions * dimensions];
        }

        /**
         * Exact orientation sign of a simplex.
         *
         * @param simplex indices of the {@code d + 1} vertices.
         * @return -1, 0 or +1.
         */
        private int orientSign(final int[] simplex) {
            load(simplex);
            return RobustPredicates.orientSign(simplexBuffer, dimensions);
        }

        /**
         * Exact in-sphere sign of a point relative to a simplex, positive when the point lies strictly inside
         * its circumsphere regardless of the orientation of the simplex.
         *
         * @param simplex     indices of the {@code d + 1} vertices.
         * @param orientation orientation sign of the simplex (non-zero).
         * @param point       index of the point.
         * @return -1, 0 or +1.
         */
        private int inSphere(final int[] simplex, final int orientation, final int point) {
            load(simplex);
            System.arraycopy(coordinates, point * dimensions, queryBuffer, 0, dimensions);
            return orientation * RobustPredicates.inSphereSign(simplexBuffer, queryBuffer, dimensions);
        }

        /**
         * Computes the determinant of the vectors {@code p_i - p_d} of a simplex ({@code d!} times its signed
         * volume).
         *
         * @param simplex indices of the {@code d + 1} vertices.
         * @return determinant.
         */
        private double determinant(final int[] simplex) {
            final var d = dimensions;
            final var last = simplex[d] * d;
            for (var i = 0; i < d; i++) {
                for (var j = 0; j < d; j++) {
                    matrix[i + j * d] = coordinates[simplex[i] * d + j] - coordinates[last + j];
                }
            }
            return InPlaceLU.detInPlace(matrix, d);
        }

        /**
         * Copies the vertices of a simplex into the simplex buffer.
         *
         * @param simplex indices of the {@code d + 1} vertices.
         */
        private void load(final int[] simplex) {
            for (var i = 0; i <= dimensions; i++) {
                System.arraycopy(coordinates, simplex[i] * dimensions, simplexBuffer, i * dimensions,
                        dimensions);
            }
        }
    }

    /**
     * Coordinates of a point, used to detect duplicates.
     *
     * @param coordinates coordinates of the point.
     */
    private record PointKey(double[] coordinates) {

        /**
         * Constructor. Negative zeros are converted to positive zeros so that they compare as equal.
         */
        private PointKey {
            for (var i = 0; i < coordinates.length; i++) {
                coordinates[i] += 0.0;
            }
        }

        @Override
        public boolean equals(final Object obj) {
            return obj instanceof PointKey other && Arrays.equals(coordinates, other.coordinates);
        }

        @Override
        public int hashCode() {
            return Arrays.hashCode(coordinates);
        }
    }

    /**
     * Key of a facet, made of its {@code d} vertex indices in ascending order.
     *
     * @param vertices vertex indices in ascending order.
     */
    private record FacetKey(int[] vertices) {

        @Override
        public boolean equals(final Object obj) {
            return obj instanceof FacetKey other && Arrays.equals(vertices, other.vertices);
        }

        @Override
        public int hashCode() {
            return Arrays.hashCode(vertices);
        }
    }
}
