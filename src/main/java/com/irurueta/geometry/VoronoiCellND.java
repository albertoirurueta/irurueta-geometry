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
import com.irurueta.algebra.SingularMatrixException;
import com.irurueta.numerical.DoubleFactorialEstimator;

import java.util.ArrayList;
import java.util.List;

/**
 * Cell of a {@link VoronoiDiagramND}: the set of points of a {@code d}-dimensional space that are closer to the
 * site of the cell than to any other site.
 * <p>
 * A cell is a convex polytope equal to the intersection of the half-spaces delimited by the bisector hyperplanes
 * between its site and each of its Delaunay neighbour sites, which is how {@link #isInside(Point)} checks
 * membership. Unlike {@link VoronoiCell2D} and {@link VoronoiCell3D}, this class does not expose ordered edges or
 * faces (the face lattice of a polytope of arbitrary dimension is not stored): it describes a cell by its site,
 * its neighbour sites and the Voronoi vertices (circumcentres of the Delaunay simplices around the site). Cells of
 * sites on the convex hull of the sites are unbounded (see {@link #isBounded()}).
 * </p>
 * <p>
 * Unbounded cells can be intersected with a box ({@link #clip(Box)}), and the volume of cells is computed by
 * {@link #getVolume()}. Clipping enumerates the vertices of the clipped polytope as the solutions of every
 * subset of {@code d} constraints (neighbour bisectors and box faces) that satisfy all the other constraints,
 * so its cost grows combinatorially with the number of neighbours and the dimension. It is intended for small
 * dimensions and cells with a moderate number of neighbours: requests exceeding
 * {@link #MAX_CLIP_SUBSETS} subsets are rejected.
 * </p>
 * <p>
 * Instances of this class are immutable once built by a {@link VoronoiDiagramND}. They are not thread-safe
 * regarding the objects they refer to (the sites), which are meant to be used from a single thread for
 * performance reasons.
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-de-berg">bib-de-berg</a>.
 * </p>
 *
 * @param <P> type of the sites.
 */
public final class VoronoiCellND<P extends Point<P>> {

    /**
     * Default threshold, expressed as a distance, used by {@link #isInside(Point)} to accept points lying on the
     * boundary of the cell despite rounding errors.
     */
    public static final double DEFAULT_THRESHOLD = 1e-9;

    /**
     * Maximum number of subsets of {@code d} constraints that {@link #clip(Box)} accepts to enumerate. The number
     * of subsets is {@code C(m, d)} where {@code m} is the number of neighbours of the cell plus {@code 2 d} faces
     * of the box.
     */
    public static final int MAX_CLIP_SUBSETS = 5_000_000;

    /**
     * Tolerance, relative to the largest extent of the box, used to decide whether a candidate vertex satisfies a
     * constraint and to merge coincident vertices.
     */
    private static final double CLIP_TOLERANCE = 1e-9;

    /**
     * Factorials up to the maximum supported number of dimensions, used to compute simplex volumes.
     */
    private static final DoubleFactorialEstimator FACTORIALS =
            new DoubleFactorialEstimator(DelaunayTriangulatorND.MAX_DIMENSIONS + 1);

    /**
     * Index of the site of this cell.
     */
    private final int siteIndex;

    /**
     * Site of this cell.
     */
    private final P site;

    /**
     * Indicates whether this cell is bounded.
     */
    private final boolean bounded;

    /**
     * Indices of the Voronoi vertices of this cell.
     */
    private final List<Integer> vertexIndices;

    /**
     * Voronoi vertices of this cell, in the order of {@link #vertexIndices}.
     */
    private final List<double[]> vertices;

    /**
     * Indices of the sites neighbours of this cell.
     */
    private final List<Integer> neighbors;

    /**
     * Sites neighbours of this cell, in the order of {@link #neighbors}.
     */
    private final List<P> neighborSites;

    /**
     * Number of dimensions.
     */
    private final int dimensions;

    /**
     * Constructor.
     *
     * @param siteIndex     index of the site of this cell (first occurrence among duplicates).
     * @param site          site of this cell.
     * @param bounded       true if the cell is bounded.
     * @param vertexIndices indices of the vertices of this cell, in ascending order.
     * @param vertices      vertices of this cell, in the order of the indices (arrays are not copied).
     * @param neighbors     indices of the neighbour sites, in ascending order.
     * @param neighborSites neighbour sites, in the order of the indices.
     */
    VoronoiCellND(final int siteIndex, final P site, final boolean bounded, final List<Integer> vertexIndices,
                  final List<double[]> vertices, final List<Integer> neighbors, final List<P> neighborSites) {
        this.siteIndex = siteIndex;
        this.site = site;
        this.bounded = bounded;
        this.vertexIndices = List.copyOf(vertexIndices);
        this.vertices = List.copyOf(vertices);
        this.neighbors = List.copyOf(neighbors);
        this.neighborSites = List.copyOf(neighborSites);
        this.dimensions = site.getDimensions();
    }

    /**
     * Gets the index of the site of this cell.
     *
     * @return index in {@link VoronoiDiagramND#getSites()}. Duplicated sites share the cell (and index) of their
     * first occurrence.
     */
    public int getSiteIndex() {
        return siteIndex;
    }

    /**
     * Gets the site of this cell.
     *
     * @return site of this cell.
     */
    public P getSite() {
        return site;
    }

    /**
     * Indicates whether this cell is bounded.
     *
     * @return false for the cells of the sites that belong to a facet of the convex hull of the sites (they extend
     * to infinity), true otherwise.
     */
    public boolean isBounded() {
        return bounded;
    }

    /**
     * Gets the indices of the Voronoi vertices of this cell.
     *
     * @return indices in {@link VoronoiDiagramND#getVertices()}, in ascending order and without repetitions.
     */
    public List<Integer> getVertexIndices() {
        return vertexIndices;
    }

    /**
     * Gets the Voronoi vertices of this cell.
     *
     * @return copies of the vertices (coordinate arrays of {@code d} values), in the order of
     * {@link #getVertexIndices()}.
     */
    public List<double[]> getVertices() {
        return VoronoiDiagramND.copyOf(vertices);
    }

    /**
     * Gets the sites whose cells are adjacent to this one, which are the Delaunay neighbours of its site.
     *
     * @return indices in {@link VoronoiDiagramND#getSites()} of the first occurrence of each neighbour, in
     * ascending order. Neighbours that only touch this cell at a lower dimensional face (e.g. the diagonal sites
     * of a regular grid) are also reported, since they are Delaunay neighbours.
     */
    public List<Integer> getNeighbors() {
        return neighbors;
    }

    /**
     * Checks whether a point belongs to this cell, using {@link #DEFAULT_THRESHOLD}.
     *
     * @param point point to be checked.
     * @return true if the point is inside the cell or on its boundary, false otherwise.
     * @throws IllegalArgumentException if the point is null, has a different number of dimensions or non-finite
     *                                  coordinates.
     */
    public boolean isInside(final P point) {
        return isInside(point, DEFAULT_THRESHOLD);
    }

    /**
     * Checks whether a point belongs to this cell. A cell is the intersection of the half-spaces made of the points
     * that are closer to the site of the cell than to each neighbour, so the point is inside if it is not farther
     * from the bisector hyperplane of any neighbour than the provided threshold.
     *
     * @param point     point to be checked.
     * @param threshold distance tolerance. A point is accepted when it is at most this distance away from the
     *                  half-space of each neighbour. It must be positive or zero.
     * @return true if the point is inside the cell (or on its boundary within the threshold), false otherwise.
     * @throws IllegalArgumentException if the threshold is negative, or the point is null, has a different number
     *                                  of dimensions or non-finite coordinates.
     */
    public boolean isInside(final P point, final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException("threshold must be positive or zero");
        }
        final var q = VoronoiDiagramND.readQuery(point, dimensions);
        for (var j = 0; j < dimensions; j++) {
            q[j] -= site.getInhomogeneousCoordinate(j);
        }
        for (final var neighbor : neighborSites) {
            var sqrNorm = 0.0;
            var dot = 0.0;
            for (var j = 0; j < dimensions; j++) {
                final var m = neighbor.getInhomogeneousCoordinate(j) - site.getInhomogeneousCoordinate(j);
                sqrNorm += m * m;
                dot += q[j] * m;
            }
            // signed distance to the bisector hyperplane, positive at the side of the site
            final var distance = (sqrNorm - 2.0 * dot) / (2.0 * Math.sqrt(sqrNorm));
            if (distance < -threshold) {
                return false;
            }
        }
        return true;
    }

    /**
     * Gets the neighbour sites of this cell.
     *
     * @return copy of the list of neighbour sites, in the order of {@link #getNeighbors()}.
     */
    public List<P> getNeighborSites() {
        return new ArrayList<>(neighborSites);
    }

    /**
     * Gets the volume of this cell.
     * <p>
     * The convex hull of the vertices of a bounded cell is the cell itself, and it is filled by the Delaunay
     * triangulation of those vertices, so the volume is the sum of the volumes {@code |det| / d!} of the simplices
     * of that triangulation, where {@code det} is the determinant (see
     * {@link InPlaceLU#detInPlace(double[], int)}) of the {@code d} edge vectors leaving a vertex of the simplex.
     * </p>
     *
     * @return volume (area in 2D) of the cell, or {@link Double#POSITIVE_INFINITY} if the cell is unbounded.
     */
    public double getVolume() {
        if (!bounded) {
            return Double.POSITIVE_INFINITY;
        }
        return volumeOf(vertices);
    }

    /**
     * Intersects this cell with a box.
     * <p>
     * The result is the polytope made of the points of the box that are closer to the site of this cell than to
     * any of its neighbours, which is always bounded, even for unbounded cells. It is described both by its
     * half-spaces and by its vertices (see {@link ClippedCell}).
     * </p>
     *
     * @param box box to clip this cell with.
     * @return clipped cell, which is empty if the cell does not intersect the interior of the box.
     * @throws IllegalArgumentException if the box is null, has no bounds, its bounds have a different number of
     *                                  dimensions, are not finite or the lower bound is greater than the upper
     *                                  one in any dimension, or the number of subsets of constraints to be
     *                                  enumerated exceeds {@link #MAX_CLIP_SUBSETS}.
     */
    public ClippedCell clip(final Box<P> box) {
        if (box == null) {
            throw new IllegalArgumentException("box must not be null");
        }
        final var lo = VoronoiDiagramND.readQuery(box.getLo(), dimensions);
        final var hi = VoronoiDiagramND.readQuery(box.getHi(), dimensions);
        // tolerances are relative to the size of the box, so that clipping does not depend on the units
        var scale = 0.0;
        var magnitude = 0.0;
        for (var j = 0; j < dimensions; j++) {
            if (lo[j] > hi[j]) {
                throw new IllegalArgumentException("lower bound must not be greater than upper bound");
            }
            scale = Math.max(scale, hi[j] - lo[j]);
            magnitude = Math.max(magnitude, Math.max(Math.abs(lo[j]), Math.abs(hi[j])));
        }
        if (scale <= 0.0) {
            // box reduced to a point: fall back to its magnitude
            scale = Math.max(magnitude, Double.MIN_NORMAL);
        }

        final var constraints = buildConstraints(lo, hi);
        if (countSubsets(constraints.size(), dimensions) > MAX_CLIP_SUBSETS) {
            throw new IllegalArgumentException("too many constraints to be clipped: more than "
                    + MAX_CLIP_SUBSETS + " subsets would be enumerated");
        }

        final var tolerance = CLIP_TOLERANCE * scale;
        final var clippedVertices = enumerateVertices(constraints, tolerance);
        final var halfSpaces = new ArrayList<double[]>();
        for (final var constraint : constraints) {
            var tight = 0;
            for (final var vertex : clippedVertices) {
                if (Math.abs(evaluate(constraint, vertex)) <= tolerance) {
                    tight++;
                }
            }
            if (tight >= dimensions) {
                halfSpaces.add(constraint);
            }
        }
        return new ClippedCell(halfSpaces, clippedVertices);
    }

    /**
     * Computes the volume of the convex hull of a set of points, by summing the volumes of the simplices of their
     * Delaunay triangulation.
     *
     * @param points points (coordinate arrays of {@code d} values each).
     * @return volume of the convex hull, zero if the points do not span the whole space.
     */
    static double volumeOf(final List<double[]> points) {
        if (points.isEmpty()) {
            return 0.0;
        }
        final var d = points.getFirst().length;
        if (points.size() <= d || d < DelaunayTriangulatorND.MIN_DIMENSIONS
                || d > DelaunayTriangulatorND.MAX_DIMENSIONS) {
            return 0.0;
        }
        final var pointNDs = new ArrayList<PointND>(points.size());
        for (final var point : points) {
            pointNDs.add(new InhomogeneousPointND(point.clone()));
        }

        final DelaunayTriangulatorND.Triangulation triangulation;
        try {
            triangulation = new DelaunayTriangulatorND<PointND>().triangulate(pointNDs);
        } catch (final TriangulatorException e) {
            // degenerate (flat) or non-finite sets of points enclose no volume
            return 0.0;
        }

        final var factorial = FACTORIALS.factorial(d);
        final var edges = new double[d * d];
        var volume = 0.0;
        for (final var simplex : triangulation.simplices()) {
            final var origin = points.get(simplex[0]);
            for (var i = 1; i <= d; i++) {
                final var vertex = points.get(simplex[i]);
                for (var j = 0; j < d; j++) {
                    edges[i - 1 + j * d] = vertex[j] - origin[j];
                }
            }
            volume += Math.abs(InPlaceLU.detInPlace(edges, d)) / factorial;
        }
        return volume;
    }

    /**
     * Computes the affine rank of a set of points (the dimension of their affine hull) with
     * {@link DelaunayTriangulatorND#affineRank(double[], int, int, double)}, using a tolerance relative to the
     * largest coordinate difference with respect to the first point.
     *
     * @param points points (coordinate arrays of the same length).
     * @return rank, which is the dimension of the affine hull of the points, or 0 if it cannot be computed.
     */
    static int affineRank(final List<double[]> points) {
        if (points.size() < 2) {
            return 0;
        }
        final var first = points.getFirst();
        final var d = first.length;
        final var m = points.size();
        final var coordinates = new double[m * d];
        var max = 0.0;
        for (var i = 0; i < m; i++) {
            final var point = points.get(i);
            System.arraycopy(point, 0, coordinates, i * d, d);
            for (var j = 0; j < d; j++) {
                max = Math.max(max, Math.abs(point[j] - first[j]));
            }
        }
        try {
            return DelaunayTriangulatorND.affineRank(coordinates, m, d,
                    CLIP_TOLERANCE * Math.max(max, Double.MIN_NORMAL));
        } catch (final AlgebraException e) {
            // the decomposition failed: treat the points as degenerate (no volume)
            return 0;
        }
    }

    /**
     * Builds the normalized constraints {@code a . x <= b} (stored as {@code d + 1} values {@code a, b}, with
     * {@code |a| = 1}) of the neighbour bisectors and of the faces of a box.
     *
     * @param lo lower bound of the box.
     * @param hi upper bound of the box.
     * @return constraints.
     */
    private List<double[]> buildConstraints(final double[] lo, final double[] hi) {
        final var result = new ArrayList<double[]>(neighborSites.size() + 2 * dimensions);
        for (final var neighbor : neighborSites) {
            final var constraint = new double[dimensions + 1];
            var norm = 0.0;
            for (var j = 0; j < dimensions; j++) {
                constraint[j] = neighbor.getInhomogeneousCoordinate(j) - site.getInhomogeneousCoordinate(j);
                norm += constraint[j] * constraint[j];
            }
            norm = Math.sqrt(norm);
            var b = 0.0;
            for (var j = 0; j < dimensions; j++) {
                constraint[j] /= norm;
                b += constraint[j] * 0.5 * (neighbor.getInhomogeneousCoordinate(j)
                        + site.getInhomogeneousCoordinate(j));
            }
            constraint[dimensions] = b;
            result.add(constraint);
        }
        for (var j = 0; j < dimensions; j++) {
            final var upper = new double[dimensions + 1];
            upper[j] = 1.0;
            upper[dimensions] = hi[j];
            result.add(upper);

            final var lower = new double[dimensions + 1];
            lower[j] = -1.0;
            lower[dimensions] = -lo[j];
            result.add(lower);
        }
        return result;
    }

    /**
     * Counts the subsets of {@code k} elements of a set of {@code n} elements, saturating at
     * {@link Double#POSITIVE_INFINITY}.
     *
     * @param n number of elements.
     * @param k size of the subsets.
     * @return binomial coefficient.
     */
    private static double countSubsets(final int n, final int k) {
        if (k > n) {
            return 0.0;
        }
        var result = 1.0;
        for (var i = 1; i <= k; i++) {
            result = result * (n - k + i) / i;
        }
        return result;
    }

    /**
     * Enumerates the vertices of the polytope defined by constraints, solving every subset of {@code d}
     * constraints taken as equalities and keeping the solutions that satisfy all the constraints.
     *
     * @param constraints normalized constraints.
     * @param tolerance   distance tolerance.
     * @return distinct vertices of the polytope, or none if the polytope has an empty interior.
     */
    private List<double[]> enumerateVertices(final List<double[]> constraints, final double tolerance) {
        final var m = constraints.size();
        final var d = dimensions;
        final var a = new double[d * d];
        final var pivot = new int[d];
        final var selection = new int[d];
        for (var i = 0; i < d; i++) {
            selection[i] = i;
        }

        final var result = new ArrayList<double[]>();
        do {
            final var b = new double[d];
            for (var i = 0; i < d; i++) {
                final var constraint = constraints.get(selection[i]);
                for (var j = 0; j < d; j++) {
                    a[i + j * d] = constraint[j];
                }
                b[i] = constraint[d];
            }
            try {
                InPlaceLU.solveInPlace(a, d, pivot, b);
            } catch (final SingularMatrixException e) {
                continue;
            }
            if (isFeasible(constraints, b, tolerance) && !contains(result, b, tolerance)) {
                result.add(b);
            }
        } while (nextSubset(selection, m));

        if (result.size() <= d || affineRank(result) < d) {
            return new ArrayList<>();
        }
        return result;
    }

    /**
     * Moves a selection of indices to the next subset in lexicographic order.
     *
     * @param selection indices of the current subset, in ascending order. Updated in place.
     * @param n         number of elements.
     * @return false if the selection was the last subset.
     */
    private static boolean nextSubset(final int[] selection, final int n) {
        final var k = selection.length;
        var i = k - 1;
        while (i >= 0 && selection[i] == n - k + i) {
            i--;
        }
        if (i < 0) {
            return false;
        }
        selection[i]++;
        for (var j = i + 1; j < k; j++) {
            selection[j] = selection[j - 1] + 1;
        }
        return true;
    }

    /**
     * Checks whether a point satisfies all the constraints.
     *
     * @param constraints constraints.
     * @param point       point to be checked.
     * @param tolerance   distance tolerance.
     * @return true if satisfied.
     */
    private boolean isFeasible(final List<double[]> constraints, final double[] point, final double tolerance) {
        for (final var j : point) {
            if (!Double.isFinite(j)) {
                return false;
            }
        }
        for (final var constraint : constraints) {
            if (evaluate(constraint, point) > tolerance) {
                return false;
            }
        }
        return true;
    }

    /**
     * Evaluates {@code a . x - b} for a constraint.
     *
     * @param constraint constraint, as {@code a, b}.
     * @param point      point.
     * @return signed distance to the constraint hyperplane, positive when it is violated.
     */
    private double evaluate(final double[] constraint, final double[] point) {
        var value = -constraint[dimensions];
        for (var j = 0; j < dimensions; j++) {
            value += constraint[j] * point[j];
        }
        return value;
    }

    /**
     * Checks whether a list already contains a point, within a tolerance.
     *
     * @param list      list of points.
     * @param point     point to be searched.
     * @param tolerance maximum difference in any coordinate.
     * @return true if found.
     */
    private boolean contains(final List<double[]> list, final double[] point, final double tolerance) {
        for (final var other : list) {
            var close = true;
            for (var j = 0; j < dimensions && close; j++) {
                close = Math.abs(other[j] - point[j]) <= tolerance;
            }
            if (close) {
                return true;
            }
        }
        return false;
    }

    /**
     * Result of clipping a {@link VoronoiCellND} with a box: a bounded convex polytope described by its
     * half-spaces and its vertices.
     * <p>
     * Each half-space is stored as {@code d + 1} values {@code (a_1, ..., a_d, b)} and contains the points
     * {@code x} such that {@code a . x <= b}, with {@code |a| = 1}. Only the half-spaces that support a facet
     * (at least {@code d} vertices lie on them) are kept.
     * </p>
     *
     * @param halfSpaces half-spaces of the polytope.
     * @param vertices   vertices of the polytope (empty if the polytope is empty).
     */
    public record ClippedCell(List<double[]> halfSpaces, List<double[]> vertices) {

        /**
         * Constructor, which makes defensive copies of the half-spaces and the vertices.
         */
        public ClippedCell {
            halfSpaces = List.copyOf(VoronoiDiagramND.copyOf(halfSpaces));
            vertices = List.copyOf(VoronoiDiagramND.copyOf(vertices));
        }

        /**
         * Gets the half-spaces of the polytope.
         *
         * @return copies of the half-spaces, each one as {@code d + 1} values {@code (a, b)}.
         */
        @Override
        public List<double[]> halfSpaces() {
            return VoronoiDiagramND.copyOf(halfSpaces);
        }

        /**
         * Gets the vertices of the polytope.
         *
         * @return copies of the vertices, each one as {@code d} coordinates.
         */
        @Override
        public List<double[]> vertices() {
            return VoronoiDiagramND.copyOf(vertices);
        }

        /**
         * Indicates whether the polytope is empty, which happens when it has less than {@code d + 1} affinely
         * independent vertices (it encloses no volume).
         *
         * @return true if empty.
         */
        public boolean isEmpty() {
            if (vertices.isEmpty()) {
                return true;
            }
            final var d = vertices.getFirst().length;
            return vertices.size() <= d || affineRank(vertices) < d;
        }

        /**
         * Gets the volume of the polytope, computed as the sum of the volumes of the simplices of the Delaunay
         * triangulation of its vertices (see {@link VoronoiCellND#getVolume()}).
         *
         * @return volume (area in 2D), zero if empty.
         */
        public double getVolume() {
            return volumeOf(vertices);
        }
    }
}
