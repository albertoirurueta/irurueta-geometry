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

import com.irurueta.algebra.InPlaceLU;
import com.irurueta.algebra.SingularMatrixException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/**
 * Voronoi diagram of a set of points (sites) in any number of dimensions {@code d}, between
 * {@link DelaunayTriangulatorND#MIN_DIMENSIONS} and {@link DelaunayTriangulatorND#MAX_DIMENSIONS}.
 * <p>
 * The Voronoi diagram partitions the space into cells, one for each site, made of the points that are closer to
 * that site than to any other one. It is the dual of the Delaunay triangulation of the sites: Voronoi vertices are
 * the circumcentres of the Delaunay simplices and Voronoi cells ({@link VoronoiCellND}) are dual to the sites.
 * </p>
 * <p>
 * This class generalizes {@link VoronoiDiagram2D} and {@link VoronoiDiagram3D} with the following differences:
 * </p>
 * <ul>
 *     <li>The diagram is built from the triangulation of {@link DelaunayTriangulatorND}, which covers the whole
 *     convex hull of the sites.</li>
 *     <li>Voronoi vertices are the circumcentres of the Delaunay simplices, obtained by solving a {@code d x d}
 *     linear system with {@link InPlaceLU} on reusable buffers. Vertices closer than a tolerance relative to the
 *     size of the sites (cospherical sites, such as the corners of a hypercube, share the circumsphere of several
 *     simplices) are merged.</li>
 *     <li>No ordered edge or face structures are exposed: a cell is described by its site, its neighbour sites,
 *     its vertices and whether it is bounded.</li>
 *     <li>Nearest site queries use a {@link KDTreeND} built over copies of the distinct sites.</li>
 * </ul>
 * <p>
 * Limits: the number of Delaunay simplices (and thus of Voronoi vertices) can grow as {@code O(n^ceil(d/2))} for
 * {@code n} sites, and the robustness of the floating point computations of circumcentres degrades as the
 * dimension grows. For nearest site queries in more than about 6 to 8 dimensions a {@link KDTreeND} on the sites
 * is usually preferable to building a full diagram.
 * </p>
 * <p>
 * Instances of this class are not thread-safe: they are meant to be built and queried from a single thread for
 * performance reasons.
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-de-berg">bib-de-berg</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-bowyer">bib-bowyer</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-watson">bib-watson</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-shewchuk">bib-shewchuk</a>.
 * </p>
 *
 * @param <P> type of the sites.
 */
public final class VoronoiDiagramND<P extends Point<P>> {

    /**
     * Relative tolerance (to the size of the bounding box of the sites) below which Voronoi vertices are merged.
     * It is looser than the tolerance used for degeneracy tests on purpose: circumcentres of cospherical sites are
     * computed from different simplices and differ by round-off error that grows with the circumradius.
     */
    private static final double MERGE_TOLERANCE = 1e-9;

    /**
     * Sites, as provided.
     */
    private final List<P> sites;

    /**
     * Number of dimensions.
     */
    private final int dimensions;

    /**
     * Indices (in {@link #sites}) of the first occurrence of each distinct site.
     */
    private final List<Integer> distinctSites;

    /**
     * For each site, index of its first occurrence.
     */
    private final int[] firstOccurrence;

    /**
     * Delaunay simplices, using indices of {@link #sites} (positively oriented).
     */
    private final List<int[]> simplices;

    /**
     * Voronoi vertices.
     */
    private final List<double[]> vertices;

    /**
     * Cells, one for each site (duplicates share the instance of their first occurrence).
     */
    private final List<VoronoiCellND<P>> cells;

    /**
     * Tree to find the nearest site.
     */
    private final KDTreeND tree;

    /**
     * Constructor.
     *
     * @param sites sites of the diagram. Duplicated sites are merged (they share the cell of their first
     *              occurrence).
     * @throws IllegalArgumentException if sites are null or empty, contain null elements, do not share the same
     *                                  number of dimensions, or their dimension is not between
     *                                  {@link DelaunayTriangulatorND#MIN_DIMENSIONS} and
     *                                  {@link DelaunayTriangulatorND#MAX_DIMENSIONS}.
     * @throws VoronoiException         if there are less than {@code d + 1} distinct sites, they lie in an affine
     *                                  subspace of dimension lower than {@code d}, have non-finite coordinates or
     *                                  the diagram cannot be computed (e.g. non-finite circumcentres).
     */
    public VoronoiDiagramND(final List<P> sites) throws VoronoiException {
        final DelaunayTriangulatorND.Triangulation triangulation;
        try {
            triangulation = new DelaunayTriangulatorND<P>().triangulate(sites);
        } catch (final TriangulatorException e) {
            throw new VoronoiException("unable to triangulate the sites", e);
        }

        this.sites = List.copyOf(sites);
        final var n = this.sites.size();
        final var d = this.sites.getFirst().getDimensions();
        dimensions = d;
        distinctSites = triangulation.uniqueToOriginal();
        simplices = triangulation.simplices();

        firstOccurrence = new int[n];
        final var seen = new HashMap<List<Double>, Integer>();
        final var coordinates = new double[n * d];
        for (var i = 0; i < n; i++) {
            final var point = this.sites.get(i);
            final var key = new ArrayList<Double>(d);
            for (var j = 0; j < d; j++) {
                final var value = point.getInhomogeneousCoordinate(j);
                coordinates[i * d + j] = value;
                // adding zero converts negative zeros to positive ones, so that they compare as equal
                key.add(value + 0.0);
            }
            final var first = seen.putIfAbsent(key, i);
            firstOccurrence[i] = first == null ? i : first;
        }

        final var tolerance = MERGE_TOLERANCE * size(coordinates, distinctSites, d);
        final var vertexOf = new int[simplices.size()];
        final var computed = new ArrayList<double[]>();
        buildVertices(coordinates, d, tolerance, vertexOf, computed);
        vertices = List.copyOf(computed);

        cells = buildCells(triangulation, vertexOf);
        tree = buildTree(coordinates, d);
    }

    /**
     * Gets the sites of this diagram.
     *
     * @return unmodifiable list of sites, in the order they were provided.
     */
    public List<P> getSites() {
        return sites;
    }

    /**
     * Gets the number of sites, duplicates included.
     *
     * @return number of sites.
     */
    public int getNumSites() {
        return sites.size();
    }

    /**
     * Gets the number of distinct sites (duplicates are counted once).
     *
     * @return number of distinct sites.
     */
    public int getNumDistinctSites() {
        return distinctSites.size();
    }

    /**
     * Gets the number of dimensions of the diagram.
     *
     * @return number of dimensions.
     */
    public int getDimensions() {
        return dimensions;
    }

    /**
     * Gets the Voronoi vertices, which are the (merged) circumcentres of the Delaunay simplices.
     *
     * @return copies of the vertices, as coordinate arrays of {@code d} values.
     */
    public List<double[]> getVertices() {
        return copyOf(vertices);
    }

    /**
     * Gets the Voronoi cells.
     *
     * @return unmodifiable list with one cell for each site. Duplicated sites share the cell of their first
     * occurrence.
     */
    public List<VoronoiCellND<P>> getCells() {
        return cells;
    }

    /**
     * Gets the cell of a site.
     *
     * @param index index of the site.
     * @return cell of the site (the cell of the first occurrence for duplicated sites).
     * @throws IndexOutOfBoundsException if the index is out of range.
     */
    public VoronoiCellND<P> getCell(final int index) {
        return cells.get(index);
    }

    /**
     * Gets the Delaunay simplices the diagram is built from.
     *
     * @return copies of the simplices, each one with {@code d + 1} indices of {@link #getSites()} (first
     * occurrence of each site), positively oriented.
     */
    public List<int[]> getDelaunaySimplices() {
        final var result = new ArrayList<int[]>(simplices.size());
        for (final var simplex : simplices) {
            result.add(simplex.clone());
        }
        return result;
    }

    /**
     * Clips every cell of this diagram with a box.
     *
     * @param box box to clip the cells with.
     * @return one clipped cell for each site, in the order of {@link #getCells()} (duplicated sites share the
     * clipped cell of their first occurrence). Cells that do not intersect the box have an empty clipped cell
     * (see {@link VoronoiCellND.ClippedCell#isEmpty()}).
     * @throws IllegalArgumentException if the box is invalid or a cell exceeds
     *                                  {@link VoronoiCellND#MAX_CLIP_SUBSETS} (see
     *                                  {@link VoronoiCellND#clip(Box)}).
     */
    public List<VoronoiCellND.ClippedCell> getClippedCells(final Box<P> box) {
        final var result = new ArrayList<VoronoiCellND.ClippedCell>(cells.size());
        for (var i = 0; i < cells.size(); i++) {
            if (firstOccurrence[i] == i) {
                result.add(cells.get(i).clip(box));
            } else {
                result.add(result.get(firstOccurrence[i]));
            }
        }
        return List.copyOf(result);
    }

    /**
     * Finds the index of the site that is nearest to a point.
     *
     * @param point point to be checked.
     * @return index of the nearest site (the first occurrence if it is duplicated).
     * @throws IllegalArgumentException if the point is null, has a different number of dimensions or non-finite
     *                                  coordinates.
     */
    public int findNearestSiteIndex(final P point) {
        final var query = new InhomogeneousPointND(readQuery(point, dimensions));
        return distinctSites.get(tree.nearestIndex(query));
    }

    /**
     * Finds the site that is nearest to a point.
     *
     * @param point point to be checked.
     * @return nearest site.
     * @throws IllegalArgumentException if the point is null, has a different number of dimensions or non-finite
     *                                  coordinates.
     */
    public P findNearestSite(final P point) {
        return sites.get(findNearestSiteIndex(point));
    }

    /**
     * Makes a deep copy of a list of coordinate arrays.
     *
     * @param arrays arrays to be copied.
     * @return new list with copies of the arrays.
     */
    static List<double[]> copyOf(final List<double[]> arrays) {
        final var result = new ArrayList<double[]>(arrays.size());
        for (final var array : arrays) {
            result.add(array.clone());
        }
        return result;
    }

    /**
     * Reads and validates the coordinates of a query point.
     *
     * @param point      point to be read.
     * @param dimensions expected number of dimensions.
     * @param <P>        type of the point.
     * @return coordinates of the point.
     * @throws IllegalArgumentException if the point is null, has a different number of dimensions or non-finite
     *                                  coordinates.
     */
    static <P extends Point<P>> double[] readQuery(final P point, final int dimensions) {
        if (point == null) {
            throw new IllegalArgumentException("point must not be null");
        }
        if (point.getDimensions() != dimensions) {
            throw new IllegalArgumentException("point must have " + dimensions + " dimensions");
        }
        final var result = new double[dimensions];
        for (var j = 0; j < dimensions; j++) {
            result[j] = point.getInhomogeneousCoordinate(j);
            if (!Double.isFinite(result[j])) {
                throw new IllegalArgumentException("point must have finite coordinates");
            }
        }
        return result;
    }

    /**
     * Computes the largest extent of the bounding box of the distinct sites.
     *
     * @param coordinates row-major coordinates of all the sites.
     * @param distinct    indices of the distinct sites.
     * @param d           number of dimensions.
     * @return largest extent.
     */
    private static double size(final double[] coordinates, final List<Integer> distinct, final int d) {
        var size = 0.0;
        for (var j = 0; j < d; j++) {
            var min = Double.POSITIVE_INFINITY;
            var max = Double.NEGATIVE_INFINITY;
            for (final var index : distinct) {
                final var value = coordinates[index * d + j];
                min = Math.min(min, value);
                max = Math.max(max, value);
            }
            size = Math.max(size, max - min);
        }
        return size;
    }

    /**
     * Computes the circumcentre of every Delaunay simplex and merges the ones closer than a tolerance.
     *
     * @param coordinates row-major coordinates of all the sites.
     * @param d           number of dimensions.
     * @param tolerance   distance below which vertices are merged.
     * @param vertexOf    array where the vertex index of each simplex is stored.
     * @param result      list where distinct vertices are stored.
     * @throws VoronoiException if a circumcentre cannot be computed or is not finite.
     */
    private void buildVertices(final double[] coordinates, final int d, final double tolerance,
                               final int[] vertexOf, final List<double[]> result) throws VoronoiException {
        final var a = new double[d * d];
        final var pivot = new int[d];
        final var grid = new HashMap<GridKey, List<Integer>>();
        final var cell = new long[d];
        final var base = new long[d];
        final var other = new long[d];
        final var step = 2.0 * tolerance;
        for (var s = 0; s < simplices.size(); s++) {
            final var centre = circumcentre(simplices.get(s), coordinates, d, a, pivot);

            for (var j = 0; j < d; j++) {
                final var scaled = Math.floor(centre[j] / step);
                base[j] = (long) scaled;
                // position within the grid cell: neighbours closer than the tolerance can only lie in the
                // adjacent cell at the nearest side
                other[j] = centre[j] - scaled * step < tolerance ? base[j] - 1 : base[j] + 1;
            }

            var found = -1;
            for (var mask = 0; mask < (1 << d) && found < 0; mask++) {
                for (var j = 0; j < d; j++) {
                    cell[j] = (mask >> j & 1) == 0 ? base[j] : other[j];
                }
                final var candidates = grid.get(new GridKey(cell));
                if (candidates != null) {
                    found = findClose(candidates, result, centre, tolerance);
                }
            }

            if (found < 0) {
                found = result.size();
                result.add(centre);
                grid.computeIfAbsent(new GridKey(base.clone()), k -> new ArrayList<>()).add(found);
            }
            vertexOf[s] = found;
        }
    }

    /**
     * Finds a vertex closer than a tolerance to a point.
     *
     * @param candidates indices of the vertices to be checked.
     * @param vertices   all vertices.
     * @param point      point to be checked.
     * @param tolerance  maximum difference in any coordinate.
     * @return index of the vertex or -1 if none is close enough.
     */
    private static int findClose(final List<Integer> candidates, final List<double[]> vertices,
                                 final double[] point, final double tolerance) {
        for (final var candidate : candidates) {
            final var vertex = vertices.get(candidate);
            var close = true;
            for (var j = 0; j < point.length && close; j++) {
                close = Math.abs(vertex[j] - point[j]) <= tolerance;
            }
            if (close) {
                return candidate;
            }
        }
        return -1;
    }

    /**
     * Computes the circumcentre of a simplex by solving {@code 2 (p_i - p_0) . x = |p_i - p_0|^2} for the
     * circumcentre {@code x} relative to the first vertex.
     *
     * @param simplex     indices of the {@code d + 1} vertices of the simplex.
     * @param coordinates row-major coordinates of all the sites.
     * @param d           number of dimensions.
     * @param a           reusable column-major {@code d x d} buffer.
     * @param pivot       reusable pivot buffer of {@code d} values.
     * @return circumcentre.
     * @throws VoronoiException if the simplex is degenerate or the circumcentre is not finite.
     */
    private static double[] circumcentre(final int[] simplex, final double[] coordinates, final int d,
                                         final double[] a, final int[] pivot) throws VoronoiException {
        final var origin = simplex[0] * d;
        final var b = new double[d];
        for (var i = 1; i <= d; i++) {
            final var offset = simplex[i] * d;
            var sqrNorm = 0.0;
            for (var j = 0; j < d; j++) {
                final var diff = coordinates[offset + j] - coordinates[origin + j];
                a[i - 1 + j * d] = 2.0 * diff;
                sqrNorm += diff * diff;
            }
            b[i - 1] = sqrNorm;
        }
        try {
            InPlaceLU.solveInPlace(a, d, pivot, b);
        } catch (final SingularMatrixException e) {
            throw new VoronoiException("degenerate simplex: circumcentre cannot be computed", e);
        }
        for (var j = 0; j < d; j++) {
            b[j] += coordinates[origin + j];
            if (!Double.isFinite(b[j])) {
                throw new VoronoiException("circumcentre is not finite");
            }
        }
        return b;
    }

    /**
     * Builds the cells of all sites.
     *
     * @param triangulation triangulation of the sites.
     * @param vertexOf      vertex index of each simplex.
     * @return unmodifiable list of cells.
     */
    private List<VoronoiCellND<P>> buildCells(final DelaunayTriangulatorND.Triangulation triangulation,
                                              final int[] vertexOf) {
        final var n = sites.size();
        final var vertexSets = new ArrayList<Set<Integer>>(n);
        final var neighborSets = new ArrayList<Set<Integer>>(n);
        for (var i = 0; i < n; i++) {
            final var distinct = firstOccurrence[i] == i;
            vertexSets.add(distinct ? new TreeSet<>() : null);
            neighborSets.add(distinct ? new TreeSet<>() : null);
        }

        final var onHull = new boolean[n];
        final var neighbours = triangulation.neighbours();
        for (var s = 0; s < simplices.size(); s++) {
            final var simplex = simplices.get(s);
            for (var i = 0; i <= dimensions; i++) {
                vertexSets.get(simplex[i]).add(vertexOf[s]);
                for (var k = 0; k <= dimensions; k++) {
                    if (k != i) {
                        neighborSets.get(simplex[i]).add(simplex[k]);
                    }
                }
                if (neighbours.get(s)[i] < 0) {
                    // the facet opposite to vertex i belongs to the convex hull
                    for (var k = 0; k <= dimensions; k++) {
                        if (k != i) {
                            onHull[simplex[k]] = true;
                        }
                    }
                }
            }
        }

        final var result = new ArrayList<VoronoiCellND<P>>(n);
        for (var i = 0; i < n; i++) {
            if (firstOccurrence[i] != i) {
                result.add(result.get(firstOccurrence[i]));
                continue;
            }
            final var vertexIndices = new ArrayList<>(vertexSets.get(i));
            final var cellVertices = new ArrayList<double[]>(vertexIndices.size());
            for (final var index : vertexIndices) {
                cellVertices.add(vertices.get(index));
            }
            final var neighborIndices = new ArrayList<>(neighborSets.get(i));
            final var neighborSites = new ArrayList<P>(neighborIndices.size());
            for (final var index : neighborIndices) {
                neighborSites.add(sites.get(index));
            }
            result.add(new VoronoiCellND<>(i, sites.get(i), !onHull[i], vertexIndices, cellVertices,
                    neighborIndices, neighborSites));
        }
        return List.copyOf(result);
    }

    /**
     * Builds the tree used to find the nearest site. There are always at least {@code d + 1 >=}
     * {@link KDTree#MIN_PTS} distinct sites, so a brute force search is never needed.
     *
     * @param coordinates row-major coordinates of all the sites.
     * @param d           number of dimensions.
     * @return tree over the distinct sites.
     */
    private KDTreeND buildTree(final double[] coordinates, final int d) {
        final var points = new ArrayList<InhomogeneousPointND>(distinctSites.size());
        for (final var index : distinctSites) {
            points.add(new InhomogeneousPointND(Arrays.copyOfRange(coordinates, index * d,
                    (index + 1) * d)));
        }
        return new KDTreeND(points);
    }

    /**
     * Key of a grid cell used to merge vertices.
     *
     * @param cell indices of the grid cell along each dimension.
     */
    private record GridKey(long[] cell) {

        @Override
        public boolean equals(final Object obj) {
            return obj instanceof GridKey other && Arrays.equals(cell, other.cell);
        }

        @Override
        public int hashCode() {
            return Arrays.hashCode(cell);
        }
    }
}
