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

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Voronoi diagram of a set of 2D points (sites).
 * <p>
 * The Voronoi diagram partitions the plane into cells, one for each site, made of the points that are closer to that
 * site than to any other one. It is the dual of the Delaunay triangulation of the sites: Voronoi vertices are the
 * circumcentres of the Delaunay triangles, Voronoi edges are dual to Delaunay edges and Voronoi cells are dual to
 * the sites. The implementation follows Numerical Recipes 3rd edition (section 21.7.2, {@code Voronoi}) with the
 * following differences:
 * </p>
 * <ul>
 *     <li>The diagram is built from the <b>repaired</b> triangulation provided by
 *     {@link DelaunayTriangulator2D}, which covers the whole convex hull of the sites, instead of the raw output
 *     of the Delaunay algorithm (which might miss thin triangles on the hull).</li>
 *     <li>Each edge is stored <b>once</b> (see {@link VoronoiEdge2D}), referencing its left and right sites, while
 *     Numerical Recipes stores every edge twice, once for each site.</li>
 *     <li>Edges going to infinity (dual to the edges of the convex hull) are explicit <b>rays</b> whose direction is
 *     the outward normal of the hull edge, instead of segments closed at an arbitrary big distance.</li>
 *     <li>The cyclic order of the triangles around each site is obtained from a map of directed edges of the final
 *     triangle list, circumnavigating each site.</li>
 *     <li>Voronoi vertices closer than a tolerance relative to the size of the bounding box of the sites are merged
 *     (cocircular sites, such as the ones of regular grids, produce coincident circumcentres), and the resulting
 *     zero-length edges are dropped.</li>
 *     <li>Colinear sites and the case of exactly 2 distinct sites (where the Delaunay triangulation does not
 *     exist) are handled explicitly: there are no Voronoi vertices, all cells are unbounded and all edges are full
 *     lines (perpendicular bisectors of consecutive sites).</li>
 *     <li>Duplicated sites are allowed: all of them share the cell of the first occurrence.</li>
 * </ul>
 * <p>
 * The cells of the sites lying on the boundary of the convex hull (including sites that are colinear with hull
 * vertices) are unbounded. Use {@link #getClippedCells(Box2D)} to obtain finite polygons.
 * </p>
 * <p>
 * Instances of this class are immutable. Nevertheless they are not meant to be shared between threads while being
 * built, since the library is designed to be used from a single thread for performance reasons.
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-nr-voronoi">bib-nr-voronoi</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-de-berg">bib-de-berg</a>.
 * </p>
 */
public final class VoronoiDiagram2D {

    /**
     * Minimum number of distinct sites needed to build a Voronoi diagram.
     */
    public static final int MIN_SITES = 2;

    /**
     * Relative tolerance (to the size of the bounding box of the sites) below which Voronoi vertices are merged.
     * It is looser than the {@code DelaunayTriangulator2D.RELATIVE_TOLERANCE} (1e-12) used for degeneracy tests on purpose:
     * circumcentres of co-circular sites, such as those of regular grids, are computed from different triangles and differ by round-off error that grows with the circumradius, so a 1e-12 tolerance
     * would leave duplicated vertices and zero-length edges or zero-area faces.
     */
    private static final double MERGE_TOLERANCE = 1e-9;

    /**
     * Number of vertices of a triangle.
     */
    private static final int TRIANGLE_VERTICES = 3;

    /**
     * Message of the exception raised when sites are not valid.
     */
    private static final String SITE_NOT_VALID = "sites must be finite points not located at infinity";

    /**
     * Message of the exception raised when the triangulation around a site is not consistent.
     */
    private static final String INCONSISTENT = "inconsistent triangulation around a site";

    /**
     * Copies of the provided sites.
     */
    private final List<Point2D> sites;

    /**
     * Index of the first occurrence of each site, being the site itself if it is not a duplicate.
     */
    private final int[] firstOccurrence;

    /**
     * Indices of the distinct sites, in ascending order.
     */
    private final List<Integer> distinctSites;

    /**
     * Voronoi vertices.
     */
    private final List<Point2D> vertices;

    /**
     * Voronoi edges.
     */
    private final List<VoronoiEdge2D> edges;

    /**
     * Cells, one for each provided site (duplicated sites share the cell of their first occurrence).
     */
    private final List<VoronoiCell2D> cells;

    /**
     * Delaunay triangles dual to the Voronoi vertices. Empty when sites are colinear.
     */
    private final List<int[]> triangles;

    /**
     * Indicates whether all sites are colinear.
     */
    private final boolean colinear;

    /**
     * K-D tree used to find nearest sites, or null when there are less than {@link KDTree#MIN_PTS} distinct sites.
     */
    private final KDTree2D tree;

    /**
     * Builds the Voronoi diagram of a set of sites.
     *
     * @param sites sites of the diagram. Duplicated sites are allowed.
     * @throws VoronoiException         if there are less than {@link #MIN_SITES} distinct sites, any site is a
     *                                  point at infinity or has non-finite coordinates, or the sites cannot be
     *                                  triangulated.
     * @throws IllegalArgumentException if the list of sites, or any site, is null.
     */
    public VoronoiDiagram2D(final List<Point2D> sites) throws VoronoiException {
        if (sites == null) {
            throw new IllegalArgumentException("sites must not be null");
        }
        final var n = sites.size();
        final var x = new double[n];
        final var y = new double[n];
        this.sites = new ArrayList<>(n);
        for (var i = 0; i < n; i++) {
            final var site = sites.get(i);
            if (site == null) {
                throw new IllegalArgumentException("sites must not contain null elements");
            }
            if (site.isAtInfinity()) {
                throw new VoronoiException(SITE_NOT_VALID);
            }
            x[i] = site.getInhomX();
            y[i] = site.getInhomY();
            if (!Double.isFinite(x[i]) || !Double.isFinite(y[i])) {
                throw new VoronoiException(SITE_NOT_VALID);
            }
            this.sites.add(new InhomogeneousPoint2D(x[i], y[i]));
        }

        firstOccurrence = new int[n];
        final var distinct = new ArrayList<Integer>(n);
        final var seen = new HashMap<Coordinates, Integer>();
        for (var i = 0; i < n; i++) {
            final var first = seen.putIfAbsent(new Coordinates(x[i] + 0.0, y[i] + 0.0), i);
            firstOccurrence[i] = first == null ? i : first;
            if (first == null) {
                distinct.add(i);
            }
        }
        if (distinct.size() < MIN_SITES) {
            throw new VoronoiException("at least " + MIN_SITES + " distinct sites are required");
        }
        distinctSites = List.copyOf(distinct);

        colinear = areColinear(x, y, distinct);
        final Parts parts;
        if (colinear) {
            triangles = List.of();
            parts = buildColinear(x, y, distinct, this.sites);
        } else {
            try {
                triangles = new DelaunayTriangulator2D().triangulateForVoronoi(this.sites).triangles();
            } catch (final TriangulatorException e) {
                throw new VoronoiException("sites cannot be triangulated", e);
            }
            parts = buildGeneral(x, y, firstOccurrence, triangles, this.sites);
        }
        vertices = parts.vertices();
        edges = List.copyOf(parts.edges());

        final var cellList = new ArrayList<VoronoiCell2D>(n);
        for (var i = 0; i < n; i++) {
            cellList.add(parts.cells().get(firstOccurrence[i]));
        }
        cells = List.copyOf(cellList);

        if (distinct.size() >= KDTree.MIN_PTS) {
            final var distinctPoints = new ArrayList<Point2D>(distinct.size());
            for (final var index : distinct) {
                distinctPoints.add(this.sites.get(index));
            }
            tree = new KDTree2D(distinctPoints);
        } else {
            tree = null;
        }
    }

    /**
     * Gets the sites used to build this diagram.
     *
     * @return copies of the sites, in the order they were provided.
     */
    public List<Point2D> getSites() {
        return copyPoints(sites);
    }

    /**
     * Gets the number of provided sites, including duplicates.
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
     * Gets the Voronoi vertices, which are the circumcentres of the Delaunay triangles (coincident circumcentres,
     * such as the ones of cocircular sites, are merged).
     *
     * @return copies of the vertices. It is empty when all sites are colinear.
     */
    public List<Point2D> getVertices() {
        return copyPoints(vertices);
    }

    /**
     * Gets the Voronoi edges. Each edge is stored only once.
     *
     * @return edges.
     */
    public List<VoronoiEdge2D> getEdges() {
        return edges;
    }

    /**
     * Gets the cells, one for each provided site. Duplicated sites share the cell of their first occurrence.
     *
     * @return cells, in the same order as the sites.
     */
    public List<VoronoiCell2D> getCells() {
        return cells;
    }

    /**
     * Gets the cell of a site.
     *
     * @param siteIndex index of the site.
     * @return cell of the site.
     * @throws IndexOutOfBoundsException if the index is not valid.
     */
    public VoronoiCell2D getCell(final int siteIndex) {
        return cells.get(siteIndex);
    }

    /**
     * Gets the Delaunay triangles dual to the Voronoi vertices (before merging coincident vertices). Each triangle
     * contains three indices of sites, in counter-clockwise order.
     *
     * @return triangles. It is empty when all sites are colinear.
     */
    public List<int[]> getDelaunayTriangles() {
        final var result = new ArrayList<int[]>(triangles.size());
        for (final var triangle : triangles) {
            result.add(triangle.clone());
        }
        return result;
    }

    /**
     * Indicates whether all sites are colinear (this includes the case of exactly 2 distinct sites). In such case
     * there are no vertices, all cells are unbounded and all edges are lines.
     *
     * @return true if sites are colinear, false otherwise.
     */
    public boolean areSitesColinear() {
        return colinear;
    }

    /**
     * Finds the site that is closest to a point, which is the site whose cell contains the point.
     *
     * @param point point to be checked.
     * @return index of the closest site. If the closest site is duplicated, the index of its first occurrence.
     * @throws IllegalArgumentException if the point is null or is located at infinity.
     */
    public int findNearestSiteIndex(final Point2D point) {
        if (point == null || point.isAtInfinity()) {
            throw new IllegalArgumentException("point must not be null nor located at infinity");
        }
        if (tree != null) {
            return distinctSites.get(tree.nearestIndex(point));
        }
        var best = distinctSites.getFirst();
        var bestDistance = Double.POSITIVE_INFINITY;
        for (final var index : distinctSites) {
            final var distance = sites.get(index).distanceTo(point);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = index;
            }
        }
        return best;
    }

    /**
     * Finds the site that is closest to a point, which is the site whose cell contains the point.
     *
     * @param point point to be checked.
     * @return copy of the closest site.
     * @throws IllegalArgumentException if the point is null or is located at infinity.
     */
    public Point2D findNearestSite(final Point2D point) {
        return new InhomogeneousPoint2D(sites.get(findNearestSiteIndex(point)));
    }

    /**
     * Clips the cell of a site with a box.
     *
     * @param siteIndex index of the site. Duplicated sites have the cell of their first occurrence.
     * @param box       box to clip the cell with.
     * @return polygon of the part of the cell inside the box, or null when the cell does not intersect the box (or
     * the intersection has zero area).
     * @throws IllegalArgumentException  if the box is null.
     * @throws IndexOutOfBoundsException if the index is not valid.
     */
    public Polygon2D getClippedCell(final int siteIndex, final Box2D box) {
        return cells.get(siteIndex).clip(box);
    }

    /**
     * Clips all the cells with a box.
     *
     * @param box box to clip the cells with.
     * @return list containing, for each site, the polygon of the part of its cell inside the box, or null when
     * the cell does not intersect the box (or the intersection has zero area). Duplicated sites share the
     * polygon instance of their first occurrence.
     * @throws IllegalArgumentException if the box is null.
     */
    public List<Polygon2D> getClippedCells(final Box2D box) {
        if (box == null) {
            throw new IllegalArgumentException("box must not be null");
        }
        final var n = sites.size();
        final var result = new ArrayList<Polygon2D>(n);
        for (var i = 0; i < n; i++) {
            if (firstOccurrence[i] == i) {
                result.add(cells.get(i).clip(box));
            } else {
                result.add(result.get(firstOccurrence[i]));
            }
        }
        return result;
    }

    /**
     * Builds the diagram of colinear sites. Consecutive sites are separated by the line that is the perpendicular
     * bisector of both of them.
     *
     * @param x        X coordinates of the sites.
     * @param y        Y coordinates of the sites.
     * @param distinct indices of the distinct sites.
     * @param sites    copies of the sites.
     * @return vertices (none), edges and cells (indexed by site, null for duplicates).
     */
    private static Parts buildColinear(final double[] x, final double[] y, final List<Integer> distinct,
                                       final List<Point2D> sites) {
        final var pivot = distinct.getFirst();
        var far = pivot;
        var maxDistance = 0.0;
        for (final var index : distinct) {
            final var distance = Math.hypot(x[index] - x[pivot], y[index] - y[pivot]);
            if (distance > maxDistance) {
                maxDistance = distance;
                far = index;
            }
        }
        final var dx = (x[far] - x[pivot]) / maxDistance;
        final var dy = (y[far] - y[pivot]) / maxDistance;
        final var order = new ArrayList<>(distinct);
        order.sort(Comparator.comparingDouble((Integer i) -> (x[i] - x[pivot]) * dx + (y[i] - y[pivot]) * dy)
                .thenComparingInt(i -> i));

        final var m = order.size();
        final var edges = new ArrayList<VoronoiEdge2D>(m - 1);
        for (var j = 0; j < m - 1; j++) {
            final var a = order.get(j);
            final var b = order.get(j + 1);
            final var wx = x[a] - x[b];
            final var wy = y[a] - y[b];
            final var norm = Math.hypot(wx, wy);
            edges.add(new VoronoiEdge2D(VoronoiEdge2D.NO_VERTEX, VoronoiEdge2D.NO_VERTEX, a, b,
                    0.5 * (x[a] + x[b]), 0.5 * (y[a] + y[b]), wy / norm, -wx / norm, 0.0, 0.0,
                    Double.POSITIVE_INFINITY));
        }

        final var cells = new ArrayList<VoronoiCell2D>(Collections.nCopies(sites.size(), null));
        for (var j = 0; j < m; j++) {
            final var site = order.get(j);
            final var edgeIndices = new ArrayList<Integer>(2);
            final var neighbors = new ArrayList<Integer>(2);
            final var neighborSites = new ArrayList<Point2D>(2);
            if (j > 0) {
                edgeIndices.add(j - 1);
                neighbors.add(order.get(j - 1));
                neighborSites.add(sites.get(order.get(j - 1)));
            }
            if (j < m - 1) {
                edgeIndices.add(j);
                neighbors.add(order.get(j + 1));
                neighborSites.add(sites.get(order.get(j + 1)));
            }
            cells.set(site, new VoronoiCell2D(site, sites.get(site), false, List.of(), List.of(), edgeIndices,
                    neighbors, neighborSites, null, null));
        }
        return new Parts(List.of(), edges, cells);
    }

    /**
     * Builds the diagram of non-colinear sites from their Delaunay triangulation.
     *
     * @param x               X coordinates of the sites.
     * @param y               Y coordinates of the sites.
     * @param firstOccurrence index of the first occurrence of each site.
     * @param triangles       counter-clockwise Delaunay triangles.
     * @param sites           copies of the sites.
     * @return vertices, edges and cells (indexed by site, null for duplicates).
     * @throws VoronoiException if the triangulation is not consistent.
     */
    private static Parts buildGeneral(final double[] x, final double[] y, final int[] firstOccurrence,
                                      final List<int[]> triangles, final List<Point2D> sites)
            throws VoronoiException {
        final var n = x.length;
        final var numTriangles = triangles.size();

        // Voronoi vertices
        final var vertexOfTriangle = new int[numTriangles];
        final var vertices = new ArrayList<Point2D>(numTriangles);
        mergeCircumcentres(x, y, triangles, vertexOfTriangle, vertices);

        // directed edges of the final list of triangles and a triangle of each site
        final var owner = new HashMap<Long, Integer>(numTriangles * TRIANGLE_VERTICES);
        final var anyTriangle = new int[n];
        Arrays.fill(anyTriangle, -1);
        for (var t = 0; t < numTriangles; t++) {
            final var triangle = triangles.get(t);
            for (var k = 0; k < TRIANGLE_VERTICES; k++) {
                owner.put(DelaunayTriangulator2D.key(triangle[k], triangle[(k + 1) % TRIANGLE_VERTICES]), t);
                if (anyTriangle[triangle[k]] < 0) {
                    anyTriangle[triangle[k]] = t;
                }
            }
        }

        final var edges = new ArrayList<VoronoiEdge2D>();
        final var edgeLookup = new HashMap<Long, Integer>();
        final var cells = new ArrayList<VoronoiCell2D>(Collections.nCopies(n, null));
        for (var s = 0; s < n; s++) {
            if (firstOccurrence[s] != s) {
                continue;
            }
            if (anyTriangle[s] < 0) {
                throw new VoronoiException("site is not part of the triangulation");
            }
            final var chain = circumnavigate(s, anyTriangle[s], owner, triangles);
            cells.set(s, buildCell(s, chain, triangles, vertexOfTriangle, vertices, sites, edges, edgeLookup));
        }
        return new Parts(vertices, edges, cells);
    }

    /**
     * Computes the circumcentre of each triangle and merges the ones that are closer than a tolerance relative to the
     * size of the bounding box of the sites.
     *
     * @param x                X coordinates of the sites.
     * @param y                Y coordinates of the sites.
     * @param triangles        triangles.
     * @param vertexOfTriangle array where the index of the Voronoi vertex of each triangle is stored.
     * @param vertices         list where distinct Voronoi vertices are stored.
     * @throws VoronoiException if any circumcentre is not finite.
     */
    private static void mergeCircumcentres(final double[] x, final double[] y, final List<int[]> triangles,
                                           final int[] vertexOfTriangle, final List<Point2D> vertices)
            throws VoronoiException {
        var minX = Double.POSITIVE_INFINITY;
        var maxX = Double.NEGATIVE_INFINITY;
        var minY = Double.POSITIVE_INFINITY;
        var maxY = Double.NEGATIVE_INFINITY;
        for (var i = 0; i < x.length; i++) {
            minX = Math.min(minX, x[i]);
            maxX = Math.max(maxX, x[i]);
            minY = Math.min(minY, y[i]);
            maxY = Math.max(maxY, y[i]);
        }
        final var tolerance = MERGE_TOLERANCE * Math.max(maxX - minX, maxY - minY);

        final var grid = new HashMap<GridKey, List<Integer>>();
        for (var t = 0; t < triangles.size(); t++) {
            final var triangle = triangles.get(t);
            final var a = triangle[0];
            final var bx = x[triangle[1]] - x[a];
            final var by = y[triangle[1]] - y[a];
            final var cx = x[triangle[2]] - x[a];
            final var cy = y[triangle[2]] - y[a];
            final var d = 2.0 * (bx * cy - by * cx);
            final var b2 = bx * bx + by * by;
            final var c2 = cx * cx + cy * cy;
            final var px = x[a] + (cy * b2 - by * c2) / d;
            final var py = y[a] + (bx * c2 - cx * b2) / d;
            if (!Double.isFinite(px) || !Double.isFinite(py)) {
                throw new VoronoiException("circumcentre of a triangle is not finite");
            }

            final var gx = (long) Math.floor(px / tolerance);
            final var gy = (long) Math.floor(py / tolerance);
            var found = -1;
            for (var i = -1; i <= 1 && found < 0; i++) {
                for (var j = -1; j <= 1 && found < 0; j++) {
                    final var candidates = grid.get(new GridKey(gx + i, gy + j));
                    if (candidates == null) {
                        continue;
                    }
                    for (final var candidate : candidates) {
                        final var point = vertices.get(candidate);
                        if (Math.hypot(point.getInhomX() - px, point.getInhomY() - py) <= tolerance) {
                            found = candidate;
                            break;
                        }
                    }
                }
            }
            if (found < 0) {
                found = vertices.size();
                vertices.add(new InhomogeneousPoint2D(px, py));
                grid.computeIfAbsent(new GridKey(gx, gy), key -> new ArrayList<>()).add(found);
            }
            vertexOfTriangle[t] = found;
        }
    }

    /**
     * Finds the triangles around a site, in counter-clockwise order, using the map of directed edges.
     *
     * @param site      site.
     * @param start     any triangle containing the site.
     * @param owner     map from directed edges to the triangle that owns them.
     * @param triangles triangles.
     * @return triangles around the site and whether they form a closed loop.
     * @throws VoronoiException if the triangulation is not a consistent manifold around the site.
     */
    private static Chain circumnavigate(final int site, final int start, final Map<Long, Integer> owner,
                                        final List<int[]> triangles) throws VoronoiException {
        final var limit = triangles.size();
        // rewind to the first triangle (hull sites) or until completing a loop (interior sites)
        var current = start;
        for (var steps = 0; steps <= limit; steps++) {
            final var previous = owner.get(DelaunayTriangulator2D.key(neighbor(triangles.get(current), site, 1), site));
            if (previous == null || previous == start) {
                break;
            }
            current = previous;
            if (steps == limit) {
                throw new VoronoiException(INCONSISTENT);
            }
        }

        final var chain = new ArrayList<Integer>();
        final var first = current;
        var closed = false;
        for (var steps = 0; steps <= limit; steps++) {
            chain.add(current);
            final var next = owner.get(DelaunayTriangulator2D.key(site, neighbor(triangles.get(current), site, 2)));
            if (next == null) {
                break;
            }
            if (next == first) {
                closed = true;
                break;
            }
            current = next;
            if (steps == limit) {
                throw new VoronoiException(INCONSISTENT);
            }
        }
        return new Chain(chain, closed);
    }

    /**
     * Gets a vertex of a triangle relative to the position of a given vertex.
     *
     * @param triangle triangle.
     * @param site     vertex of the triangle used as reference.
     * @param offset   position to move forward (counter-clockwise) from the reference vertex.
     * @return vertex index.
     */
    private static int neighbor(final int[] triangle, final int site, final int offset) {
        var position = 0;
        while (triangle[position] != site) {
            position++;
        }
        return triangle[(position + offset) % TRIANGLE_VERTICES];
    }

    /**
     * Builds the cell of a site, creating the edges that have not been created yet.
     *
     * @param site             site index.
     * @param chain            triangles around the site.
     * @param triangles        triangles.
     * @param vertexOfTriangle Voronoi vertex of each triangle.
     * @param vertices         Voronoi vertices.
     * @param sites            copies of the sites.
     * @param edges            list of edges, where new edges are appended.
     * @param edgeLookup       map from pairs of sites to the index of their edge.
     * @return cell of the site.
     */
    private static VoronoiCell2D buildCell(final int site, final Chain chain, final List<int[]> triangles,
                                           final int[] vertexOfTriangle, final List<Point2D> vertices,
                                           final List<Point2D> sites, final List<VoronoiEdge2D> edges,
                                           final Map<Long, Integer> edgeLookup) {
        final var around = chain.triangles();
        final var k = around.size();
        final var cellVertices = new ArrayList<Integer>(k);
        for (final var t : around) {
            final var vertex = vertexOfTriangle[t];
            if (cellVertices.isEmpty() || cellVertices.getLast() != vertex) {
                cellVertices.add(vertex);
            }
        }
        while (chain.closed() && cellVertices.size() > 1 && cellVertices.getLast().equals(cellVertices.getFirst())) {
            cellVertices.removeLast();
        }

        final var links = new ArrayList<Link>(k + 1);
        if (chain.closed()) {
            for (var j = 0; j < k; j++) {
                links.add(new Link(neighbor(triangles.get(around.get(j)), site, 1),
                        vertexOfTriangle[around.get((j + k - 1) % k)], vertexOfTriangle[around.get(j)]));
            }
        } else {
            links.add(new Link(neighbor(triangles.get(around.getFirst()), site, 1), VoronoiEdge2D.NO_VERTEX,
                    vertexOfTriangle[around.getFirst()]));
            for (var j = 1; j < k; j++) {
                links.add(new Link(neighbor(triangles.get(around.get(j)), site, 1),
                        vertexOfTriangle[around.get(j - 1)], vertexOfTriangle[around.get(j)]));
            }
            links.add(new Link(neighbor(triangles.get(around.getLast()), site, 2),
                    vertexOfTriangle[around.getLast()], VoronoiEdge2D.NO_VERTEX));
        }

        final var edgeIndices = new ArrayList<Integer>(links.size());
        final var neighbors = new ArrayList<Integer>(links.size());
        final var neighborSites = new ArrayList<Point2D>(links.size());
        for (final var link : links) {
            if (link.start() == link.end()) {
                // zero length edge due to merged vertices: sites only touch at a vertex
                continue;
            }
            final var key = DelaunayTriangulator2D.key(Math.min(site, link.neighbor()),
                    Math.max(site, link.neighbor()));
            var edgeIndex = edgeLookup.get(key);
            if (edgeIndex == null) {
                edgeIndex = edges.size();
                edges.add(createEdge(site, link, vertices, sites));
                edgeLookup.put(key, edgeIndex);
            }
            edgeIndices.add(edgeIndex);
            neighbors.add(link.neighbor());
            neighborSites.add(sites.get(link.neighbor()));
        }

        final var cellVertexPoints = new ArrayList<Point2D>(cellVertices.size());
        for (final var vertex : cellVertices) {
            cellVertexPoints.add(vertices.get(vertex));
        }
        double[] startRay = null;
        double[] endRay = null;
        if (!chain.closed()) {
            startRay = outwardNormal(sites.get(site), sites.get(links.getFirst().neighbor()));
            endRay = outwardNormal(sites.get(links.getLast().neighbor()), sites.get(site));
        }
        return new VoronoiCell2D(site, sites.get(site), chain.closed(), cellVertices, cellVertexPoints, edgeIndices,
                neighbors, neighborSites, startRay, endRay);
    }

    /**
     * Computes the outward unit normal of a counter-clockwise convex hull edge, which is the direction of the
     * Voronoi ray dual to that edge.
     *
     * @param from start of the hull edge.
     * @param to   end of the hull edge.
     * @return unit normal pointing to the right of the edge (outside the hull).
     */
    private static double[] outwardNormal(final Point2D from, final Point2D to) {
        final var dx = to.getInhomX() - from.getInhomX();
        final var dy = to.getInhomY() - from.getInhomY();
        final var norm = Math.hypot(dx, dy);
        return new double[]{dy / norm, -dx / norm};
    }

    /**
     * Creates the edge between a site and a neighbour, oriented counter-clockwise around the site (which is the
     * left site of the edge).
     *
     * @param site     site at the left of the edge.
     * @param link     description of the boundary of the cell.
     * @param vertices Voronoi vertices.
     * @param sites    copies of the sites.
     * @return created edge.
     */
    private static VoronoiEdge2D createEdge(final int site, final Link link, final List<Point2D> vertices,
                                            final List<Point2D> sites) {
        final var s = sites.get(site);
        final var u = sites.get(link.neighbor());
        if (link.start() != VoronoiEdge2D.NO_VERTEX && link.end() != VoronoiEdge2D.NO_VERTEX) {
            final var a = vertices.get(link.start());
            final var b = vertices.get(link.end());
            final var dx = b.getInhomX() - a.getInhomX();
            final var dy = b.getInhomY() - a.getInhomY();
            final var length = Math.hypot(dx, dy);
            return new VoronoiEdge2D(link.start(), link.end(), site, link.neighbor(), a.getInhomX(), a.getInhomY(),
                    dx / length, dy / length, b.getInhomX(), b.getInhomY(), length);
        }
        if (link.start() == VoronoiEdge2D.NO_VERTEX) {
            // ray coming from infinity: opposite to the outward normal of hull edge site -> neighbour
            final var dx = u.getInhomX() - s.getInhomX();
            final var dy = u.getInhomY() - s.getInhomY();
            final var norm = Math.hypot(dx, dy);
            final var end = vertices.get(link.end());
            return new VoronoiEdge2D(VoronoiEdge2D.NO_VERTEX, link.end(), site, link.neighbor(), end.getInhomX(),
                    end.getInhomY(), -dy / norm, dx / norm, 0.0, 0.0, Double.POSITIVE_INFINITY);
        }
        // ray leaving to infinity: outward normal of hull edge neighbour -> site
        final var dx = s.getInhomX() - u.getInhomX();
        final var dy = s.getInhomY() - u.getInhomY();
        final var norm = Math.hypot(dx, dy);
        final var start = vertices.get(link.start());
        return new VoronoiEdge2D(link.start(), VoronoiEdge2D.NO_VERTEX, site, link.neighbor(), start.getInhomX(),
                start.getInhomY(), dy / norm, -dx / norm, 0.0, 0.0, Double.POSITIVE_INFINITY);
    }

    /**
     * Checks whether all distinct sites are colinear, using the same relative tolerance as the triangulator.
     *
     * @param x        X coordinates of the sites.
     * @param y        Y coordinates of the sites.
     * @param distinct indices of the distinct sites.
     * @return true if sites are colinear.
     */
    private static boolean areColinear(final double[] x, final double[] y, final List<Integer> distinct) {
        final var origin = distinct.getFirst();
        var far = origin;
        var maxDistance = 0.0;
        for (final var i : distinct) {
            final var distance = Math.hypot(x[i] - x[origin], y[i] - y[origin]);
            if (distance > maxDistance) {
                maxDistance = distance;
                far = i;
            }
        }
        final var dx = x[far] - x[origin];
        final var dy = y[far] - y[origin];
        var maxCross = 0.0;
        for (final var i : distinct) {
            maxCross = Math.max(maxCross, Math.abs(dx * (y[i] - y[origin]) - dy * (x[i] - x[origin])));
        }
        return maxCross <= DelaunayTriangulator2D.RELATIVE_TOLERANCE * maxDistance * maxDistance;
    }

    /**
     * Copies a list of points.
     *
     * @param points points to be copied.
     * @return list containing copies of the points.
     */
    private static List<Point2D> copyPoints(final List<Point2D> points) {
        final var result = new ArrayList<Point2D>(points.size());
        for (final var point : points) {
            result.add(new InhomogeneousPoint2D(point));
        }
        return result;
    }

    /**
     * Exact coordinates of a site, used to detect duplicates.
     *
     * @param x X coordinate.
     * @param y Y coordinate.
     */
    private record Coordinates(double x, double y) {
    }

    /**
     * Cell of the grid used to find coincident Voronoi vertices.
     *
     * @param i position along the X axis.
     * @param j position along the Y axis.
     */
    private record GridKey(long i, long j) {
    }

    /**
     * Triangles around a site.
     *
     * @param triangles indices of the triangles, in counter-clockwise order.
     * @param closed    true if the triangles form a closed loop (the site is not on the convex hull boundary).
     */
    private record Chain(List<Integer> triangles, boolean closed) {
    }

    /**
     * Piece of the boundary of a cell, dual to the edge between the site of the cell and a neighbour.
     *
     * @param neighbor neighbour site.
     * @param start    index of the Voronoi vertex where the piece starts (or none if it comes from infinity).
     * @param end      index of the Voronoi vertex where the piece ends (or none if it goes to infinity).
     */
    private record Link(int neighbor, int start, int end) {
    }

    /**
     * Result of building a diagram.
     *
     * @param vertices Voronoi vertices.
     * @param edges    Voronoi edges.
     * @param cells    cells indexed by site, null for duplicates.
     */
    private record Parts(List<Point2D> vertices, List<VoronoiEdge2D> edges, List<VoronoiCell2D> cells) {
    }
}
