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
import java.util.List;

/**
 * Cell of a 2D Voronoi diagram (see {@link VoronoiDiagram2D}).
 * <p>
 * The cell of a site is the (convex) region of the plane made of the points that are closer to that site than to
 * any other site. A cell is either bounded (a convex polygon, for sites in the interior of the convex hull of all
 * sites) or unbounded (for the sites lying on the boundary of the convex hull, and for all the sites when they are
 * colinear).
 * </p>
 * <p>
 * The boundary of the cell is described counter-clockwise:
 * </p>
 * <ul>
 *     <li>A bounded cell with {@code k} vertices has {@code k} edges, being the {@code i}-th edge the one going
 *     from vertex {@code i} to vertex {@code (i + 1) % k}.</li>
 *     <li>An unbounded cell with {@code k} vertices has {@code k + 1} edges: first a ray coming from infinity to
 *     the first vertex, then the segments between consecutive vertices and finally a ray leaving from the last
 *     vertex to infinity. If all sites are colinear there are no vertices: the cell of the extreme sites has a
 *     single edge (a line) and the cell of any other site is a strip delimited by two parallel lines.</li>
 * </ul>
 * <p>
 * The {@code i}-th neighbour is the site on the other side of the {@code i}-th edge. Neighbours that only touch the
 * cell at a single vertex (such as the diagonal sites of a square grid) are not neighbours, because the edge
 * between both sites has zero length and is dropped.
 * </p>
 * <p>
 * Instances of this class are immutable and are created by {@link VoronoiDiagram2D}.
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
public final class VoronoiCell2D {

    /**
     * Default threshold, expressed as a distance, used by {@link #isInside(Point2D)} to accept points lying on the
     * boundary of the cell despite rounding errors.
     */
    public static final double DEFAULT_THRESHOLD = 1e-9;

    /**
     * Relative tolerance (to the size of the clipping box) below which clipped vertices are considered coincident
     * and clipped polygons are considered degenerate.
     */
    private static final double CLIP_TOLERANCE = 1e-12;

    /**
     * Index of the site of this cell.
     */
    private final int siteIndex;

    /**
     * Site of this cell.
     */
    private final Point2D site;

    /**
     * Indicates whether this cell is bounded.
     */
    private final boolean bounded;

    /**
     * Indices of the Voronoi vertices of the boundary of this cell.
     */
    private final List<Integer> vertexIndices;

    /**
     * Voronoi vertices of the boundary of this cell.
     */
    private final List<Point2D> vertices;

    /**
     * Indices of the edges of the boundary of this cell.
     */
    private final List<Integer> edgeIndices;

    /**
     * Indices of the neighbour sites, one for each edge.
     */
    private final List<Integer> neighbors;

    /**
     * Neighbour sites, one for each edge.
     */
    private final List<Point2D> neighborSites;

    /**
     * Unit direction of the ray leaving the first vertex to infinity, or null if there is no such ray.
     */
    private final double[] startRayDirection;

    /**
     * Unit direction of the ray leaving the last vertex to infinity, or null if there is no such ray.
     */
    private final double[] endRayDirection;

    /**
     * Constructor.
     *
     * @param siteIndex     index of the site of this cell.
     * @param site          site of this cell.
     * @param bounded       true if the cell is bounded.
     * @param vertexIndices indices of the Voronoi vertices.
     * @param vertices      Voronoi vertices.
     * @param edgeIndices   indices of the edges of the boundary.
     * @param neighbors     indices of the neighbour sites (one for each edge).
     * @param neighborSites neighbour sites (one for each edge).
     * @param startRayDirection unit direction of the ray leaving the first vertex to infinity, or null.
     * @param endRayDirection   unit direction of the ray leaving the last vertex to infinity, or null.
     */
    VoronoiCell2D(final int siteIndex, final Point2D site, final boolean bounded,
                  final List<Integer> vertexIndices, final List<Point2D> vertices,
                  final List<Integer> edgeIndices, final List<Integer> neighbors,
                  final List<Point2D> neighborSites, final double[] startRayDirection,
                  final double[] endRayDirection) {
        this.siteIndex = siteIndex;
        this.site = new InhomogeneousPoint2D(site);
        this.bounded = bounded;
        this.vertexIndices = List.copyOf(vertexIndices);
        this.vertices = copyPoints(vertices);
        this.edgeIndices = List.copyOf(edgeIndices);
        this.neighbors = List.copyOf(neighbors);
        this.neighborSites = copyPoints(neighborSites);
        this.startRayDirection = startRayDirection != null ? startRayDirection.clone() : null;
        this.endRayDirection = endRayDirection != null ? endRayDirection.clone() : null;
    }

    /**
     * Gets the index of the site of this cell. When duplicated sites were provided, this is the index of the first
     * occurrence.
     *
     * @return index of the site.
     */
    public int getSiteIndex() {
        return siteIndex;
    }

    /**
     * Gets the site of this cell.
     *
     * @return a copy of the site.
     */
    public Point2D getSite() {
        return new InhomogeneousPoint2D(site);
    }

    /**
     * Indicates whether this cell is bounded.
     *
     * @return true if the cell is a bounded convex polygon, false if it extends to infinity.
     */
    public boolean isBounded() {
        return bounded;
    }

    /**
     * Gets the indices of the Voronoi vertices of this cell, in counter-clockwise order.
     *
     * @return indices in {@link VoronoiDiagram2D#getVertices()}. It is empty when all sites are colinear.
     */
    public List<Integer> getVertexIndices() {
        return vertexIndices;
    }

    /**
     * Gets the Voronoi vertices of this cell, in counter-clockwise order.
     *
     * @return copies of the vertices. It is empty when all sites are colinear.
     */
    public List<Point2D> getVertices() {
        return copyPoints(vertices);
    }

    /**
     * Gets the indices of the edges of the boundary of this cell, in counter-clockwise order.
     *
     * @return indices in {@link VoronoiDiagram2D#getEdges()}.
     */
    public List<Integer> getEdgeIndices() {
        return edgeIndices;
    }

    /**
     * Gets the indices of the neighbour sites. The {@code i}-th neighbour is the one on the other side of the
     * {@code i}-th edge (see {@link #getEdgeIndices()}).
     *
     * @return indices of the neighbour sites.
     */
    public List<Integer> getNeighbors() {
        return neighbors;
    }

    /**
     * Gets the direction of the boundary ray that goes from infinity to the first vertex of this unbounded cell.
     * The returned direction points from the first vertex towards infinity, along the outward normal of the convex
     * hull edge joining the site and its first neighbour.
     *
     * @return copy of the unit direction, or null if the cell is bounded or the sites are colinear (in which case
     * the cell has no vertices and its boundary is made of lines).
     */
    public double[] getStartRayDirection() {
        return startRayDirection != null ? startRayDirection.clone() : null;
    }

    /**
     * Gets the direction of the boundary ray that leaves the last vertex of this unbounded cell to infinity, along
     * the outward normal of the convex hull edge joining its last neighbour and the site.
     *
     * @return copy of the unit direction, or null if the cell is bounded or the sites are colinear (in which case
     * the cell has no vertices and its boundary is made of lines).
     */
    public double[] getEndRayDirection() {
        return endRayDirection != null ? endRayDirection.clone() : null;
    }

    /**
     * Gets the area of this cell.
     *
     * @return area of the cell, or {@link Double#POSITIVE_INFINITY} if the cell is unbounded.
     */
    public double getArea() {
        if (!bounded) {
            return Double.POSITIVE_INFINITY;
        }
        return area(vertices);
    }

    /**
     * Checks whether a point belongs to this cell, using {@link #DEFAULT_THRESHOLD}.
     *
     * @param point point to be checked.
     * @return true if the point is inside the cell or on its boundary, false otherwise.
     */
    public boolean isInside(final Point2D point) {
        return isInside(point, DEFAULT_THRESHOLD);
    }

    /**
     * Checks whether a point belongs to this cell. A cell is the intersection of the half-planes made of the points
     * that are closer to the site of the cell than to each neighbour, so the point is inside if it is not farther
     * from the bisector of any neighbour than the provided threshold.
     *
     * @param point     point to be checked.
     * @param threshold distance tolerance. A point is accepted when it is at most this distance away from the
     *                  half-plane of each neighbour. It must be positive or zero.
     * @return true if the point is inside the cell (or on its boundary within the threshold), false otherwise.
     * @throws IllegalArgumentException if the threshold is negative or the point is at infinity.
     */
    public boolean isInside(final Point2D point, final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException("threshold must be positive or zero");
        }
        if (point.isAtInfinity()) {
            throw new IllegalArgumentException("point must not be at infinity");
        }
        final var qx = point.getInhomX() - site.getInhomX();
        final var qy = point.getInhomY() - site.getInhomY();
        for (final var neighbor : neighborSites) {
            final var mx = neighbor.getInhomX() - site.getInhomX();
            final var my = neighbor.getInhomY() - site.getInhomY();
            final var norm = Math.hypot(mx, my);
            // signed distance to the bisector, positive at the side of the site
            final var distance = (mx * mx + my * my - 2.0 * (qx * mx + qy * my)) / (2.0 * norm);
            if (distance < -threshold) {
                return false;
            }
        }
        return true;
    }

    /**
     * Converts this cell into a polygon.
     *
     * @return polygon whose vertices are the Voronoi vertices of this cell, in counter-clockwise order.
     * @throws VoronoiException if the cell is unbounded (use {@link #clip(Box2D)} instead).
     */
    public Polygon2D toPolygon() throws VoronoiException {
        if (!bounded) {
            throw new VoronoiException("unbounded cells cannot be converted to a polygon");
        }
        try {
            return new Polygon2D(copyPoints(vertices));
        } catch (final NotEnoughVerticesException e) {
            throw new VoronoiException("cell has not enough vertices", e);
        }
    }

    /**
     * Intersects this cell with a box, which makes it possible to obtain a finite polygon for unbounded cells.
     * The box is clipped by the half-plane of each neighbour of the site.
     *
     * @param box box to clip this cell with.
     * @return counter-clockwise convex polygon containing the part of the cell inside the box, or null if the
     * intersection is empty or degenerate (zero area).
     * @throws IllegalArgumentException if the box is null.
     */
    public Polygon2D clip(final Box2D box) {
        if (box == null) {
            throw new IllegalArgumentException("box must not be null");
        }
        final var loX = box.getLo().getInhomX();
        final var loY = box.getLo().getInhomY();
        final var hiX = box.getHi().getInhomX();
        final var hiY = box.getHi().getInhomY();
        final var scale = Math.max(hiX - loX, hiY - loY);
        if (Double.isNaN(scale) || scale <= 0.0) {
            return null;
        }

        List<double[]> polygon = new ArrayList<>();
        polygon.add(new double[]{loX, loY});
        polygon.add(new double[]{hiX, loY});
        polygon.add(new double[]{hiX, hiY});
        polygon.add(new double[]{loX, hiY});
        for (final var neighbor : neighborSites) {
            polygon = clipHalfPlane(polygon, neighbor);
            if (polygon.isEmpty()) {
                return null;
            }
        }

        final var points = removeCoincident(polygon, CLIP_TOLERANCE * scale);
        if (points.size() < Polygon2D.MIN_VERTICES) {
            return null;
        }
        try {
            return area(points) > CLIP_TOLERANCE * scale * scale ? new Polygon2D(points) : null;
        } catch (final NotEnoughVerticesException e) {
            return null;
        }
    }

    /**
     * Clips a convex polygon with the half-plane of the points closer to the site of this cell than to a neighbour
     * (Sutherland-Hodgman algorithm).
     *
     * @param polygon  vertices of the polygon, each one containing X and Y coordinates.
     * @param neighbor neighbour site.
     * @return clipped polygon vertices, which might be empty.
     */
    private List<double[]> clipHalfPlane(final List<double[]> polygon, final Point2D neighbor) {
        final var mx = neighbor.getInhomX() - site.getInhomX();
        final var my = neighbor.getInhomY() - site.getInhomY();
        final var sqrNorm = mx * mx + my * my;
        final var result = new ArrayList<double[]>();
        final var n = polygon.size();
        for (var i = 0; i < n; i++) {
            final var a = polygon.get(i);
            final var b = polygon.get((i + 1) % n);
            final var fa = sqrNorm - 2.0 * ((a[0] - site.getInhomX()) * mx + (a[1] - site.getInhomY()) * my);
            final var fb = sqrNorm - 2.0 * ((b[0] - site.getInhomX()) * mx + (b[1] - site.getInhomY()) * my);
            if (fa >= 0.0) {
                result.add(a);
            }
            if ((fa >= 0.0) != (fb >= 0.0)) {
                final var t = fa / (fa - fb);
                result.add(new double[]{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
            }
        }
        return result;
    }

    /**
     * Converts polygon vertices into points removing consecutive vertices that are closer than a tolerance.
     *
     * @param polygon   polygon vertices, each one containing X and Y coordinates.
     * @param tolerance distance below which vertices are considered coincident.
     * @return points of the polygon.
     */
    private static List<Point2D> removeCoincident(final List<double[]> polygon, final double tolerance) {
        final var result = new ArrayList<double[]>();
        for (final var vertex : polygon) {
            if (result.isEmpty() || distance(result.getLast(), vertex) > tolerance) {
                result.add(vertex);
            }
        }
        while (result.size() > 1 && distance(result.getLast(), result.getFirst()) <= tolerance) {
            result.removeLast();
        }
        final var points = new ArrayList<Point2D>(result.size());
        for (final var vertex : result) {
            points.add(new InhomogeneousPoint2D(vertex[0], vertex[1]));
        }
        return points;
    }

    /**
     * Computes the area of a counter-clockwise polygon with the shoelace formula.
     *
     * @param polygon polygon vertices.
     * @return area (negative if vertices are clockwise).
     */
    private static double area(final List<Point2D> polygon) {
        var sum = 0.0;
        final var n = polygon.size();
        for (var i = 0; i < n; i++) {
            final var p = polygon.get(i);
            final var q = polygon.get((i + 1) % n);
            sum += p.getInhomX() * q.getInhomY() - q.getInhomX() * p.getInhomY();
        }
        return 0.5 * sum;
    }

    /**
     * Euclidean distance between two vertices.
     *
     * @param a first vertex containing X and Y coordinates.
     * @param b second vertex containing X and Y coordinates.
     * @return distance.
     */
    private static double distance(final double[] a, final double[] b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1]);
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
}
