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
import java.util.Comparator;
import java.util.List;

/**
 * Cell of a 3D Voronoi diagram (see {@link VoronoiDiagram3D}).
 * <p>
 * The cell of a site is the convex region of the space made of the points that are closer to that site than to any
 * other site. It is the intersection of the half-spaces delimited by the bisector planes of the site and each one of
 * its neighbours. A cell is either bounded (a convex polyhedron, for sites that are not on the boundary of the
 * convex hull of all sites) or unbounded (for the sites on the boundary of the convex hull, and for all the sites
 * when they are coplanar, in which case cells are infinite prisms).
 * </p>
 * <p>
 * The boundary of a cell is made of {@link VoronoiFace3D faces}, one for each neighbour: the {@code i}-th neighbour
 * is the site on the other side of the {@code i}-th face. Neighbours whose shared face has zero area (such as the
 * diagonal sites of a cubic grid, which only touch the cell along an edge or at a vertex) are not neighbours. Faces
 * are shared with the cell of the neighbour and are not stored in any particular order. Their stored orientation
 * points outwards of the cell of their left site and inwards of the cell of their right site.
 * </p>
 * <p>
 * Instances of this class are immutable and are created by {@link VoronoiDiagram3D}.
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-de-berg">bib-de-berg</a>.
 * </p>
 */
public final class VoronoiCell3D {

    /**
     * Default threshold, expressed as a distance, used by {@link #isInside(Point3D)} to accept points lying on the
     * boundary of the cell despite rounding errors.
     */
    public static final double DEFAULT_THRESHOLD = 1e-9;

    /**
     * Relative tolerance (to the size of the clipping box) below which clipped vertices are considered coincident
     * and clipped polyhedra and faces are considered degenerate.
     */
    private static final double CLIP_TOLERANCE = 1e-12;

    /**
     * Minimum number of faces of a polyhedron.
     */
    private static final int MIN_FACES = 4;

    /**
     * Number of faces of a box.
     */
    private static final int BOX_FACES = 6;

    /**
     * Index of the site of this cell.
     */
    private final int siteIndex;

    /**
     * Site of this cell.
     */
    private final Point3D site;

    /**
     * Indicates whether this cell is bounded.
     */
    private final boolean bounded;

    /**
     * Indices of the Voronoi vertices of this cell.
     */
    private final List<Integer> vertexIndices;

    /**
     * Voronoi vertices of this cell.
     */
    private final List<Point3D> vertices;

    /**
     * Indices of the faces of this cell.
     */
    private final List<Integer> faceIndices;

    /**
     * Faces of this cell.
     */
    private final List<VoronoiFace3D> faces;

    /**
     * Indices of the neighbour sites, one for each face.
     */
    private final List<Integer> neighbors;

    /**
     * Neighbour sites, one for each face.
     */
    private final List<Point3D> neighborSites;

    /**
     * Constructor.
     *
     * @param siteIndex     index of the site of this cell.
     * @param site          site of this cell.
     * @param bounded       true if the cell is bounded.
     * @param vertexIndices indices of the Voronoi vertices.
     * @param vertices      Voronoi vertices.
     * @param faceIndices   indices of the faces of the boundary.
     * @param faces         faces of the boundary.
     * @param neighbors     indices of the neighbour sites (one for each face).
     * @param neighborSites neighbour sites (one for each face).
     */
    VoronoiCell3D(final int siteIndex, final Point3D site, final boolean bounded,
                  final List<Integer> vertexIndices, final List<Point3D> vertices,
                  final List<Integer> faceIndices, final List<VoronoiFace3D> faces,
                  final List<Integer> neighbors, final List<Point3D> neighborSites) {
        this.siteIndex = siteIndex;
        this.site = new InhomogeneousPoint3D(site);
        this.bounded = bounded;
        this.vertexIndices = List.copyOf(vertexIndices);
        this.vertices = copyPoints(vertices);
        this.faceIndices = List.copyOf(faceIndices);
        this.faces = List.copyOf(faces);
        this.neighbors = List.copyOf(neighbors);
        this.neighborSites = copyPoints(neighborSites);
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
     * @return copy of the site.
     */
    public Point3D getSite() {
        return new InhomogeneousPoint3D(site);
    }

    /**
     * Indicates whether this cell is bounded.
     *
     * @return true if the cell is a convex polyhedron, false if it extends to infinity.
     */
    public boolean isBounded() {
        return bounded;
    }

    /**
     * Gets the indices of the Voronoi vertices of this cell.
     *
     * @return indices in {@link VoronoiDiagram3D#getVertices()}, in ascending order and without repetitions. For
     * the cells of the diagram of coplanar sites these are the vertices of the 2D diagram lifted to the plane of
     * the sites, which are the axes of the infinite prisms.
     */
    public List<Integer> getVertexIndices() {
        return vertexIndices;
    }

    /**
     * Gets the Voronoi vertices of this cell.
     *
     * @return copies of the vertices, in the order of {@link #getVertexIndices()}.
     */
    public List<Point3D> getVertices() {
        return copyPoints(vertices);
    }

    /**
     * Gets the indices of the faces of this cell.
     *
     * @return indices in {@link VoronoiDiagram3D#getFaces()}, one for each neighbour.
     */
    public List<Integer> getFaceIndices() {
        return faceIndices;
    }

    /**
     * Gets the faces of this cell.
     *
     * @return faces of the cell, in the order of {@link #getFaceIndices()}.
     */
    public List<VoronoiFace3D> getFaces() {
        return faces;
    }

    /**
     * Gets the indices of the neighbour sites.
     *
     * @return the i-th element is the site located on the other side of the i-th face.
     */
    public List<Integer> getNeighbors() {
        return neighbors;
    }

    /**
     * Gets the volume of this cell.
     *
     * @return volume of the cell, or {@link Double#POSITIVE_INFINITY} if the cell is unbounded (the volume of
     * unbounded cells is not available, use {@link #clip(Box3D)} to obtain a finite part of them).
     */
    public double getVolume() {
        if (!bounded) {
            return Double.POSITIVE_INFINITY;
        }
        var sum = 0.0;
        for (final var face : faces) {
            final var outward = face.getLeftSite() == siteIndex;
            final var polygon = face.getVertices();
            final var n = polygon.size();
            for (var i = 1; i < n - 1; i++) {
                final var a = relative(polygon.getFirst());
                final var b = relative(polygon.get(outward ? i : i + 1));
                final var c = relative(polygon.get(outward ? i + 1 : i));
                sum += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                        + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        return sum / 6.0;
    }

    /**
     * Gets the surface of this cell.
     *
     * @return sum of the areas of the faces of the cell, or {@link Double#POSITIVE_INFINITY} if the cell is
     * unbounded (the surface of unbounded cells is not available, use {@link #clip(Box3D)} instead).
     */
    public double getSurface() {
        if (!bounded) {
            return Double.POSITIVE_INFINITY;
        }
        var sum = 0.0;
        for (final var face : faces) {
            sum += face.getArea();
        }
        return sum;
    }

    /**
     * Checks whether a point belongs to this cell, using {@link #DEFAULT_THRESHOLD}.
     *
     * @param point point to be checked.
     * @return true if the point is inside the cell or on its boundary, false otherwise.
     * @throws IllegalArgumentException if the point is at infinity.
     */
    public boolean isInside(final Point3D point) {
        return isInside(point, DEFAULT_THRESHOLD);
    }

    /**
     * Checks whether a point belongs to this cell. A cell is the intersection of the half-spaces made of the points
     * that are closer to the site of the cell than to each neighbour, so the point is inside if it is not farther
     * from the bisector plane of any neighbour than the provided threshold.
     *
     * @param point     point to be checked.
     * @param threshold distance tolerance. A point is accepted when it is at most this distance away from the
     *                  half-space of each neighbour. It must be positive or zero.
     * @return true if the point is inside the cell (or on its boundary within the threshold), false otherwise.
     * @throws IllegalArgumentException if the threshold is negative or the point is at infinity.
     */
    public boolean isInside(final Point3D point, final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException("threshold must be positive or zero");
        }
        if (point.isAtInfinity()) {
            throw new IllegalArgumentException("point must not be at infinity");
        }
        final var qx = point.getInhomX() - site.getInhomX();
        final var qy = point.getInhomY() - site.getInhomY();
        final var qz = point.getInhomZ() - site.getInhomZ();
        for (final var neighbor : neighborSites) {
            final var mx = neighbor.getInhomX() - site.getInhomX();
            final var my = neighbor.getInhomY() - site.getInhomY();
            final var mz = neighbor.getInhomZ() - site.getInhomZ();
            final var sqrNorm = mx * mx + my * my + mz * mz;
            // signed distance to the bisector plane, positive at the side of the site
            final var distance = (sqrNorm - 2.0 * (qx * mx + qy * my + qz * mz)) / (2.0 * Math.sqrt(sqrNorm));
            if (distance < -threshold) {
                return false;
            }
        }
        return true;
    }

    /**
     * Intersects this cell with a box, which makes it possible to obtain a finite convex polyhedron for unbounded
     * cells. The polyhedron of the box is clipped by the half-space of each neighbour of the site.
     *
     * @param box box to clip this cell with.
     * @return faces of the convex polyhedron containing the part of the cell inside the box, each one a convex
     * polygon with its vertices counter-clockwise when seen from outside the polyhedron, or null if the
     * intersection is empty or degenerate (zero volume).
     * @throws IllegalArgumentException if the box is null.
     */
    public List<Polygon3D> clip(final Box3D box) {
        if (box == null) {
            throw new IllegalArgumentException("box must not be null");
        }
        final var lo = box.getLo();
        final var hi = box.getHi();
        final var scale = Math.max(hi.getInhomX() - lo.getInhomX(), Math.max(hi.getInhomY() - lo.getInhomY(),
                hi.getInhomZ() - lo.getInhomZ()));
        if (Double.isNaN(scale) || scale <= 0.0) {
            return null;
        }

        var polyhedron = boxFaces(lo, hi);
        for (final var neighbor : neighborSites) {
            polyhedron = clipHalfSpace(polyhedron, neighbor, CLIP_TOLERANCE * scale);
            if (polyhedron.isEmpty()) {
                return null;
            }
        }

        final var tolerance = CLIP_TOLERANCE * scale;
        final var result = new ArrayList<Polygon3D>();
        final var cleaned = new ArrayList<List<double[]>>();
        for (final var face : polyhedron) {
            final var points = removeCoincident(face, tolerance);
            if (points.size() >= Polygon3D.MIN_VERTICES && faceArea(points) > tolerance * scale) {
                cleaned.add(points);
            }
        }
        if (cleaned.size() < MIN_FACES || polyhedronVolume(cleaned) <= tolerance * scale * scale) {
            return null;
        }
        try {
            for (final var face : cleaned) {
                final var vertexList = new ArrayList<Point3D>(face.size());
                for (final var vertex : face) {
                    vertexList.add(new InhomogeneousPoint3D(vertex[0], vertex[1], vertex[2]));
                }
                result.add(new Polygon3D(vertexList));
            }
        } catch (final NotEnoughVerticesException e) {
            return null;
        }
        return result;
    }

    /**
     * Gets the coordinates of a point relative to the site of this cell.
     *
     * @param point point.
     * @return relative coordinates.
     */
    private double[] relative(final Point3D point) {
        return new double[]{point.getInhomX() - site.getInhomX(), point.getInhomY() - site.getInhomY(),
                point.getInhomZ() - site.getInhomZ()};
    }

    /**
     * Clips a convex polyhedron with the half-space of the points closer to the site of this cell than to a
     * neighbour. Each face is clipped with the Sutherland-Hodgman algorithm and the new face lying on the bisector
     * plane is built from the points where edges cross the plane.
     *
     * @param polyhedron faces of the polyhedron, each one containing the coordinates of its vertices.
     * @param neighbor   neighbour site.
     * @param tolerance  distance below which points are considered coincident.
     * @return faces of the clipped polyhedron, which might be empty.
     */
    private List<List<double[]>> clipHalfSpace(final List<List<double[]>> polyhedron, final Point3D neighbor,
                                               final double tolerance) {
        final var mx = neighbor.getInhomX() - site.getInhomX();
        final var my = neighbor.getInhomY() - site.getInhomY();
        final var mz = neighbor.getInhomZ() - site.getInhomZ();
        final var sqrNorm = mx * mx + my * my + mz * mz;
        final var result = new ArrayList<List<double[]>>();
        final var cut = new ArrayList<double[]>();
        for (final var face : polyhedron) {
            final var clipped = new ArrayList<double[]>();
            final var n = face.size();
            for (var i = 0; i < n; i++) {
                final var a = face.get(i);
                final var b = face.get((i + 1) % n);
                final var fa = sqrNorm - 2.0 * ((a[0] - site.getInhomX()) * mx + (a[1] - site.getInhomY()) * my
                        + (a[2] - site.getInhomZ()) * mz);
                final var fb = sqrNorm - 2.0 * ((b[0] - site.getInhomX()) * mx + (b[1] - site.getInhomY()) * my
                        + (b[2] - site.getInhomZ()) * mz);
                if (fa >= 0.0) {
                    clipped.add(a);
                }
                if ((fa >= 0.0) != (fb >= 0.0)) {
                    final var t = fa / (fa - fb);
                    final var crossing = new double[]{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
                            a[2] + t * (b[2] - a[2])};
                    clipped.add(crossing);
                    cut.add(crossing);
                }
            }
            if (clipped.size() >= Polygon3D.MIN_VERTICES) {
                result.add(clipped);
            }
        }

        final var cap = buildCap(cut, new double[]{mx, my, mz}, tolerance);
        if (cap.size() >= Polygon3D.MIN_VERTICES) {
            result.add(cap);
        }
        return result;
    }

    /**
     * Builds the face lying on a cutting plane from the points where the edges of a polyhedron cross it.
     *
     * @param cut       crossing points (with repetitions, since each one is shared by two faces).
     * @param normal    outward normal of the new face.
     * @param tolerance distance below which points are considered coincident.
     * @return vertices of the face in counter-clockwise order when seen from the side the normal points to. It
     * has less than 3 vertices if the polyhedron only touches the plane.
     */
    private static List<double[]> buildCap(final List<double[]> cut, final double[] normal,
                                           final double tolerance) {
        final var unique = new ArrayList<double[]>();
        for (final var point : cut) {
            if (unique.stream().noneMatch(other -> distance(other, point) <= tolerance)) {
                unique.add(point);
            }
        }
        if (unique.size() < Polygon3D.MIN_VERTICES) {
            return unique;
        }

        final var norm = Math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
        final var nx = normal[0] / norm;
        final var ny = normal[1] / norm;
        final var nz = normal[2] / norm;
        // first axis of the plane: cross product of the normal with the least aligned coordinate axis
        final double[] axis;
        if (Math.abs(nx) <= Math.abs(ny) && Math.abs(nx) <= Math.abs(nz)) {
            axis = new double[]{1.0, 0.0, 0.0};
        } else if (Math.abs(ny) <= Math.abs(nz)) {
            axis = new double[]{0.0, 1.0, 0.0};
        } else {
            axis = new double[]{0.0, 0.0, 1.0};
        }
        var e1x = ny * axis[2] - nz * axis[1];
        var e1y = nz * axis[0] - nx * axis[2];
        var e1z = nx * axis[1] - ny * axis[0];
        final var e1Norm = Math.sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
        e1x /= e1Norm;
        e1y /= e1Norm;
        e1z /= e1Norm;
        final var e2x = ny * e1z - nz * e1y;
        final var e2y = nz * e1x - nx * e1z;
        final var e2z = nx * e1y - ny * e1x;

        var cx = 0.0;
        var cy = 0.0;
        var cz = 0.0;
        for (final var point : unique) {
            cx += point[0];
            cy += point[1];
            cz += point[2];
        }
        cx /= unique.size();
        cy /= unique.size();
        cz /= unique.size();

        final var center = new double[]{cx, cy, cz};
        final var finalE1 = new double[]{e1x, e1y, e1z};
        final var finalE2 = new double[]{e2x, e2y, e2z};
        final var sorted = new ArrayList<>(unique);
        sorted.sort(Comparator.comparingDouble(point -> Math.atan2(dot(point, center, finalE2),
                dot(point, center, finalE1))));
        return sorted;
    }

    /**
     * Computes the dot product of the vector going from a center to a point with a direction.
     *
     * @param point     point.
     * @param center    center.
     * @param direction direction.
     * @return dot product.
     */
    private static double dot(final double[] point, final double[] center, final double[] direction) {
        return (point[0] - center[0]) * direction[0] + (point[1] - center[1]) * direction[1]
                + (point[2] - center[2]) * direction[2];
    }

    /**
     * Builds the faces of a box, with vertices counter-clockwise when seen from outside.
     *
     * @param lo lowest corner of the box.
     * @param hi highest corner of the box.
     * @return the six faces of the box.
     */
    private static List<List<double[]>> boxFaces(final Point3D lo, final Point3D hi) {
        final var x0 = lo.getInhomX();
        final var y0 = lo.getInhomY();
        final var z0 = lo.getInhomZ();
        final var x1 = hi.getInhomX();
        final var y1 = hi.getInhomY();
        final var z1 = hi.getInhomZ();
        final var result = new ArrayList<List<double[]>>(BOX_FACES);
        result.add(List.of(new double[]{x0, y0, z0}, new double[]{x0, y0, z1}, new double[]{x0, y1, z1},
                new double[]{x0, y1, z0}));
        result.add(List.of(new double[]{x1, y0, z0}, new double[]{x1, y1, z0}, new double[]{x1, y1, z1},
                new double[]{x1, y0, z1}));
        result.add(List.of(new double[]{x0, y0, z0}, new double[]{x1, y0, z0}, new double[]{x1, y0, z1},
                new double[]{x0, y0, z1}));
        result.add(List.of(new double[]{x0, y1, z0}, new double[]{x0, y1, z1}, new double[]{x1, y1, z1},
                new double[]{x1, y1, z0}));
        result.add(List.of(new double[]{x0, y0, z0}, new double[]{x0, y1, z0}, new double[]{x1, y1, z0},
                new double[]{x1, y0, z0}));
        result.add(List.of(new double[]{x0, y0, z1}, new double[]{x1, y0, z1}, new double[]{x1, y1, z1},
                new double[]{x0, y1, z1}));
        return result;
    }

    /**
     * Removes consecutive vertices that are closer than a tolerance.
     *
     * @param polygon   polygon vertices.
     * @param tolerance distance below which vertices are considered coincident.
     * @return vertices without coincident consecutive ones.
     */
    private static List<double[]> removeCoincident(final List<double[]> polygon, final double tolerance) {
        final var result = new ArrayList<double[]>();
        for (final var vertex : polygon) {
            if (result.isEmpty() || distance(result.getLast(), vertex) > tolerance) {
                result.add(vertex);
            }
        }
        while (result.size() > 1 && distance(result.getLast(), result.getFirst()) <= tolerance) {
            result.removeLast();
        }
        return result;
    }

    /**
     * Computes the area of a planar polygon.
     *
     * @param polygon polygon vertices.
     * @return area.
     */
    private static double faceArea(final List<double[]> polygon) {
        final var origin = polygon.getFirst();
        var sx = 0.0;
        var sy = 0.0;
        var sz = 0.0;
        for (var i = 1; i < polygon.size() - 1; i++) {
            final var p = polygon.get(i);
            final var q = polygon.get(i + 1);
            final var ax = p[0] - origin[0];
            final var ay = p[1] - origin[1];
            final var az = p[2] - origin[2];
            final var bx = q[0] - origin[0];
            final var by = q[1] - origin[1];
            final var bz = q[2] - origin[2];
            sx += ay * bz - az * by;
            sy += az * bx - ax * bz;
            sz += ax * by - ay * bx;
        }
        return 0.5 * Math.sqrt(sx * sx + sy * sy + sz * sz);
    }

    /**
     * Computes the volume of a convex polyhedron whose faces are counter-clockwise when seen from outside.
     *
     * @param polyhedron faces of the polyhedron.
     * @return volume.
     */
    private static double polyhedronVolume(final List<List<double[]>> polyhedron) {
        final var reference = polyhedron.getFirst().getFirst();
        var sum = 0.0;
        for (final var face : polyhedron) {
            for (var i = 1; i < face.size() - 1; i++) {
                final var a = subtract(face.getFirst(), reference);
                final var b = subtract(face.get(i), reference);
                final var c = subtract(face.get(i + 1), reference);
                sum += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                        + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
        }
        return sum / 6.0;
    }

    /**
     * Subtracts two vectors. Written inline instead of using irurueta-algebra's
     * {@code ArrayUtils.subtractAndReturnNew} to avoid its length checks in the clipping loops.
     *
     * @param a first vector.
     * @param b second vector.
     * @return a - b.
     */
    private static double[] subtract(final double[] a, final double[] b) {
        return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    /**
     * Euclidean distance between two vertices.
     *
     * @param a first vertex.
     * @param b second vertex.
     * @return distance.
     */
    private static double distance(final double[] a, final double[] b) {
        return Math.sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1])
                + (a[2] - b[2]) * (a[2] - b[2]));
    }

    /**
     * Copies a list of points.
     *
     * @param points points to be copied.
     * @return list containing copies of the points.
     */
    private static List<Point3D> copyPoints(final List<Point3D> points) {
        final var result = new ArrayList<Point3D>(points.size());
        for (final var point : points) {
            result.add(new InhomogeneousPoint3D(point));
        }
        return result;
    }
}
