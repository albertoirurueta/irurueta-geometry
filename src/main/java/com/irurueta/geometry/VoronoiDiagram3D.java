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
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.TreeSet;

/**
 * Voronoi diagram of a set of 3D points (sites).
 * <p>
 * The Voronoi diagram partitions the space into cells, one for each site, made of the points that are closer to
 * that site than to any other one. It is the dual of the Delaunay tetrahedralization of the sites: Voronoi
 * vertices are the circumcentres of the Delaunay tetrahedra, Voronoi faces ({@link VoronoiFace3D}) are dual to
 * Delaunay edges and Voronoi cells ({@link VoronoiCell3D}) are dual to the sites.
 * </p>
 * <p>
 * Numerical Recipes 3rd edition does not cover Voronoi diagrams in 3D (it only describes the 2D case in section
 * 21.7.2), so this class generalizes the design of {@link VoronoiDiagram2D} with the following choices:
 * </p>
 * <ul>
 *     <li>The diagram is built from the tetrahedralization of {@link DelaunayTetrahedralizer3D}, which covers the
 *     whole convex hull of the sites.</li>
 *     <li>Each face is stored <b>once</b>, referencing its left and right sites, and it is shared by the two cells
 *     it separates. The vertices of the face are the circumcentres of the tetrahedra around the dual Delaunay edge,
 *     ordered cyclically by walking through the adjacency of those tetrahedra.</li>
 *     <li>Faces dual to Delaunay edges on the convex hull are unbounded: they are described by explicit rays
 *     (directions of the outward normals of the dual hull triangles) instead of being closed at an arbitrary "big
 *     scale" distance.</li>
 *     <li>Voronoi vertices closer than a tolerance relative to the size of the sites (cospherical sites, such as
 *     the corners of a cube, share the circumsphere of several tetrahedra) are merged, and faces of zero area are
 *     dropped.</li>
 *     <li>Circumcentres are obtained by solving a 3x3 linear system relative to one of the vertices of each
 *     tetrahedron with {@link com.irurueta.algebra.Utils}.</li>
 * </ul>
 * <p>
 * When all the (distinct) sites are coplanar (which includes colinear sites and having only 2 or 3 distinct
 * sites), the diagram is computed by building the {@link VoronoiDiagram2D} of the sites expressed in the plane
 * that contains them and extruding it along the normal of that plane (see {@link #isPlanar()}). Cells are then
 * infinite prisms, faces are unbounded and vertices are the 2D vertices lifted to the plane, which represent the
 * axes of the prisms. The plane is built from the first distinct site (origin), the site farthest from it (which
 * defines the first axis) and the site farthest from the line that joins both of them (which defines the second
 * axis). The volume and surface of unbounded cells are not available (they are infinite), but cells can
 * still be clipped with a box.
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
 */
public final class VoronoiDiagram3D {

    /**
     * Minimum number of distinct sites needed to build a Voronoi diagram.
     */
    public static final int MIN_SITES = 2;

    /**
     * Relative tolerance (to the size of the bounding box of the sites) below which Voronoi vertices are merged.
     * It is looser than the {@code DelaunayTetrahedralizer3D.RELATIVE_TOLERANCE} (1e-12) used for degeneracy tests on purpose:
     * circumcentres of co-spherical sites, such as those of regular grids, are computed from different tetrahedra and differ by round-off error that grows with the circumradius, so a 1e-12 tolerance
     * would leave duplicated vertices and zero-length edges or zero-area faces.
     */
    private static final double MERGE_TOLERANCE = 1e-9;

    /**
     * Relative tolerance (to the size of the bounding box of the sites) below which a site is considered to be
     * on a line when looking for the plane of coplanar sites.
     */
    private static final double COLINEAR_TOLERANCE = 1e-9;

    /**
     * Number of vertices of a tetrahedron.
     */
    private static final int TETRA_VERTICES = 4;

    /**
     * Number of coordinates of a point.
     */
    private static final int COORDS = 3;

    /**
     * Message of the exception raised when sites are not valid.
     */
    private static final String SITE_NOT_VALID = "sites must be finite points not located at infinity";

    /**
     * Message of the exception raised when the tetrahedralization around an edge is not consistent.
     */
    private static final String INCONSISTENT = "inconsistent tetrahedralization around an edge";

    /**
     * Copies of the provided sites.
     */
    private final List<Point3D> sites;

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
    private final List<Point3D> vertices;

    /**
     * Voronoi faces.
     */
    private final List<VoronoiFace3D> faces;

    /**
     * Cells, one for each provided site (duplicated sites share the cell of their first occurrence).
     */
    private final List<VoronoiCell3D> cells;

    /**
     * Delaunay tetrahedra dual to the Voronoi vertices. Empty when sites are coplanar.
     */
    private final List<int[]> tetrahedra;

    /**
     * Indicates whether all sites are coplanar.
     */
    private final boolean planar;

    /**
     * K-D tree used to find nearest sites, or null when there are less than {@link KDTree#MIN_PTS} distinct sites.
     */
    private final KDTree3D tree;

    /**
     * Builds the Voronoi diagram of a set of sites.
     *
     * @param sites sites of the diagram. Duplicated sites are allowed.
     * @throws VoronoiException         if there are less than {@link #MIN_SITES} distinct sites, any site is a
     *                                  point at infinity or has non-finite coordinates, or the sites cannot be
     *                                  tetrahedralized.
     * @throws IllegalArgumentException if the list of sites, or any site, is null.
     */
    public VoronoiDiagram3D(final List<Point3D> sites) throws VoronoiException {
        if (sites == null) {
            throw new IllegalArgumentException("sites must not be null");
        }
        final var n = sites.size();
        final var coordinates = new double[COORDS][n];
        this.sites = new ArrayList<>(n);
        for (var i = 0; i < n; i++) {
            final var site = sites.get(i);
            if (site == null) {
                throw new IllegalArgumentException("sites must not contain null elements");
            }
            if (site.isAtInfinity()) {
                throw new VoronoiException(SITE_NOT_VALID);
            }
            coordinates[0][i] = site.getInhomX();
            coordinates[1][i] = site.getInhomY();
            coordinates[2][i] = site.getInhomZ();
            if (!Double.isFinite(coordinates[0][i]) || !Double.isFinite(coordinates[1][i])
                    || !Double.isFinite(coordinates[2][i])) {
                throw new VoronoiException(SITE_NOT_VALID);
            }
            this.sites.add(new InhomogeneousPoint3D(coordinates[0][i], coordinates[1][i], coordinates[2][i]));
        }

        firstOccurrence = new int[n];
        final var distinct = new ArrayList<Integer>(n);
        final var seen = new HashMap<Coordinates, Integer>();
        for (var i = 0; i < n; i++) {
            final var first = seen.putIfAbsent(
                    new Coordinates(coordinates[0][i] + 0.0, coordinates[1][i] + 0.0, coordinates[2][i] + 0.0), i);
            firstOccurrence[i] = first == null ? i : first;
            if (first == null) {
                distinct.add(i);
            }
        }
        if (distinct.size() < MIN_SITES) {
            throw new VoronoiException("at least " + MIN_SITES + " distinct sites are required");
        }
        distinctSites = List.copyOf(distinct);

        final var extent = extent(coordinates, distinct);
        DelaunayTetrahedralizer3D.Tetrahedralization tetrahedralization = null;
        if (distinct.size() >= TETRA_VERTICES) {
            try {
                tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(this.sites);
            } catch (final CoplanarPointsException e) {
                // coplanar sites are handled with the 2D diagram
                tetrahedralization = null;
            } catch (final TriangulatorException e) {
                throw new VoronoiException("sites cannot be tetrahedralized", e);
            }
        }

        final Parts parts;
        if (tetrahedralization == null) {
            planar = true;
            tetrahedra = List.of();
            parts = buildPlanar(coordinates, distinct, this.sites);
        } else {
            planar = false;
            tetrahedra = tetrahedralization.tetrahedra();
            parts = buildGeneral(coordinates, tetrahedralization, distinct, this.sites,
                    MERGE_TOLERANCE * extent);
        }
        vertices = parts.vertices();
        faces = List.copyOf(parts.faces());

        final var cellList = new ArrayList<VoronoiCell3D>(n);
        for (var i = 0; i < n; i++) {
            cellList.add(parts.cells().get(firstOccurrence[i]));
        }
        cells = List.copyOf(cellList);

        if (distinct.size() >= KDTree.MIN_PTS) {
            final var distinctPoints = new ArrayList<Point3D>(distinct.size());
            for (final var index : distinct) {
                distinctPoints.add(this.sites.get(index));
            }
            tree = new KDTree3D(distinctPoints);
        } else {
            tree = null;
        }
    }

    /**
     * Gets the sites used to build this diagram.
     *
     * @return copies of the sites, in the order they were provided.
     */
    public List<Point3D> getSites() {
        return copyPoints(sites);
    }

    /**
     * Gets the number of sites, including duplicates.
     *
     * @return number of sites.
     */
    public int getNumSites() {
        return sites.size();
    }

    /**
     * Gets the number of distinct sites.
     *
     * @return number of distinct sites.
     */
    public int getNumDistinctSites() {
        return distinctSites.size();
    }

    /**
     * Gets the Voronoi vertices (circumcentres of the Delaunay tetrahedra, after merging coincident ones).
     *
     * @return copies of the vertices. For planar diagrams these are the vertices of the 2D diagram lifted to the
     * plane of the sites.
     */
    public List<Point3D> getVertices() {
        return copyPoints(vertices);
    }

    /**
     * Gets the Voronoi faces. Faces are sorted by their (left, right) pair of sites for non-planar diagrams.
     *
     * @return faces of the diagram.
     */
    public List<VoronoiFace3D> getFaces() {
        return faces;
    }

    /**
     * Gets the cells of all the sites.
     *
     * @return one cell for each provided site. Duplicated sites share the cell of their first occurrence.
     */
    public List<VoronoiCell3D> getCells() {
        return cells;
    }

    /**
     * Gets the cell of a site.
     *
     * @param siteIndex index of the site.
     * @return cell of the site.
     * @throws IndexOutOfBoundsException if the index is out of range.
     */
    public VoronoiCell3D getCell(final int siteIndex) {
        return cells.get(siteIndex);
    }

    /**
     * Gets the Delaunay tetrahedra dual to the Voronoi vertices.
     *
     * @return copies of the positively oriented tetrahedra, each one containing four indices of the sites (first
     * occurrence of duplicates), or an empty list if sites are coplanar.
     */
    public List<int[]> getDelaunayTetrahedra() {
        final var result = new ArrayList<int[]>(tetrahedra.size());
        for (final var tetrahedron : tetrahedra) {
            result.add(tetrahedron.clone());
        }
        return result;
    }

    /**
     * Indicates whether all the distinct sites are coplanar (or colinear, or there are less than 4 of them), so
     * that the diagram is an extrusion of a 2D diagram and all cells are infinite prisms.
     *
     * @return true if the diagram is planar.
     */
    public boolean isPlanar() {
        return planar;
    }

    /**
     * Finds the site that is closest to a point, which is the site whose cell contains the point.
     *
     * @param point point to be checked.
     * @return index of the closest site. If the closest site is duplicated, the index of its first occurrence.
     * @throws IllegalArgumentException if the point is null or is located at infinity.
     */
    public int findNearestSiteIndex(final Point3D point) {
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
     * Clips all the cells with a box.
     *
     * @param box box to clip the cells with.
     * @return list containing, for each site, the faces of the convex polyhedron of the part of its cell inside
     * the box (see {@link VoronoiCell3D#clip(Box3D)}), or null when the cell does not intersect the box (or the
     * intersection has zero volume). Duplicated sites share the list instance of their first occurrence.
     * @throws IllegalArgumentException if the box is null.
     */
    public List<List<Polygon3D>> getClippedCells(final Box3D box) {
        if (box == null) {
            throw new IllegalArgumentException("box must not be null");
        }
        final var n = sites.size();
        final var result = new ArrayList<List<Polygon3D>>(n);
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
     * Computes the largest size of the bounding box of the distinct sites.
     *
     * @param coordinates coordinates of the sites.
     * @param distinct    indices of the distinct sites.
     * @return largest size of the bounding box (at least the smallest positive double).
     */
    private static double extent(final double[][] coordinates, final List<Integer> distinct) {
        var result = 0.0;
        for (var k = 0; k < COORDS; k++) {
            var min = Double.POSITIVE_INFINITY;
            var max = Double.NEGATIVE_INFINITY;
            for (final var index : distinct) {
                min = Math.min(min, coordinates[k][index]);
                max = Math.max(max, coordinates[k][index]);
            }
            result = Math.max(result, max - min);
        }
        return Math.max(result, Double.MIN_NORMAL);
    }

    /**
     * Builds the diagram of coplanar sites by extruding the 2D diagram of the sites expressed in their plane.
     *
     * @param coordinates coordinates of the sites.
     * @param distinct    indices of the distinct sites.
     * @param sites       copies of the sites.
     * @return vertices, faces and cells (indexed by site, null for duplicates).
     * @throws VoronoiException if the 2D diagram cannot be built.
     */
    private static Parts buildPlanar(final double[][] coordinates, final List<Integer> distinct,
                                     final List<Point3D> sites) throws VoronoiException {
        final var basis = planeBasis(coordinates, distinct);
        final var origin = basis[0];
        final var e1 = basis[1];
        final var e2 = basis[2];
        final var normal = basis[3];

        final var n = sites.size();
        final var projected = new ArrayList<Point2D>(n);
        for (var i = 0; i < n; i++) {
            final var q = new double[]{coordinates[0][i] - origin[0], coordinates[1][i] - origin[1],
                    coordinates[2][i] - origin[2]};
            projected.add(new InhomogeneousPoint2D(dot(q, e1), dot(q, e2)));
        }
        final var diagram = new VoronoiDiagram2D(projected);

        final var vertices = new ArrayList<Point3D>();
        for (final var vertex : diagram.getVertices()) {
            vertices.add(lift(vertex, origin, e1, e2));
        }

        final var faces = new ArrayList<VoronoiFace3D>();
        for (final var edge : diagram.getEdges()) {
            final var vertexIndices = new ArrayList<Integer>(2);
            final var faceVertices = new ArrayList<Point3D>(2);
            double[] startRay = null;
            double[] endRay = null;
            final var direction = new double[]{edge.getDirectionX() * e1[0] + edge.getDirectionY() * e2[0],
                    edge.getDirectionX() * e1[1] + edge.getDirectionY() * e2[1],
                    edge.getDirectionX() * e1[2] + edge.getDirectionY() * e2[2]};
            if (edge.getStartVertexIndex() == VoronoiEdge2D.NO_VERTEX) {
                startRay = new double[]{-direction[0], -direction[1], -direction[2]};
            } else {
                vertexIndices.add(edge.getStartVertexIndex());
                faceVertices.add(vertices.get(edge.getStartVertexIndex()));
            }
            if (edge.getEndVertexIndex() == VoronoiEdge2D.NO_VERTEX) {
                endRay = direction;
            } else {
                vertexIndices.add(edge.getEndVertexIndex());
                faceVertices.add(vertices.get(edge.getEndVertexIndex()));
            }
            faces.add(new VoronoiFace3D(edge.getLeftSite(), edge.getRightSite(), sites.get(edge.getLeftSite()),
                    sites.get(edge.getRightSite()), vertexIndices, faceVertices, startRay, endRay, normal));
        }

        final var cells = new ArrayList<VoronoiCell3D>(Collections.nCopies(n, null));
        for (final var site : distinct) {
            final var cell2D = diagram.getCell(site);
            final var cellFaces = new ArrayList<VoronoiFace3D>();
            for (final var edgeIndex : cell2D.getEdgeIndices()) {
                cellFaces.add(faces.get(edgeIndex));
            }
            final var neighbors = cell2D.getNeighbors();
            final var neighborSites = new ArrayList<Point3D>(neighbors.size());
            for (final var neighbor : neighbors) {
                neighborSites.add(sites.get(neighbor));
            }
            final var cellVertices = new ArrayList<Point3D>();
            for (final var vertexIndex : cell2D.getVertexIndices()) {
                cellVertices.add(vertices.get(vertexIndex));
            }
            cells.set(site, new VoronoiCell3D(site, sites.get(site), false, cell2D.getVertexIndices(),
                    cellVertices, cell2D.getEdgeIndices(), cellFaces, neighbors, neighborSites));
        }
        return new Parts(vertices, faces, cells);
    }

    /**
     * Computes an orthonormal basis of the plane containing coplanar sites. The first site is the origin, the first
     * axis goes towards the farthest site and the second axis is perpendicular to it in the plane of the site that
     * is farthest from that line. If sites are colinear any plane containing the line is valid.
     *
     * @param coordinates coordinates of the sites.
     * @param distinct    indices of the distinct sites.
     * @return origin, first axis, second axis and normal of the plane.
     */
    private static double[][] planeBasis(final double[][] coordinates, final List<Integer> distinct) {
        final var first = distinct.getFirst();
        final var origin = new double[]{coordinates[0][first], coordinates[1][first], coordinates[2][first]};

        var far = new double[COORDS];
        var farDistance = -1.0;
        for (final var index : distinct) {
            final var q = new double[]{coordinates[0][index] - origin[0], coordinates[1][index] - origin[1],
                    coordinates[2][index] - origin[2]};
            final var distance = Math.sqrt(dot(q, q));
            if (distance > farDistance) {
                farDistance = distance;
                far = q;
            }
        }
        final var e1 = new double[]{far[0] / farDistance, far[1] / farDistance, far[2] / farDistance};

        // site farthest from the line
        var offLine = new double[COORDS];
        var offDistance = 0.0;
        for (final var index : distinct) {
            final var q = new double[]{coordinates[0][index] - origin[0], coordinates[1][index] - origin[1],
                    coordinates[2][index] - origin[2]};
            final var along = dot(q, e1);
            final var perpendicular = new double[]{q[0] - along * e1[0], q[1] - along * e1[1],
                    q[2] - along * e1[2]};
            final var distance = Math.sqrt(dot(perpendicular, perpendicular));
            if (distance > offDistance) {
                offDistance = distance;
                offLine = perpendicular;
            }
        }

        final double[] e2;
        if (offDistance > COLINEAR_TOLERANCE * farDistance) {
            e2 = new double[]{offLine[0] / offDistance, offLine[1] / offDistance, offLine[2] / offDistance};
        } else {
            // colinear sites: any direction perpendicular to the line
            final double[] axis;
            if (Math.abs(e1[0]) <= Math.abs(e1[1]) && Math.abs(e1[0]) <= Math.abs(e1[2])) {
                axis = new double[]{1.0, 0.0, 0.0};
            } else if (Math.abs(e1[1]) <= Math.abs(e1[2])) {
                axis = new double[]{0.0, 1.0, 0.0};
            } else {
                axis = new double[]{0.0, 0.0, 1.0};
            }
            final var along = dot(axis, e1);
            final var perpendicular = new double[]{axis[0] - along * e1[0], axis[1] - along * e1[1],
                    axis[2] - along * e1[2]};
            final var norm = Math.sqrt(dot(perpendicular, perpendicular));
            e2 = new double[]{perpendicular[0] / norm, perpendicular[1] / norm, perpendicular[2] / norm};
        }
        final var normal = cross(e1, e2);
        return new double[][]{origin, e1, e2, normal};
    }

    /**
     * Lifts a point of the plane coordinate system to 3D.
     *
     * @param point  2D point.
     * @param origin origin of the plane.
     * @param e1     first axis of the plane.
     * @param e2     second axis of the plane.
     * @return 3D point.
     */
    private static Point3D lift(final Point2D point, final double[] origin, final double[] e1, final double[] e2) {
        final var u = point.getInhomX();
        final var v = point.getInhomY();
        return new InhomogeneousPoint3D(origin[0] + u * e1[0] + v * e2[0], origin[1] + u * e1[1] + v * e2[1],
                origin[2] + u * e1[2] + v * e2[2]);
    }

    /**
     * Builds the diagram of non-coplanar sites from their Delaunay tetrahedralization.
     *
     * @param coordinates        coordinates of the sites.
     * @param tetrahedralization Delaunay tetrahedralization.
     * @param distinct          indices of the distinct sites.
     * @param sites             copies of the sites.
     * @param tolerance         distance below which Voronoi vertices are merged.
     * @return vertices, faces and cells (indexed by site, null for duplicates).
     * @throws VoronoiException if the tetrahedralization is not consistent.
     */
    private static Parts buildGeneral(final double[][] coordinates,
                                      final DelaunayTetrahedralizer3D.Tetrahedralization tetrahedralization,
                                      final List<Integer> distinct, final List<Point3D> sites,
                                      final double tolerance) throws VoronoiException {
        final var tetra = tetrahedralization.tetrahedra();
        final var neighbours = tetrahedralization.neighbours();
        final var numTetra = tetra.size();
        final var n = sites.size();

        // Voronoi vertices: circumcentres of the tetrahedra, merging the coincident ones
        final var vertexOf = new int[numTetra];
        final var vertices = new ArrayList<Point3D>();
        final var lookup = new HashMap<Cell, List<Integer>>();
        for (var t = 0; t < numTetra; t++) {
            final var centre = circumcentre(coordinates, tetra.get(t));
            vertexOf[t] = findOrAddVertex(centre, vertices, lookup, tolerance);
        }

        // Delaunay edges, each one with one of its tetrahedra
        final var edgeTetra = new TreeMap<Long, Integer>();
        for (var t = 0; t < numTetra; t++) {
            final var tetrahedron = tetra.get(t);
            for (var i = 0; i < TETRA_VERTICES; i++) {
                for (var j = i + 1; j < TETRA_VERTICES; j++) {
                    final var a = Math.min(tetrahedron[i], tetrahedron[j]);
                    final var b = Math.max(tetrahedron[i], tetrahedron[j]);
                    edgeTetra.putIfAbsent((long) a * n + b, t);
                }
            }
        }

        // faces dual to the edges
        final var faces = new ArrayList<VoronoiFace3D>();
        final var facesOfSite = new HashMap<Integer, List<Integer>>();
        for (final var entry : edgeTetra.entrySet()) {
            final var a = (int) (entry.getKey() / n);
            final var b = (int) (entry.getKey() % n);
            final var face = buildFace(coordinates, tetra, neighbours, vertexOf, vertices, sites, a, b,
                    entry.getValue());
            if (face != null) {
                final var index = faces.size();
                faces.add(face);
                facesOfSite.computeIfAbsent(a, k -> new ArrayList<>()).add(index);
                facesOfSite.computeIfAbsent(b, k -> new ArrayList<>()).add(index);
            }
        }

        final var cells = new ArrayList<VoronoiCell3D>(Collections.nCopies(n, null));
        for (final var entry : facesOfSite.entrySet()) {
            final var site = entry.getKey();
            final var faceIndices = entry.getValue();
            final var cellFaces = new ArrayList<VoronoiFace3D>(faceIndices.size());
            final var neighbors = new ArrayList<Integer>(faceIndices.size());
            final var neighborSites = new ArrayList<Point3D>(faceIndices.size());
            final var vertexSet = new TreeSet<Integer>();
            var bounded = true;
            for (final var faceIndex : faceIndices) {
                final var face = faces.get(faceIndex);
                cellFaces.add(face);
                final var neighbor = face.getLeftSite() == site ? face.getRightSite() : face.getLeftSite();
                neighbors.add(neighbor);
                neighborSites.add(sites.get(neighbor));
                vertexSet.addAll(face.getVertexIndices());
                bounded = bounded && face.isBounded();
            }
            final var vertexIndices = new ArrayList<>(vertexSet);
            final var cellVertices = new ArrayList<Point3D>(vertexIndices.size());
            for (final var vertexIndex : vertexIndices) {
                cellVertices.add(vertices.get(vertexIndex));
            }
            cells.set(site, new VoronoiCell3D(site, sites.get(site), bounded, vertexIndices, cellVertices,
                    faceIndices, cellFaces, neighbors, neighborSites));
        }
        for (final var site : distinct) {
            if (cells.get(site) == null) {
                throw new VoronoiException("site not covered by the tetrahedralization");
            }
        }
        return new Parts(vertices, faces, cells);
    }

    /**
     * Builds the face dual to a Delaunay edge by walking through the tetrahedra around it.
     *
     * @param coordinates coordinates of the sites.
     * @param tetra       tetrahedra.
     * @param neighbours  adjacency of the tetrahedra.
     * @param vertexOf    Voronoi vertex of each tetrahedron.
     * @param vertices    Voronoi vertices.
     * @param sites       copies of the sites.
     * @param a           lowest site of the edge (left site of the face).
     * @param b           highest site of the edge (right site of the face).
     * @param start       a tetrahedron containing the edge.
     * @return the face, or null if it has zero area.
     * @throws VoronoiException if the tetrahedra around the edge are not consistent.
     */
    private static VoronoiFace3D buildFace(final double[][] coordinates, final List<int[]> tetra,
                                           final List<int[]> neighbours, final int[] vertexOf,
                                           final List<Point3D> vertices, final List<Point3D> sites,
                                           final int a, final int b, final int start) throws VoronoiException {
        final var limit = tetra.size() + 1;
        final var forward = new ArrayList<Integer>();
        var current = start;
        var closed = false;
        double[] endRay = null;
        for (var steps = 0; steps <= limit; steps++) {
            final var step = step(coordinates, tetra, neighbours, current, a, b, true);
            if (step.next() == -1) {
                endRay = hullNormal(coordinates, a, b, step.exit(), step.opposite());
                break;
            }
            if (step.next() == start) {
                closed = true;
                break;
            }
            forward.add(step.next());
            current = step.next();
            if (steps == limit) {
                throw new VoronoiException(INCONSISTENT);
            }
        }

        final var chain = new ArrayList<Integer>();
        double[] startRay = null;
        if (!closed) {
            final var backward = new ArrayList<Integer>();
            current = start;
            for (var steps = 0; steps <= limit; steps++) {
                final var step = step(coordinates, tetra, neighbours, current, a, b, false);
                if (step.next() == -1) {
                    startRay = hullNormal(coordinates, a, b, step.exit(), step.opposite());
                    break;
                }
                backward.add(step.next());
                current = step.next();
                if (steps == limit) {
                    throw new VoronoiException(INCONSISTENT);
                }
            }
            Collections.reverse(backward);
            chain.addAll(backward);
        }
        chain.add(start);
        chain.addAll(forward);

        final var vertexIndices = new ArrayList<Integer>(chain.size());
        for (final var t : chain) {
            final var vertex = vertexOf[t];
            if (vertexIndices.isEmpty() || vertexIndices.getLast() != vertex) {
                vertexIndices.add(vertex);
            }
        }
        while (closed && vertexIndices.size() > 1 && vertexIndices.getLast().equals(vertexIndices.getFirst())) {
            vertexIndices.removeLast();
        }
        if (closed && vertexIndices.size() < Polygon3D.MIN_VERTICES) {
            return null;
        }
        final var faceVertices = new ArrayList<Point3D>(vertexIndices.size());
        for (final var vertex : vertexIndices) {
            faceVertices.add(vertices.get(vertex));
        }
        return new VoronoiFace3D(a, b, sites.get(a), sites.get(b), vertexIndices, faceVertices, startRay, endRay,
                null);
    }

    /**
     * Moves from a tetrahedron containing an edge to the next one around the edge. Moving forward rotates
     * counter-clockwise around the axis going from the first to the second site of the edge.
     *
     * @param coordinates coordinates of the sites.
     * @param tetra       tetrahedra.
     * @param neighbours  adjacency of the tetrahedra.
     * @param tetrahedron tetrahedron containing the edge.
     * @param a           first site of the edge.
     * @param b           second site of the edge.
     * @param forward     true to rotate counter-clockwise, false to rotate clockwise.
     * @return next tetrahedron (or -1 on the hull), the site that is not shared with it and the other site of the
     * crossed face.
     */
    private static Step step(final double[][] coordinates, final List<int[]> tetra, final List<int[]> neighbours,
                             final int tetrahedron, final int a, final int b, final boolean forward) {
        final var vertices = tetra.get(tetrahedron);
        var c = -1;
        var d = -1;
        var cPosition = -1;
        var dPosition = -1;
        for (var i = 0; i < TETRA_VERTICES; i++) {
            if (vertices[i] != a && vertices[i] != b) {
                if (c < 0) {
                    c = vertices[i];
                    cPosition = i;
                } else {
                    d = vertices[i];
                    dPosition = i;
                }
            }
        }
        final var ab = difference(coordinates, b, a);
        final var ac = difference(coordinates, c, a);
        final var ad = difference(coordinates, d, a);
        final var counterClockwise = dot(cross(ac, ad), ab) > 0.0;
        // rotating counter-clockwise goes from c to d, so it crosses the face containing d (opposite to c)
        if (counterClockwise == forward) {
            return new Step(neighbours.get(tetrahedron)[cPosition], c, d);
        }
        return new Step(neighbours.get(tetrahedron)[dPosition], d, c);
    }

    /**
     * Computes the outward unit normal of a triangle of the convex hull.
     *
     * @param coordinates coordinates of the sites.
     * @param a           first site of the triangle.
     * @param b           second site of the triangle.
     * @param exit        third site of the triangle.
     * @param opposite    site of the tetrahedron that is not in the triangle (it is at the inner side).
     * @return outward unit normal.
     */
    private static double[] hullNormal(final double[][] coordinates, final int a, final int b, final int exit,
                                       final int opposite) {
        final var normal = cross(difference(coordinates, b, a), difference(coordinates, exit, a));
        final var sign = dot(normal, difference(coordinates, opposite, a)) > 0.0 ? -1.0 : 1.0;
        final var norm = Math.sqrt(dot(normal, normal));
        return new double[]{sign * normal[0] / norm, sign * normal[1] / norm, sign * normal[2] / norm};
    }

    /**
     * Computes the circumcentre of a tetrahedron by solving a 3x3 linear system relative to its first vertex.
     *
     * @param coordinates coordinates of the sites.
     * @param tetrahedron indices of the vertices of the tetrahedron.
     * @return circumcentre.
     * @throws VoronoiException if the tetrahedron is degenerate.
     */
    private static Point3D circumcentre(final double[][] coordinates, final int[] tetrahedron)
            throws VoronoiException {
        try {
            final var m = new Matrix(COORDS, COORDS);
            final var rhs = new double[COORDS];
            for (var i = 0; i < COORDS; i++) {
                final var d = difference(coordinates, tetrahedron[i + 1], tetrahedron[0]);
                for (var k = 0; k < COORDS; k++) {
                    m.setElementAt(i, k, 2.0 * d[k]);
                }
                rhs[i] = dot(d, d);
            }
            final var solution = Utils.solve(m, rhs);
            if (!Double.isFinite(solution[0]) || !Double.isFinite(solution[1]) || !Double.isFinite(solution[2])) {
                throw new VoronoiException("circumcentre of a tetrahedron is not finite");
            }
            return new InhomogeneousPoint3D(coordinates[0][tetrahedron[0]] + solution[0],
                    coordinates[1][tetrahedron[0]] + solution[1], coordinates[2][tetrahedron[0]] + solution[2]);
        } catch (final AlgebraException e) {
            throw new VoronoiException("degenerate tetrahedron", e);
        }
    }

    /**
     * Finds a vertex closer than a tolerance to a point, or adds the point as a new vertex.
     *
     * @param point     point.
     * @param vertices  existing vertices.
     * @param lookup    spatial hash of the existing vertices.
     * @param tolerance distance below which vertices are merged.
     * @return index of the vertex.
     */
    private static int findOrAddVertex(final Point3D point, final List<Point3D> vertices,
                                       final Map<Cell, List<Integer>> lookup, final double tolerance) {
        final var px = point.getInhomX();
        final var py = point.getInhomY();
        final var pz = point.getInhomZ();
        final var ci = (long) Math.floor(px / tolerance);
        final var cj = (long) Math.floor(py / tolerance);
        final var ck = (long) Math.floor(pz / tolerance);
        for (var i = -1; i <= 1; i++) {
            for (var j = -1; j <= 1; j++) {
                for (var k = -1; k <= 1; k++) {
                    final var candidates = lookup.get(new Cell(ci + i, cj + j, ck + k));
                    if (candidates == null) {
                        continue;
                    }
                    for (final var candidate : candidates) {
                        final var vertex = vertices.get(candidate);
                        if (Math.max(Math.abs(vertex.getInhomX() - px), Math.max(Math.abs(vertex.getInhomY() - py),
                                Math.abs(vertex.getInhomZ() - pz))) <= tolerance) {
                            return candidate;
                        }
                    }
                }
            }
        }
        final var index = vertices.size();
        vertices.add(point);
        lookup.computeIfAbsent(new Cell(ci, cj, ck), key -> new ArrayList<>()).add(index);
        return index;
    }

    /**
     * Computes the vector going from a site to another one.
     *
     * @param coordinates coordinates of the sites.
     * @param to          destination site.
     * @param from        origin site.
     * @return vector.
     */
    private static double[] difference(final double[][] coordinates, final int to, final int from) {
        return new double[]{coordinates[0][to] - coordinates[0][from], coordinates[1][to] - coordinates[1][from],
                coordinates[2][to] - coordinates[2][from]};
    }

    /**
     * Dot product of two vectors. Written inline instead of using irurueta-algebra's
     * {@code ArrayUtils.dotProduct} to avoid its length checks in the loops building the diagram.
     *
     * @param u first vector.
     * @param v second vector.
     * @return dot product.
     */
    private static double dot(final double[] u, final double[] v) {
        return u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    }

    /**
     * Cross product of two vectors. Written inline instead of using irurueta-algebra's
     * {@code Utils.crossProduct}, which builds a skew-symmetric {@code Matrix} on every call and throws a checked
     * {@code WrongSizeException}.
     *
     * @param u first vector.
     * @param v second vector.
     * @return cross product.
     */
    private static double[] cross(final double[] u, final double[] v) {
        return new double[]{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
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

    /**
     * Parts of a diagram.
     *
     * @param vertices Voronoi vertices.
     * @param faces    Voronoi faces.
     * @param cells    cells indexed by site, with null for the sites that are not the first occurrence.
     */
    private record Parts(List<Point3D> vertices, List<VoronoiFace3D> faces, List<VoronoiCell3D> cells) {
    }

    /**
     * Step around an edge.
     *
     * @param next     next tetrahedron, or -1 if the crossed face is on the convex hull.
     * @param opposite site of the current tetrahedron that is on the other side of the crossed face.
     * @param exit     the site of the crossed face that is neither of the edge sites.
     */
    private record Step(int next, int opposite, int exit) {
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

    /**
     * Cell of the spatial hash used to merge vertices.
     *
     * @param i index along X.
     * @param j index along Y.
     * @param k index along Z.
     */
    private record Cell(long i, long j, long k) {
    }
}
