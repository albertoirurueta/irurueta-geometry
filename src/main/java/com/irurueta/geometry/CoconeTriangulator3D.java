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

import com.irurueta.geometry.DelaunayTetrahedralizer3D.Tetrahedralization;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/**
 * Surface reconstruction of a cloud of 3D points sampled on a smooth closed surface, using the Cocone algorithm
 * (Amenta, Choi, Dey and Leekha) on top of {@link VoronoiDiagram3D}.
 * <p>
 * The algorithm works as follows:
 * <ol>
 *     <li>The Voronoi diagram of the points is computed. For each point the <i>pole</i> is the Voronoi vertex of
 *     its cell that is farthest from the point, and the axis of the point is the direction from the point to its
 *     pole. Cells of points on the convex hull are unbounded, and their axis is the average of the outward normals
 *     of the adjacent hull triangles.</li>
 *     <li>The <i>cocone</i> of a point is the complement of the double cone around its axis, with half-opening
 *     angle {@code pi / 2 - theta} and {@code theta = pi / 8}. A Delaunay triangle is a candidate if its dual
 *     Voronoi edge (a segment, or a ray for triangles on the convex hull) intersects the cocone of its three
 *     vertices.</li>
 *     <li>The manifold is extracted by walking from the outside of the point cloud through the Delaunay
 *     tetrahedra without crossing candidate triangles. The boundary of the tetrahedra that are not reached is the
 *     outer surface, so candidate triangles inside the surface or sharp spurious ones are discarded. If the
 *     boundary is not a manifold (a vertex whose adjacent triangles do not form a single fan) the outside
 *     tetrahedra around the offending vertices are absorbed and the extraction is repeated.</li>
 * </ol>
 * The result is a closed surface made of triangles that use the original vertex instances (no Steiner points),
 * oriented counter-clockwise when seen from outside, so that their normal points outwards. Points that are not on
 * the reconstructed surface (such as points inside it) do not appear in the result. The points must sample the
 * surface densely enough for the algorithm to succeed, otherwise a {@link TriangulatorException} is raised or the
 * result might contain holes.
 * <p>
 * If all vertices are coplanar the triangulation falls back to {@link DelaunayTriangulator3D}. Polygons are
 * triangulated by delegating to {@link ConstrainedDelaunayTriangulator3D}, since surface reconstruction only
 * applies to point clouds.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangles-polygons.html#cocone">Triangles and Polygons</a> and the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-amenta-cocone-2002">bib-amenta-cocone-2002</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-amenta-cocone-1998">bib-amenta-cocone-1998</a>.
 */
public class CoconeTriangulator3D extends Triangulator3D {

    /**
     * Cocone angle theta, in radians, as recommended by the authors of the algorithm.
     */
    private static final double COCONE_ANGLE = Math.PI / 8.0;

    /**
     * Squared sine of the cocone angle.
     */
    private static final double SIN2_THETA = Math.sin(COCONE_ANGLE) * Math.sin(COCONE_ANGLE);

    /**
     * Maximum number of times the outer region is enlarged to repair a non-manifold boundary.
     */
    private static final int MAX_REPAIRS = 50;

    /**
     * Face vertices (positions within a tetrahedron) of the face opposite to the vertex at each position, so that
     * the face is seen counter-clockwise from outside of a positively oriented tetrahedron.
     */
    private static final int[][] OUTWARD_FACES = {{1, 3, 2}, {0, 2, 3}, {0, 3, 1}, {0, 1, 2}};

    /**
     * Fallback triangulator for coplanar vertices.
     */
    private final DelaunayTriangulator3D coplanarTriangulator = new DelaunayTriangulator3D();

    /**
     * Triangulator used to triangulate polygons.
     */
    private final ConstrainedDelaunayTriangulator3D polygonTriangulator = new ConstrainedDelaunayTriangulator3D();

    /**
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.COCONE_TRIANGULATOR;
    }

    /**
     * Triangulates a polygon delegating to {@link ConstrainedDelaunayTriangulator3D}.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon) throws TriangulatorException {
        return polygonTriangulator.triangulate(polygon);
    }

    /**
     * Reconstructs the surface sampled by a set of vertices.
     *
     * @param vertices List of 3D points.
     * @return List of outward oriented triangles using the original vertices.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, non-finite vertices or no surface can be reconstructed).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Reconstructs the surface sampled by a set of vertices.
     *
     * @param vertices List of 3D points.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first).
     *                 If null, indices won't be stored.
     * @return List of outward oriented triangles using the original vertices. If all vertices are coplanar,
     * the result of {@link DelaunayTriangulator3D} is returned instead.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, non-finite vertices or no surface can be reconstructed).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final VoronoiDiagram3D diagram;
        try {
            diagram = new VoronoiDiagram3D(vertices);
        } catch (final VoronoiException e) {
            return coplanarTriangulator.triangulate(vertices, indices);
        }
        if (diagram.isPlanar()) {
            return coplanarTriangulator.triangulate(vertices, indices);
        }

        final var mesh = new Mesh(diagram, vertices);
        final var outside = mesh.walkOutside(mesh.cocone());
        final var faces = mesh.extractSurface(outside);

        if (indices != null) {
            indices.clear();
        }
        final var result = new ArrayList<Triangle3D>(faces.size());
        for (final var face : faces) {
            result.add(new Triangle3D(vertices.get(face[0]), vertices.get(face[1]), vertices.get(face[2])));
            if (indices != null) {
                indices.add(face);
            }
        }
        return result;
    }

    /**
     * Checks whether the link of every vertex of a closed oriented surface is a single cycle.
     *
     * @param faces faces of the surface, each one containing three vertex indices.
     * @return indices of the vertices whose adjacent faces do not form a single fan, which is empty for a closed
     * manifold surface.
     */
    private static List<Integer> nonManifoldVertices(final List<int[]> faces) {
        final var links = new HashMap<Integer, Map<Integer, Integer>>();
        final var bad = new TreeSet<Integer>();
        for (final var face : faces) {
            for (var i = 0; i < 3; i++) {
                final var link = links.computeIfAbsent(face[i], k -> new HashMap<>());
                if (link.put(face[(i + 1) % 3], face[(i + 2) % 3]) != null) {
                    bad.add(face[i]);
                }
            }
        }
        for (final var entry : links.entrySet()) {
            if (bad.contains(entry.getKey())) {
                continue;
            }
            final var link = entry.getValue();
            final int start = link.keySet().iterator().next();
            int current = start;
            var count = 0;
            do {
                final var next = link.get(current);
                count++;
                if (next == null || count > link.size()) {
                    count = -1;
                    break;
                }
                current = next;
            } while (current != start);
            if (count != link.size()) {
                bad.add(entry.getKey());
            }
        }
        return new ArrayList<>(bad);
    }

    /**
     * Gets the coordinates of a point.
     *
     * @param point point.
     * @return coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Dot product of two vectors.
     *
     * @param a first vector.
     * @param b second vector.
     * @return dot product.
     */
    private static double dot(final double[] a, final double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    /**
     * Normalizes a vector.
     *
     * @param v vector.
     * @return unit vector, or null if the vector has zero (or non-finite) length.
     */
    private static double[] normalize(final double[] v) {
        final var norm = Math.sqrt(dot(v, v));
        if (norm == 0.0 || !Double.isFinite(norm)) {
            return null;
        }
        return new double[]{v[0] / norm, v[1] / norm, v[2] / norm};
    }

    /**
     * Checks whether a segment, or a ray, intersects the cocone of a point.
     *
     * @param p      point (apex of the cocone).
     * @param axis   unit axis of the cocone.
     * @param origin first point of the segment or ray.
     * @param dir    segment vector (from first to second point) or ray direction.
     * @param ray    true for a ray, false for a segment.
     * @return true if any point of the segment or ray lies in the cocone.
     */
    private static boolean intersectsCocone(final double[] p, final double[] axis, final double[] origin,
                                            final double[] dir, final boolean ray) {
        final var u0 = new double[]{origin[0] - p[0], origin[1] - p[1], origin[2] - p[2]};
        final var u0n = dot(u0, axis);
        final var wn = dot(dir, axis);
        // q(s) = (u(s) · axis)^2 - sin^2(theta) |u(s)|^2 <= 0 means that u(s) is in the cocone
        final var a = wn * wn - SIN2_THETA * dot(dir, dir);
        final var b = 2.0 * (u0n * wn - SIN2_THETA * dot(u0, dir));
        final var c = u0n * u0n - SIN2_THETA * dot(u0, u0);
        if (c <= 0.0) {
            return true;
        }
        final var qEnd = a + b + c;
        if (!ray && qEnd <= 0.0) {
            return true;
        }
        if (ray && (a < 0.0 || (a == 0.0 && b < 0.0))) {
            return true;
        }
        if (a > 0.0) {
            final var s = -b / (2.0 * a);
            if (s > 0.0 && (ray || s < 1.0)) {
                return (a * s + b) * s + c <= 0.0;
            }
        }
        return false;
    }

    /**
     * Delaunay tetrahedralization with the data needed by the Cocone algorithm.
     */
    private static final class Mesh {

        /**
         * Voronoi diagram of the points.
         */
        private final VoronoiDiagram3D diagram;

        /**
         * Coordinates of the points.
         */
        private final double[][] points;

        /**
         * Positively oriented Delaunay tetrahedra.
         */
        private final List<int[]> tetrahedra;

        /**
         * For each tetrahedron, neighbour across the face opposite to each vertex (-1 on the convex hull).
         */
        private final List<int[]> neighbours;

        /**
         * Circumcentres of the tetrahedra (null for degenerate ones).
         */
        private final double[][] centers;

        /**
         * Unit axes of the points (null for points without axis).
         */
        private final double[][] axes;

        /**
         * Builds the mesh.
         *
         * @param diagram  Voronoi diagram.
         * @param vertices vertices used to build the diagram.
         */
        Mesh(final VoronoiDiagram3D diagram, final List<Point3D> vertices) {
            this.diagram = diagram;
            tetrahedra = diagram.getDelaunayTetrahedra();
            points = new double[vertices.size()][];
            for (var i = 0; i < points.length; i++) {
                points[i] = coordinates(vertices.get(i));
            }

            centers = new double[tetrahedra.size()][];
            for (var t = 0; t < centers.length; t++) {
                final var tetrahedron = tetrahedra.get(t);
                try {
                    centers[t] = coordinates(new Sphere(vertices.get(tetrahedron[0]), vertices.get(tetrahedron[1]),
                            vertices.get(tetrahedron[2]), vertices.get(tetrahedron[3])).getCenter());
                } catch (final CoplanarPointsException e) {
                    centers[t] = null;
                }
            }

            neighbours = new ArrayList<>(tetrahedra.size());
            final var open = new HashMap<List<Integer>, int[]>();
            for (final var ignored : tetrahedra) {
                neighbours.add(new int[]{-1, -1, -1, -1});
            }
            for (var t = 0; t < tetrahedra.size(); t++) {
                final var tetrahedron = tetrahedra.get(t);
                for (var i = 0; i < OUTWARD_FACES.length; i++) {
                    final var key = key(tetrahedron, OUTWARD_FACES[i]);
                    final var other = open.remove(key);
                    if (other == null) {
                        open.put(key, new int[]{t, i});
                    } else {
                        neighbours.get(t)[i] = other[0];
                        neighbours.get(other[0])[other[1]] = t;
                    }
                }
            }
            axes = computeAxes(vertices.size());
        }

        /**
         * Finds the candidate triangles, whose dual Voronoi edge intersects the cocone of their three vertices.
         *
         * @return for each tetrahedron and face position, whether the face is a candidate triangle.
         */
        boolean[][] cocone() {
            final var candidate = new boolean[tetrahedra.size()][4];
            for (var t = 0; t < tetrahedra.size(); t++) {
                final var tetrahedron = tetrahedra.get(t);
                for (var i = 0; i < OUTWARD_FACES.length; i++) {
                    final var neighbour = neighbours.get(t)[i];
                    if (neighbour >= 0 && neighbour < t) {
                        continue;
                    }
                    final var face = OUTWARD_FACES[i];
                    final var normal = neighbour < 0 ? outwardNormal(tetrahedron, face) : null;
                    if (isCocone(tetrahedron, face, t, neighbour, normal)) {
                        candidate[t][i] = true;
                        if (neighbour >= 0) {
                            candidate[neighbour][indexOf(neighbours.get(neighbour), t)] = true;
                        }
                    }
                }
            }
            return candidate;
        }

        /**
         * Marks the tetrahedra reachable from the outside of the point cloud without crossing candidate triangles.
         *
         * @param candidate candidate triangles, see {@link #cocone()}.
         * @return for each tetrahedron, whether it belongs to the outer region.
         */
        boolean[] walkOutside(final boolean[][] candidate) {
            final var outside = new boolean[tetrahedra.size()];
            final var stack = new ArrayList<Integer>();
            for (var t = 0; t < outside.length; t++) {
                for (var i = 0; i < OUTWARD_FACES.length; i++) {
                    if (neighbours.get(t)[i] < 0 && !candidate[t][i] && !outside[t]) {
                        outside[t] = true;
                        stack.add(t);
                    }
                }
            }
            while (!stack.isEmpty()) {
                final var t = stack.remove(stack.size() - 1);
                for (var i = 0; i < OUTWARD_FACES.length; i++) {
                    final var neighbour = neighbours.get(t)[i];
                    if (neighbour >= 0 && !candidate[t][i] && !outside[neighbour]) {
                        outside[neighbour] = true;
                        stack.add(neighbour);
                    }
                }
            }
            return outside;
        }

        /**
         * Extracts the boundary of the region that is not outside, enlarging the outside region around vertices
         * where the boundary is not a manifold.
         *
         * @param outside outer region, see {@link #walkOutside(boolean[][])}. It is modified.
         * @return faces of the surface oriented counter-clockwise when seen from outside.
         * @throws TriangulatorException if no surface can be reconstructed.
         */
        List<int[]> extractSurface(final boolean[] outside) throws TriangulatorException {
            for (var repair = 0; repair <= MAX_REPAIRS; repair++) {
                final var faces = ConvexHullTriangulator3D.boundaryFaces(
                        new Tetrahedralization(tetrahedra, neighbours, List.of()), t -> !outside[t]);
                if (faces.isEmpty()) {
                    throw new TriangulatorException("no surface can be reconstructed from the points");
                }
                final var bad = new HashSet<>(nonManifoldVertices(faces));
                if (bad.isEmpty()) {
                    return faces;
                }
                for (var t = 0; t < outside.length; t++) {
                    if (outside[t] && touches(tetrahedra.get(t), bad)) {
                        outside[t] = false;
                    }
                }
            }
            throw new TriangulatorException("the reconstructed surface is not a manifold");
        }

        /**
         * Builds a key identifying a face regardless of the order of its vertices.
         *
         * @param tetrahedron tetrahedron.
         * @param face        positions of the vertices of the face within the tetrahedron.
         * @return sorted vertex indices of the face.
         */
        private static List<Integer> key(final int[] tetrahedron, final int[] face) {
            final var sorted = new int[]{tetrahedron[face[0]], tetrahedron[face[1]], tetrahedron[face[2]]};
            Arrays.sort(sorted);
            return List.of(sorted[0], sorted[1], sorted[2]);
        }

        /**
         * Finds a value within an array.
         *
         * @param array array to be searched.
         * @param value value to be found.
         * @return position of the value, or -1 if absent.
         */
        private static int indexOf(final int[] array, final int value) {
            for (var i = 0; i < array.length; i++) {
                if (array[i] == value) {
                    return i;
                }
            }
            return -1;
        }

        /**
         * Checks whether a tetrahedron has any of the given vertices.
         *
         * @param tetrahedron tetrahedron.
         * @param vertices    vertex indices.
         * @return true if the tetrahedron uses any of the vertices.
         */
        private static boolean touches(final int[] tetrahedron, final Set<Integer> vertices) {
            for (final var vertex : tetrahedron) {
                if (vertices.contains(vertex)) {
                    return true;
                }
            }
            return false;
        }

        /**
         * Computes the unit outward normal of a face of a positively oriented tetrahedron.
         *
         * @param tetrahedron tetrahedron.
         * @param face        positions of the vertices of the face within the tetrahedron.
         * @return unit normal, or null if the face is degenerate.
         */
        private double[] outwardNormal(final int[] tetrahedron, final int[] face) {
            final var a = points[tetrahedron[face[0]]];
            final var b = points[tetrahedron[face[1]]];
            final var c = points[tetrahedron[face[2]]];
            final var ux = b[0] - a[0];
            final var uy = b[1] - a[1];
            final var uz = b[2] - a[2];
            final var vx = c[0] - a[0];
            final var vy = c[1] - a[1];
            final var vz = c[2] - a[2];
            return normalize(new double[]{uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx});
        }

        /**
         * Checks whether the Voronoi edge dual to a Delaunay triangle intersects the cocone of its vertices.
         *
         * @param tetrahedron tetrahedron owning the triangle.
         * @param face        positions of the vertices of the triangle within the tetrahedron.
         * @param t           index of the tetrahedron.
         * @param neighbour   tetrahedron on the other side of the triangle, or -1 on the convex hull.
         * @param normal      outward normal of the triangle if it is on the convex hull, null otherwise.
         * @return true if the triangle is a candidate.
         */
        private boolean isCocone(final int[] tetrahedron, final int[] face, final int t, final int neighbour,
                                 final double[] normal) {
            final var origin = centers[t];
            if (origin == null) {
                return false;
            }
            final double[] dir;
            if (neighbour >= 0) {
                final var end = centers[neighbour];
                if (end == null) {
                    return false;
                }
                dir = new double[]{end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]};
            } else if (normal != null) {
                dir = normal;
            } else {
                return false;
            }
            for (final var position : face) {
                final var vertex = tetrahedron[position];
                final var axis = axes[vertex];
                if (axis == null || !intersectsCocone(points[vertex], axis, origin, dir, neighbour < 0)) {
                    return false;
                }
            }
            return true;
        }

        /**
         * Computes the axis of each point: direction to its pole, or average outward normal of the adjacent hull
         * triangles when its Voronoi cell is unbounded.
         *
         * @param n number of points.
         * @return axes, null for points that are not a vertex of any tetrahedron or have no valid axis.
         */
        private double[][] computeAxes(final int n) {
            final var hullNormals = new double[n][3];
            final var used = new boolean[n];
            for (var t = 0; t < tetrahedra.size(); t++) {
                final var tetrahedron = tetrahedra.get(t);
                for (final var vertex : tetrahedron) {
                    used[vertex] = true;
                }
                for (var i = 0; i < OUTWARD_FACES.length; i++) {
                    if (neighbours.get(t)[i] >= 0) {
                        continue;
                    }
                    final var normal = outwardNormal(tetrahedron, OUTWARD_FACES[i]);
                    if (normal == null) {
                        continue;
                    }
                    for (final var position : OUTWARD_FACES[i]) {
                        final var sum = hullNormals[tetrahedron[position]];
                        sum[0] += normal[0];
                        sum[1] += normal[1];
                        sum[2] += normal[2];
                    }
                }
            }

            final var result = new double[n][];
            for (var i = 0; i < n; i++) {
                if (!used[i]) {
                    continue;
                }
                final var cell = diagram.getCell(i);
                if (!cell.isBounded()) {
                    result[i] = normalize(hullNormals[i]);
                }
                if (result[i] == null) {
                    result[i] = poleDirection(i, cell);
                }
            }
            return result;
        }

        /**
         * Computes the direction from a point to the farthest vertex of its Voronoi cell.
         *
         * @param index index of the point.
         * @param cell  Voronoi cell of the point.
         * @return unit direction, or null if the cell has no vertices.
         */
        private double[] poleDirection(final int index, final VoronoiCell3D cell) {
            final var p = points[index];
            double[] best = null;
            var bestDistance = -1.0;
            for (final var vertex : cell.getVertices()) {
                final var d = new double[]{vertex.getInhomX() - p[0], vertex.getInhomY() - p[1],
                        vertex.getInhomZ() - p[2]};
                final var distance = dot(d, d);
                if (distance > bestDistance) {
                    bestDistance = distance;
                    best = d;
                }
            }
            return best != null ? normalize(best) : null;
        }
    }
}
