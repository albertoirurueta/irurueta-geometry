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
import java.util.List;
import java.util.function.IntPredicate;

/**
 * Triangulator of 3D vertices that returns the boundary surface of their convex hull.
 * <p>
 * The vertices are tetrahedralized using {@link DelaunayTetrahedralizer3D}, and the triangles of the result are
 * the faces of the tetrahedra that have no neighbour (they lie on the hull). Each triangle uses the original
 * vertex instances (no Steiner points) and is oriented counter-clockwise when seen from outside of the hull, so
 * that its normal points outwards. Duplicated points are merged and points inside the hull are not part of the
 * result.
 * <p>
 * If there are fewer than four vertices, or all of them are coplanar, the hull encloses no volume, and the
 * triangulation falls back to {@link DelaunayTriangulator3D}. Points that are nearly, but not within the tolerance,
 * coplanar give a closed, very thin hull (the tetrahedralization is never empty); only points within the tolerance
 * use the flat fallback. The {@link #triangulate(Polygon3D)} and
 * {@link #triangulate(Polygon3D, List)} overloads preserve the polygon boundary and delegate to
 * {@link ConstrainedDelaunayTriangulator3D}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-convex-hull.html#convex-hull-3d">Triangulation: convex hull in 3D</a> and the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-bowyer">bib-bowyer</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-watson">bib-watson</a>.
 */
public class ConvexHullTriangulator3D extends Triangulator3D {

    /**
     * Face vertices (positions within a tetrahedron) of the face opposite to the vertex at each position, so that
     * the face is seen counter-clockwise from outside of a positively oriented tetrahedron.
     */
    static final int[][] OUTWARD_FACES = {{1, 3, 2}, {0, 2, 3}, {0, 3, 1}, {0, 1, 2}};

    /**
     * Tetrahedralizer, reused between calls.
     */
    private final DelaunayTetrahedralizer3D tetrahedralizer = new DelaunayTetrahedralizer3D();

    /**
     * Fallback triangulator for coplanar vertices.
     */
    private final DelaunayTriangulator3D coplanarTriangulator = new DelaunayTriangulator3D();

    /**
     * Triangulator used for polygons.
     */
    private final ConstrainedDelaunayTriangulator3D polygonTriangulator = new ConstrainedDelaunayTriangulator3D();

    /**
     * Constructor.
     */
    public ConvexHullTriangulator3D() {
        // no action needed
    }

    /**
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.CONVEX_HULL_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles, also reporting the vertex indices
     * of each triangle.
     * The polygon boundary is preserved.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original vertices will be stored. The list is cleared first and
     *                one {@code int[3]} is added per resulting triangle, in the same order as the returned
     *                triangles. Each index refers to a position in {@code polygon.getVertices()}. Notice
     *                that vertices indices might be repeated because vertices might appear in
     *                more than one triangle after triangulation. If this parameter is null,
     *                indices won't be stored in this list.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon, final List<int[]> indices)
            throws TriangulatorException {
        return polygonTriangulator.triangulate(polygon.getVertices(), indices);
    }

    /**
     * Computes the triangles of the convex hull of a set of vertices.
     *
     * @param vertices List of 3D points.
     * @return List of outward oriented triangles using the original vertices.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, non-finite vertices or degenerate vertices).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Computes the triangles of the convex hull of a set of vertices.
     *
     * @param vertices List of 3D points.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first).
     *                 If null, indices won't be stored.
     * @return List of outward oriented triangles using the original vertices. If there are fewer than four
     * vertices or all of them are coplanar, the result of {@link DelaunayTriangulator3D} is returned instead.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, non-finite vertices or degenerate vertices).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var tetrahedralization = tetrahedralizeVolume(tetrahedralizer, vertices);
        if (tetrahedralization == null) {
            return coplanarTriangulator.triangulate(vertices, indices);
        }

        return buildTriangles(vertices, boundaryFaces(tetrahedralization, null), indices);
    }

    /**
     * Tetrahedralizes a set of vertices enclosing a volume.
     *
     * @param tetrahedralizer tetrahedralizer to be used.
     * @param vertices        vertices to be tetrahedralized.
     * @return tetrahedralization, or null if there are fewer than four vertices or they are coplanar (they enclose
     * no volume).
     * @throws TriangulatorException if vertices are not valid or the tetrahedralization cannot be computed.
     */
    static Tetrahedralization tetrahedralizeVolume(final DelaunayTetrahedralizer3D tetrahedralizer,
                                                   final List<Point3D> vertices) throws TriangulatorException {
        if (vertices.size() < DelaunayTetrahedralizer3D.MIN_POINTS) {
            return null;
        }
        try {
            return tetrahedralizer.tetrahedralize(vertices);
        } catch (final CoplanarPointsException e) {
            return null;
        }
    }

    /**
     * Gets the boundary faces of the region formed by a subset of the tetrahedra of a tetrahedralization. A face
     * of a kept tetrahedron is on the boundary if it lies on the convex hull or its neighbour is not kept.
     * Faces are oriented counter-clockwise when seen from outside of the region.
     *
     * @param tetrahedralization tetrahedralization.
     * @param keep               predicate receiving the index of a tetrahedron and telling whether it belongs to
     *                           the region. If null, all tetrahedra are kept (convex hull).
     * @return list of boundary faces, each one containing three indices of the points provided to the
     * tetrahedralizer.
     */
    static List<int[]> boundaryFaces(final Tetrahedralization tetrahedralization, final IntPredicate keep) {
        final var tetrahedra = tetrahedralization.tetrahedra();
        final var neighbours = tetrahedralization.neighbours();
        final var result = new ArrayList<int[]>();
        for (var t = 0; t < tetrahedra.size(); t++) {
            if (keep != null && !keep.test(t)) {
                continue;
            }
            final var tetrahedron = tetrahedra.get(t);
            final var tetrahedronNeighbours = neighbours.get(t);
            for (var i = 0; i < OUTWARD_FACES.length; i++) {
                final var neighbour = tetrahedronNeighbours[i];
                if (neighbour >= 0 && (keep == null || keep.test(neighbour))) {
                    continue;
                }
                final var face = OUTWARD_FACES[i];
                result.add(new int[]{tetrahedron[face[0]], tetrahedron[face[1]], tetrahedron[face[2]]});
            }
        }
        return result;
    }

    /**
     * Builds the triangles of a list of faces using the original vertex instances.
     *
     * @param vertices vertices referred to by the faces.
     * @param faces    faces, each one containing three indices of the vertices.
     * @param indices  list where the faces are stored (cleared first). If null, faces are not stored.
     * @return triangles of the faces, in the same order and orientation.
     */
    static List<Triangle3D> buildTriangles(final List<Point3D> vertices, final List<int[]> faces,
                                           final List<int[]> indices) {
        if (indices != null) {
            indices.clear();
            indices.addAll(faces);
        }
        final var result = new ArrayList<Triangle3D>(faces.size());
        for (final var face : faces) {
            result.add(new Triangle3D(vertices.get(face[0]), vertices.get(face[1]), vertices.get(face[2])));
        }
        return result;
    }
}
