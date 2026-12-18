/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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
 * Helper shared by the 3D Delaunay based triangulators: projects 3D vertices onto a plane (orthogonal to their
 * Newell normal for ordered polygons, or best fitting an unordered point set), runs a 2D triangulator and maps the
 * resulting triangles back to the original 3D vertices.
 * Instances of this class are not thread-safe.
 * <p>
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-delaunay.html#projection-3d">Triangulation: Delaunay</a> (Newell normal and planar projection).
 */
final class ProjectedTriangulation {

    /**
     * Constructor.
     */
    private ProjectedTriangulation() {
    }

    /**
     * Triangulates 3D vertices using a 2D triangulator on their planar projection.
     *
     * @param triangulator 2D triangulator.
     * @param projection   projection onto the plane of the vertices.
     * @param vertices     3D vertices.
     * @param indices      list where original vertex indices of each triangle are stored (cleared first). It can
     *                     be null.
     * @return list of triangles using the original 3D vertices.
     * @throws TriangulatorException if triangulation cannot be done.
     */
    static List<Triangle3D> triangulate(final Triangulator2D triangulator, final PlanarProjection projection,
                                        final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var projected = projection.project(vertices);
        final var triangleIndices = new ArrayList<int[]>();
        return build(vertices, triangulator.triangulate(projected, triangleIndices), triangleIndices, indices);
    }

    /**
     * Triangulates 3D polygon vertices: convex projections use the pure Delaunay algorithm, otherwise the boundary
     * preserving constrained algorithm is used.
     *
     * @param triangulator 2D Delaunay triangulator.
     * @param vertices     ordered 3D polygon vertices.
     * @param indices      list where original vertex indices of each triangle are stored (cleared first). It can
     *                     be null.
     * @return list of triangles using the original 3D vertices.
     * @throws TriangulatorException if triangulation cannot be done.
     */
    static List<Triangle3D> triangulatePolygon(final DelaunayTriangulator2D triangulator,
                                               final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var projected = new PlanarProjection(vertices).project(vertices);
        final var triangleIndices = new ArrayList<int[]>();
        return build(vertices, triangulator.triangulatePolygon(projected, triangleIndices), triangleIndices,
                indices);
    }

    /**
     * Maps 2D triangles back to the original 3D vertices.
     *
     * @param vertices        original 3D vertices.
     * @param triangles2D     2D triangles (only used for their count).
     * @param triangleIndices vertex indices of each triangle.
     * @param indices         output indices list or null.
     * @return 3D triangles.
     */
    private static List<Triangle3D> build(final List<Point3D> vertices, final List<Triangle2D> triangles2D,
                                          final List<int[]> triangleIndices, final List<int[]> indices) {
        final var result = new ArrayList<Triangle3D>(triangles2D.size());
        if (indices != null) {
            indices.clear();
        }
        for (final var tri : triangleIndices) {
            result.add(new Triangle3D(vertices.get(tri[0]), vertices.get(tri[1]), vertices.get(tri[2])));
            if (indices != null) {
                indices.add(tri.clone());
            }
        }
        return result;
    }
}
