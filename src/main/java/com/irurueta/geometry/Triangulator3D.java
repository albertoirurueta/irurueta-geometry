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

import java.util.List;

/**
 * This class defines a triangulator for 3D polygons. Triangulators divide
 * polygons into triangles, which are the simplest geometric figure.
 * Criteria for triangulation depends on each triangulator implementation.
 * <p>
 * Implementations are ear clipping (VanGoghTriangulator3D), Delaunay (DelaunayTriangulator3D) and boundary
 * preserving near-Delaunay (ConstrainedDelaunayTriangulator3D) triangulation of polygons projected onto a
 * plane. The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation.html">Triangulation: choosing a method</a>.
 */
public abstract class Triangulator3D {

    /**
     * Constant defining minimum vertices allowed in a polygon.
     */
    public static final int MIN_VERTICES = 3;

    /**
     * Constant defining default triangulator method.
     */
    public static final TriangulatorMethod DEFAULT_TRIANGULATOR_METHOD = TriangulatorMethod.VAN_GOGH_TRIANGULATOR;

    /**
     * Empty constructor.
     */
    protected Triangulator3D() {
    }

    /**
     * Returns triangulator method.
     * Each method implementation will divide polygons into triangles using
     * different techniques.
     *
     * @return Triangulator method.
     */
    public abstract TriangulatorMethod getMethod();

    /**
     * Triangulates provided polygon by dividing it into a set of triangles.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    public List<Triangle3D> triangulate(final Polygon3D polygon) throws TriangulatorException {
        return triangulate(polygon, null);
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
    public abstract List<Triangle3D> triangulate(Polygon3D polygon, List<int[]> indices)
            throws TriangulatorException;

    /**
     * Triangulates a polygon formed by provided vertices.
     *
     * @param vertices List of points considered as vertices of a polygon.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    public List<Triangle3D> triangulate(final List<Point3D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a polygon formed by provided vertices.
     *
     * @param vertices List of points considered as vertices of a polygon.
     * @param indices  List where indices of original vertices will be stored.
     *                 This list can be used to refer to the original order of vertices. Notice
     *                 that vertices indices might be repeated because vertices might appear in
     *                 more than one triangle after triangulation. If this parameter is null,
     *                 indices won't be stored in this list.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    public abstract List<Triangle3D> triangulate(List<Point3D> vertices, List<int[]> indices)
            throws TriangulatorException;

    /**
     * Instantiates a triangulator for 3D polygons using default method.
     *
     * @return A triangulator for 3D polygons.
     */
    public static Triangulator3D create() {
        return create(DEFAULT_TRIANGULATOR_METHOD);
    }

    /**
     * Instantiates a triangulator for 3D polygons using provided method.
     * Supported methods are {@link TriangulatorMethod#VAN_GOGH_TRIANGULATOR} (ear clipping),
     * {@link TriangulatorMethod#DELAUNAY_TRIANGULATOR} (Delaunay triangulation) and
     * {@link TriangulatorMethod#CONSTRAINED_DELAUNAY_TRIANGULATOR} (boundary preserving near-Delaunay
     * triangulation), {@link TriangulatorMethod#CONVEX_HULL_TRIANGULATOR} (convex hull of the vertices),
     * {@link TriangulatorMethod#ALPHA_SHAPE_TRIANGULATOR} (alpha shape) and
     * {@link TriangulatorMethod#COCONE_TRIANGULATOR} (Cocone surface reconstruction) and
     * {@link TriangulatorMethod#AUTOMATIC_TRIANGULATOR} (picks the most suitable method for each polygon). Any
     * other (future) value falls back to the Van Gogh method.
     *
     * @param method A triangulator method.
     * @return A triangulator for 3D polygons.
     */
    public static Triangulator3D create(final TriangulatorMethod method) {
        return switch (method) {
            case DELAUNAY_TRIANGULATOR -> new DelaunayTriangulator3D();
            case CONSTRAINED_DELAUNAY_TRIANGULATOR -> new ConstrainedDelaunayTriangulator3D();
            case CONVEX_HULL_TRIANGULATOR -> new ConvexHullTriangulator3D();
            case ALPHA_SHAPE_TRIANGULATOR -> new AlphaShapeTriangulator3D();
            case COCONE_TRIANGULATOR -> new CoconeTriangulator3D();
            case AUTOMATIC_TRIANGULATOR -> new AutomaticTriangulator3D();
            case VAN_GOGH_TRIANGULATOR -> new VanGoghTriangulator3D();
            default -> new VanGoghTriangulator3D();
        };
    }
}
