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

/**
 * This enumeration defines triangulator methods.
 * <p>
 * The mathematical details of each method are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation.html">Triangulation: choosing a method</a>.
 */
public enum TriangulatorMethod {
    /**
     * Triangulator using Van Gogh (aka ear cutting) algorithm.
     */
    VAN_GOGH_TRIANGULATOR,

    /**
     * Triangulator using a Delaunay triangulation (Numerical Recipes algorithm). Point lists are treated as
     * unordered point sets and the result is the Delaunay triangulation of their convex hull. Polygons always keep
     * their boundary: convex polygons are triangulated with the pure Delaunay algorithm and non-convex polygons
     * fall back to the {@link #CONSTRAINED_DELAUNAY_TRIANGULATOR} method.
     */
    DELAUNAY_TRIANGULATOR,

    /**
     * Triangulator that preserves the boundary of any simple polygon (concave ones included) and produces a
     * near-Delaunay triangulation by flipping interior diagonals of an ear clipping triangulation.
     */
    CONSTRAINED_DELAUNAY_TRIANGULATOR,

    /**
     * Triangulator returning the boundary surface of the convex hull of a point set, built from the faces of the
     * Delaunay tetrahedralization that lie on the hull.
     * <p>
     * It is only a truly 3D method: in 2D it is mapped to {@link #DELAUNAY_TRIANGULATOR}, which triangulates the
     * convex hull of the points. In 3D, coplanar point sets fall back to the Delaunay triangulator (a flat hull,
     * triangulated once) and polygons fall back to the {@link #CONSTRAINED_DELAUNAY_TRIANGULATOR} method.
     */
    CONVEX_HULL_TRIANGULATOR,

    /**
     * Triangulator returning the (regularised) alpha shape of a point set: the Delaunay simplices whose circumradius
     * is not greater than alpha (triangles in 2D, tetrahedra in 3D), which allows recovering concavities that the
     * convex hull hides. In 3D the boundary triangles of the kept tetrahedra are returned.
     * <p>
     * It supports both 2D and 3D. In 3D, coplanar point sets fall back to the Delaunay triangulator and, in both
     * dimensions, polygons fall back to the {@link #CONSTRAINED_DELAUNAY_TRIANGULATOR} method.
     */
    ALPHA_SHAPE_TRIANGULATOR,

    /**
     * Triangulator reconstructing a surface from a 3D point cloud using the cocone algorithm, which relies on the
     * Voronoi diagram of the points.
     * <p>
     * It is only a truly 3D method: in 2D it is mapped to {@link #DELAUNAY_TRIANGULATOR}. In 3D, coplanar point
     * sets fall back to the Delaunay triangulator and polygons fall back to the
     * {@link #CONSTRAINED_DELAUNAY_TRIANGULATOR} method.
     */
    COCONE_TRIANGULATOR,

    /**
     * Triangulator that automatically picks the most suitable method for each polygon, which is always treated as
     * an ordered polygon whose boundary is preserved:
     * <ul>
     *     <li>3 vertices: the triangle itself.</li>
     *     <li>4 vertices: split along the valid diagonal that maximises the smallest interior angle of the two
     *     triangles (the one through the reflex vertex for concave quadrilaterals).</li>
     *     <li>Convex polygons with more vertices: {@link #DELAUNAY_TRIANGULATOR}.</li>
     *     <li>Other polygons: {@link #CONSTRAINED_DELAUNAY_TRIANGULATOR}.</li>
     *     <li>If any of them fails: {@link #VAN_GOGH_TRIANGULATOR} as a fallback (in 2D only for convex polygons,
     *     because the constrained method already starts with ear clipping).</li>
     * </ul>
     */
    AUTOMATIC_TRIANGULATOR
}
