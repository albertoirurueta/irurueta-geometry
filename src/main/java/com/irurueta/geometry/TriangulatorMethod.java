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
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangles-polygons.html">Triangles
 * and Polygons</a>.
 */
public enum TriangulatorMethod {
    /**
     * Trangulator using Vang Gogh (aka ear cutting) algorithm.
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
    CONSTRAINED_DELAUNAY_TRIANGULATOR
}
