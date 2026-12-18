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
import java.util.Collections;
import java.util.LinkedList;
import java.util.List;

/**
 * This class defines a triangulator for 2D polygons. Triangulators divide
 * polygons into triangles, which are the simplest geometric figure.
 * This implementation uses Van Gogh or Ear Cutting algorithm for triangulation.
 * <p>
 * This is the classical ear clipping algorithm: a simple polygon with n vertices is split into n - 2
 * triangles by repeatedly cutting an ear, a convex vertex whose triangle contains no other vertex of the
 * polygon, which always exists by the two ears theorem, see de Berg, M., Cheong, O., van Kreveld, M. and
 * Overmars, M. (2008), Computational Geometry: Algorithms and Applications, 3rd ed., Springer, chapter 3 and
 * Mei, G., Tipper, J. C. and Xu, N., Ear-clipping Based Algorithms of Generating High-quality Polygon
 * Triangulation (arXiv:1212.6038). Polygons with holes or self-intersections are not supported. The
 * mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-ear-clipping.html">Triangulation: ear clipping</a> (see also the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-de-berg">bib-de-berg</a>
 * and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-mei-ear-clipping">bib-mei-ear-clipping</a>).
 * <p>
 * Tolerances are relative to the size of the polygon, so that a polygon and any scaled copy of it produce
 * the same triangulation whatever the units of its coordinates. Being {@code L} the longest side of the
 * axis-aligned bounding box of the original polygon, the area tolerance is {@code 1e-12 * L^2}, or the area
 * error caused by rounding ({@code 4 * ulp(1) * M * L}, being {@code M} the largest absolute coordinate) when the
 * polygon is so far from the origin that it is larger (used to
 * decide whether a point lies inside a triangle, whether a corner is reflex and whether a triangle is
 * degenerate) and the distance tolerance is {@code 1e-12 * L} (used to decide whether a polygon vertex
 * coincides with a vertex of the triangle being tested).
 * <p>
 * Polygons can be provided with their vertices in either clockwise or counterclockwise order: clockwise ones
 * are reversed internally. Returned triangles are always counterclockwise and the indices refer to the order
 * of the vertices provided by the caller. Flat (colinear) corners are never clipped as ears, so no triangle of
 * zero area is ever returned. A polygon with n distinct vertices yields n - 2 triangles, but when it contains
 * repeated vertices or flat corners that remain after clipping, they are discarded without generating
 * triangles, so fewer than n - 2 triangles are returned.
 * <p>
 * A degenerate polygon (all its vertices colinear or coincident, so that no resulting triangle has an area
 * greater than the area tolerance, or with non-finite coordinates) cannot be triangulated and a
 * {@link TriangulatorException} is thrown. A colinear final triangle is still discarded when other valid
 * triangles exist, e.g. a square with an additional vertex in the middle of one of its sides.
 */
public class VanGoghTriangulator2D extends Triangulator2D {

    /**
     * Constructor.
     */
    public VanGoghTriangulator2D() {
        // no action needed
    }

    /**
     * Returns triangulator method.
     * Each method implementation will divide polygons into triangles using
     * different techniques.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.VAN_GOGH_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon) throws TriangulatorException {
        return triangulate(polygon, null);
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles, also providing the indices of the
     * vertices of each triangle.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original polygon vertices will be stored (cleared first, one
     *                {@code int[3]} per returned triangle, in the same order). If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon, final List<int[]> indices)
            throws TriangulatorException {
        // triangulation will modify provided list of vertices, so we make a copy of it
        final var vertices = polygon.getVertices();
        final var verticesCopy = new ArrayList<>(vertices);
        return internalTriangulate(verticesCopy, indices, vertices);
    }

    /**
     * Triangulates a polygon formed by provided vertices.
     *
     * @param vertices List of points considered as vertices of a polygon.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        if (vertices.size() < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        // triangulation will modify provided list of vertices, so we make a copy
        // of it
        final var verticesCopy = new ArrayList<>(vertices);
        return internalTriangulate(verticesCopy, null, vertices);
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
     * @return List of triangles forming the polygon that has been triangulated
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        if (vertices.size() < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        // triangulation will modify provided list of vertices, so we make a copy
        // of it
        final var verticesCopy = new ArrayList<>(vertices);
        return internalTriangulate(verticesCopy, indices, vertices);
    }

    /**
     * Internal method that computes the actual triangulation.
     *
     * @param verticesCopy     List of points considered as verticesCopy of a
     *                         polygon. This list will be modified after execution of this method.
     * @param indices          List where indices of original verticesCopy will be
     *                         stored.
     *                         This list can be used to refer to the original order of verticesCopy.
     *                         Notice that verticesCopy indices might be repeated because verticesCopy
     *                         might appear in more than one triangle after triangulation. If this
     *                         parameter is null, indices won't be stored in this list.
     * @param originalVertices Reference to original list of vertices that won't
     *                         be modified.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    private static List<Triangle2D> internalTriangulate(
            final List<Point2D> verticesCopy, final List<int[]> indices, final List<Point2D> originalVertices)
            throws TriangulatorException {
        if (indices != null) {
            indices.clear();
        }

        if (verticesCopy.size() < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        // tolerances are relative to the size of the original polygon
        final var numVertices = originalVertices.size();
        final var x = new double[numVertices];
        final var y = new double[numVertices];
        for (var i = 0; i < numVertices; i++) {
            final var p = originalVertices.get(i);
            x[i] = p.getInhomX();
            y[i] = p.getInhomY();
        }
        final var size = DelaunayTriangulator2D.size(x, y);
        final var areaTolerance = DelaunayTriangulator2D.areaTolerance(x, y);
        final var distanceTolerance = DelaunayTriangulator2D.RELATIVE_TOLERANCE * size;

        // ear clipping requires counterclockwise vertices. Indices are computed by identity respect to the
        // original list, so reversing the copy does not alter them
        if (Polygon2D.signedArea(originalVertices) < 0.0) {
            Collections.reverse(verticesCopy);
        }

        final var result = new LinkedList<Triangle2D>();

        boolean madeCut;

        Triangle2D triangle = null;

        // Second, apply algorithm
        while (verticesCopy.size() > MIN_VERTICES) {
            madeCut = false;
            final var lastElement = verticesCopy.size() - 1;
            for (int i = 0; i <= lastElement; i++) {

                if (i == 0) {
                    if (triangle == null) {
                        // instantiate triangle if not already instantiated
                        triangle = new Triangle2D(verticesCopy.get(lastElement), verticesCopy.get(0),
                                verticesCopy.get(1));
                    } else {
                        triangle.setVertices(verticesCopy.get(lastElement), verticesCopy.get(0), verticesCopy.get(1));
                    }
                } else if (i == lastElement) {
                    triangle.setVertices(verticesCopy.get(lastElement - 1), verticesCopy.get(lastElement),
                            verticesCopy.get(0));
                } else {
                    triangle.setVertices(verticesCopy.get(i - 1), verticesCopy.get(i), verticesCopy.get(i + 1));
                }

                if (isEar(triangle, verticesCopy, areaTolerance, distanceTolerance)) {
                    // If it is an ear, we build a face out of the triangle being
                    // cut and remove it from polygon by cutting it
                    result.add(triangle);
                    // so that it cannot be reused after being added
                    triangle = null;

                    // cut ear
                    verticesCopy.remove(i);
                    madeCut = true;

                    // Leave from FOR loop to loop again to new reduced vertices set
                    break;
                }
            }

            // if arrived here but no cut was made and polygon size contains
            // more than 3 vertices, then the algorithm failed for some reason,
            // unless only flat corners remain (e.g. because of repeated vertices), which are removed without
            // generating any triangle
            if (!madeCut && !removeFlatCorner(verticesCopy, areaTolerance)) {
                throw new TriangulatorException();
            }
        }

        // instantiate final triangle
        triangle = new Triangle2D(verticesCopy.get(0), verticesCopy.get(1), verticesCopy.get(2));


        // only add final triangle if not co-linear (area greater than small
        // threshold)
        if (!triangle.areVerticesColinear(areaTolerance)) {
            result.add(triangle);
        }

        // if no triangle has a significant area, the polygon is degenerate (this also covers NaN areas)
        var valid = false;
        for (final var t : result) {
            if (t.getArea() > areaTolerance) {
                valid = true;
                break;
            }
        }
        if (!valid) {
            throw new TriangulatorException("degenerate polygon");
        }

        // add indices of triangles verticesCopy
        computeIndices(originalVertices, result, indices);

        return result;
    }

    /**
     * Computes indices of resulting triangles vertices respect to original
     * polygon vertices. Indices are stored in provided indices list.
     *
     * @param vertices  Vertices of polygon.
     * @param triangles Triangles obtained after triangulation.
     * @param indices   Indices of original positions of resulting triangle's
     *                  vertices.
     */
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    private static void computeIndices(
            final List<Point2D> vertices, final List<Triangle2D> triangles, final List<int[]> indices) {
        if (indices != null) {
            int vertexCounter;
            int triangleVertexCounter;
            int[] triangleIndices;
            for (final var t : triangles) {
                triangleVertexCounter = 0;
                triangleIndices = new int[Triangle2D.NUM_VERTICES];
                for (final var p1 : t.getVertices()) {
                    vertexCounter = 0;
                    for (final var p2 : vertices) {
                        if (p1 == p2) {
                            triangleIndices[triangleVertexCounter] = vertexCounter;
                            break;
                        }
                        vertexCounter++;
                    }
                    triangleVertexCounter++;
                }
                indices.add(triangleIndices);
            }
        }
    }

    /**
     * Removes one flat corner (a vertex whose triangle with its neighbours has an area not greater than the
     * tolerance) from provided vertices, without generating any triangle.
     *
     * @param vertices      Remaining vertices of the polygon. Modified when a flat corner is found.
     * @param areaTolerance Area tolerance relative to the size of the original polygon.
     * @return true if a flat corner was removed, false otherwise.
     */
    private static boolean removeFlatCorner(final List<Point2D> vertices, final double areaTolerance) {
        final var size = vertices.size();
        for (var i = 0; i < size; i++) {
            final var corner = new Triangle2D(vertices.get((i + size - 1) % size), vertices.get(i),
                    vertices.get((i + 1) % size));
            if (corner.areVerticesColinear(areaTolerance)) {
                vertices.remove(i);
                return true;
            }
        }
        return false;
    }

    /**
     * Determines if provided triangle can be considered as an ear of the
     * remaining polygon formed by provided vertices, which must be in counterclockwise order.
     * An ear is a triangle located at a corner of a polygon.
     * A triangle is considered an ear if it is strictly counterclockwise (its signed area is greater than the
     * area tolerance, so flat corners and reflex corners are never ears, and no triangle of zero area is
     * ever returned) and no other vertex of the polygon lies within the triangle.
     *
     * @param triangle          A triangle.
     * @param polygonVertices   A list of points forming the remaining polygon
     * @param areaTolerance     Area tolerance relative to the size of the original polygon.
     * @param distanceTolerance Distance tolerance relative to the size of the original polygon.
     * @return true if triangle is ear, false otherwise.
     */
    private static boolean isEar(
            final Triangle2D triangle, final List<Point2D> polygonVertices, final double areaTolerance,
            final double distanceTolerance) {
        // reflex or flat corners cannot be ears (NaN areas are rejected too)
        final var signedArea = triangle.getSignedArea();
        if (Double.isNaN(signedArea) || signedArea <= areaTolerance) {
            return false;
        }

        final var triangleVertices = triangle.getVertices();

        // check that no points in the polygon (aside from points belonging to
        // the triangle) lie inside the triangle
        for (final var testPoint : polygonVertices) {
            // Do not compare with polygon elements which are triangle points
            if (isTriangleVertex(triangleVertices, testPoint, distanceTolerance)) {
                continue;
            }

            if (triangle.isInside(testPoint, areaTolerance)) {
                return false;
            }
        }

        return true;
    }

    /**
     * Determines whether a point is one of the vertices of a triangle: either the same instance or a point
     * whose inhomogeneous coordinates differ at most the distance tolerance. Points are not compared with
     * {@link Point2D#equals(Point2D, double)} because for homogeneous points that compares normalized
     * homogeneous coordinates, which is not a distance.
     *
     * @param triangleVertices  Vertices of the triangle.
     * @param point             Point to be checked.
     * @param distanceTolerance Maximum difference of each coordinate.
     * @return true if the point is a vertex of the triangle, false otherwise.
     */
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    private static boolean isTriangleVertex(
            final List<Point2D> triangleVertices, final Point2D point, final double distanceTolerance) {
        for (final var vertex : triangleVertices) {
            if (vertex == point || (Math.abs(vertex.getInhomX() - point.getInhomX()) <= distanceTolerance
                    && Math.abs(vertex.getInhomY() - point.getInhomY()) <= distanceTolerance)) {
                return true;
            }
        }
        return false;
    }
}
