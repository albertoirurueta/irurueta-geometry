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
 * Face of a 3D Voronoi diagram (see {@link VoronoiDiagram3D}).
 * <p>
 * A face is the set of points that are equidistant to two sites (the left and the right site) and no closer to any
 * other site, so it always lies on the bisector plane of both sites (see {@link #getBisector()}). A face is dual to
 * a Delaunay edge and it is a convex polygon whose vertices are the circumcentres of the Delaunay tetrahedra around
 * that edge. Three kinds of faces exist:
 * </p>
 * <ul>
 *     <li>Bounded faces: convex polygons with at least 3 vertices.</li>
 *     <li>Unbounded faces dual to Delaunay edges lying on the convex hull of the sites. They are described by an
 *     open polyline of vertices plus a ray leaving the first vertex ({@link #getStartRayDirection()}) and a ray
 *     leaving the last vertex ({@link #getEndRayDirection()}); both rays go to infinity in the direction of the
 *     outward normal of the dual convex hull triangle. The rays are explicit instead of segments closed at an
 *     arbitrary "big scale" distance.</li>
 *     <li>Faces of the diagram of coplanar sites (see {@link VoronoiDiagram3D#isPlanar()}). They are the extrusion,
 *     along the normal of the plane of the sites ({@link #getExtrusionDirection()}, in both senses), of a segment,
 *     a ray or a line of the 2D diagram, hence they are always unbounded.</li>
 * </ul>
 * <p>
 * Each face is stored only once in the diagram and shared by the cells of its two sites (Voronoi diagrams in 3D are
 * not covered by Numerical Recipes). The vertices of a face are ordered counter-clockwise when the face is seen
 * from the right site, so the normal given by the right-hand rule points from the left site towards the right site,
 * that is, outwards of the cell of the left site. For faces of a planar diagram the vertices follow the orientation
 * of the 2D edge they come from.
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
public final class VoronoiFace3D {

    /**
     * Index of the site located at the left of this face.
     */
    private final int leftSite;

    /**
     * Index of the site located at the right of this face.
     */
    private final int rightSite;

    /**
     * Indices of the Voronoi vertices of this face.
     */
    private final List<Integer> vertexIndices;

    /**
     * Voronoi vertices of this face.
     */
    private final List<Point3D> vertices;

    /**
     * Direction of the ray leaving the first vertex to infinity, or null if there is none.
     */
    private final double[] startRayDirection;

    /**
     * Direction of the ray leaving the last vertex to infinity, or null if there is none.
     */
    private final double[] endRayDirection;

    /**
     * Direction along which this face is extruded in both senses, or null if it is not an extrusion.
     */
    private final double[] extrusionDirection;

    /**
     * Bisector plane of the two sites of this face.
     */
    private final Plane bisector;

    /**
     * Area of this face, which is infinite when it is unbounded.
     */
    private final double area;

    /**
     * Constructor.
     *
     * @param leftSite           index of the left site.
     * @param rightSite          index of the right site.
     * @param left               location of the left site.
     * @param right              location of the right site.
     * @param vertexIndices      indices of the Voronoi vertices of the face.
     * @param vertices           Voronoi vertices of the face.
     * @param startRayDirection  direction of the ray leaving the first vertex, or null.
     * @param endRayDirection    direction of the ray leaving the last vertex, or null.
     * @param extrusionDirection extrusion direction, or null.
     */
    VoronoiFace3D(final int leftSite, final int rightSite, final Point3D left, final Point3D right,
                  final List<Integer> vertexIndices, final List<Point3D> vertices,
                  final double[] startRayDirection, final double[] endRayDirection,
                  final double[] extrusionDirection) {
        this.leftSite = leftSite;
        this.rightSite = rightSite;
        this.vertexIndices = List.copyOf(vertexIndices);
        this.vertices = copyPoints(vertices);
        this.startRayDirection = copy(startRayDirection);
        this.endRayDirection = copy(endRayDirection);
        this.extrusionDirection = copy(extrusionDirection);

        final var middle = new InhomogeneousPoint3D(0.5 * (left.getInhomX() + right.getInhomX()),
                0.5 * (left.getInhomY() + right.getInhomY()), 0.5 * (left.getInhomZ() + right.getInhomZ()));
        bisector = new Plane(middle, new double[]{right.getInhomX() - left.getInhomX(),
                right.getInhomY() - left.getInhomY(), right.getInhomZ() - left.getInhomZ()});
        area = isBounded() ? computeArea(this.vertices) : Double.POSITIVE_INFINITY;
    }

    /**
     * Gets the index of the site located at the left of this face.
     *
     * @return index of the left site.
     */
    public int getLeftSite() {
        return leftSite;
    }

    /**
     * Gets the index of the site located at the right of this face.
     *
     * @return index of the right site.
     */
    public int getRightSite() {
        return rightSite;
    }

    /**
     * Gets the indices of the Voronoi vertices of this face.
     *
     * @return indices in {@link VoronoiDiagram3D#getVertices()}, ordered as described in the class documentation.
     */
    public List<Integer> getVertexIndices() {
        return vertexIndices;
    }

    /**
     * Gets the Voronoi vertices of this face.
     *
     * @return copies of the vertices, ordered as described in the class documentation.
     */
    public List<Point3D> getVertices() {
        return copyPoints(vertices);
    }

    /**
     * Gets the direction of the ray leaving the first vertex of this face to infinity.
     *
     * @return copy of the unit direction, or null if this face has no such ray.
     */
    public double[] getStartRayDirection() {
        return copy(startRayDirection);
    }

    /**
     * Gets the direction of the ray leaving the last vertex of this face to infinity.
     *
     * @return copy of the unit direction, or null if this face has no such ray.
     */
    public double[] getEndRayDirection() {
        return copy(endRayDirection);
    }

    /**
     * Gets the direction along which this face is extruded (in both senses). Only faces of the diagram of
     * coplanar sites have it.
     *
     * @return copy of the unit direction, or null if this face is not an extrusion.
     */
    public double[] getExtrusionDirection() {
        return copy(extrusionDirection);
    }

    /**
     * Gets the bisector plane of the left and right sites, which contains this face. Its normal points from the
     * left site towards the right site.
     *
     * @return a new plane instance.
     */
    public Plane getBisector() {
        return new Plane(bisector.getA(), bisector.getB(), bisector.getC(), bisector.getD());
    }

    /**
     * Indicates whether this face is bounded.
     *
     * @return true if the face is a convex polygon, false if it extends to infinity.
     */
    public boolean isBounded() {
        return startRayDirection == null && endRayDirection == null && extrusionDirection == null;
    }

    /**
     * Gets the area of this face.
     *
     * @return area of the face, or {@link Double#POSITIVE_INFINITY} if it is unbounded.
     */
    public double getArea() {
        return area;
    }

    /**
     * Converts this face into a polygon.
     *
     * @return polygon whose vertices are the Voronoi vertices of this face.
     * @throws VoronoiException if the face is unbounded.
     */
    public Polygon3D toPolygon() throws VoronoiException {
        if (!isBounded()) {
            throw new VoronoiException("unbounded faces cannot be converted to a polygon");
        }
        try {
            return new Polygon3D(copyPoints(vertices));
        } catch (final NotEnoughVerticesException e) {
            throw new VoronoiException("face has not enough vertices", e);
        }
    }

    /**
     * Computes the area of a planar polygon.
     *
     * @param polygon polygon vertices.
     * @return area of the polygon.
     */
    private static double computeArea(final List<Point3D> polygon) {
        final var n = polygon.size();
        if (n < Polygon3D.MIN_VERTICES) {
            return 0.0;
        }
        final var origin = polygon.getFirst();
        var sx = 0.0;
        var sy = 0.0;
        var sz = 0.0;
        for (var i = 1; i < n - 1; i++) {
            final var p = polygon.get(i);
            final var q = polygon.get(i + 1);
            final var ax = p.getInhomX() - origin.getInhomX();
            final var ay = p.getInhomY() - origin.getInhomY();
            final var az = p.getInhomZ() - origin.getInhomZ();
            final var bx = q.getInhomX() - origin.getInhomX();
            final var by = q.getInhomY() - origin.getInhomY();
            final var bz = q.getInhomZ() - origin.getInhomZ();
            sx += ay * bz - az * by;
            sy += az * bx - ax * bz;
            sz += ax * by - ay * bx;
        }
        return 0.5 * Math.sqrt(sx * sx + sy * sy + sz * sz);
    }

    /**
     * Copies a direction.
     *
     * @param direction direction to be copied, or null.
     * @return copy of the direction, or null.
     */
    private static double[] copy(final double[] direction) {
        return direction != null ? direction.clone() : null;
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
