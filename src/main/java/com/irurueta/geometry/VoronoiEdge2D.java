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

import java.io.Serializable;

/**
 * Edge of a 2D Voronoi diagram (see {@link VoronoiDiagram2D}).
 * <p>
 * An edge is the set of points that are equidistant to two sites (the left and the right site) and no closer to any
 * other site, so it always lies on the perpendicular bisector of both sites. Depending on the number of Voronoi
 * vertices it connects, an edge is:
 * </p>
 * <ul>
 *     <li>A segment, when it goes from one Voronoi vertex to another one.</li>
 *     <li>A ray, when it has a single Voronoi vertex (the anchor) and goes to infinity (edges dual to the convex
 *     hull edges of the sites). The ray always extends from the anchor along the outward normal of the dual hull
 *     edge. The stored direction is the direction of travel of the oriented edge: when {@link #getStart()} is not
 *     null the ray leaves the anchor along the stored direction, whereas when {@link #getStart()} is null the ray
 *     comes from infinity and extends from the anchor in the direction opposite to the stored one.</li>
 *     <li>A full line, when all the sites are colinear (or there are only 2 distinct sites) and consequently
 *     there are no Voronoi vertices.</li>
 * </ul>
 * <p>
 * Differences with Numerical Recipes (section 21.7.2): each edge is stored only once in the diagram (Numerical
 * Recipes stores it twice, once for each site), and edges going to infinity are explicit rays instead of
 * segments closed at an arbitrary "big scale" distance.
 * </p>
 * <p>
 * Edges are oriented: when travelling from the start to the end of the edge (or along its direction) the left site
 * is at the left side and the right site is at the right side. Hence, the edge is traversed counter-clockwise
 * around the cell of the left site.
 * </p>
 * <p>
 * Instances of this class are immutable and are created by {@link VoronoiDiagram2D}.
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-nr-voronoi">bib-nr-voronoi</a>.
 * </p>
 */
public final class VoronoiEdge2D implements Serializable {

    /**
     * Value used as vertex index when the edge extends to infinity at that end.
     */
    public static final int NO_VERTEX = -1;

    /**
     * Serial version UID for serialization.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Index of the Voronoi vertex where this edge starts, or {@link #NO_VERTEX} if it comes from infinity.
     */
    private final int startVertexIndex;

    /**
     * Index of the Voronoi vertex where this edge ends, or {@link #NO_VERTEX} if it goes to infinity.
     */
    private final int endVertexIndex;

    /**
     * Index of the site located at the left of this edge.
     */
    private final int leftSite;

    /**
     * Index of the site located at the right of this edge.
     */
    private final int rightSite;

    /**
     * X coordinate of the anchor point of this edge (see {@link #getAnchor()}).
     */
    private final double anchorX;

    /**
     * Y coordinate of the anchor point of this edge (see {@link #getAnchor()}).
     */
    private final double anchorY;

    /**
     * X coordinate of the unit direction of this edge.
     */
    private final double directionX;

    /**
     * Y coordinate of the unit direction of this edge.
     */
    private final double directionY;

    /**
     * X coordinate of the end point of a segment (only meaningful when this edge is bounded).
     */
    private final double endX;

    /**
     * Y coordinate of the end point of a segment (only meaningful when this edge is bounded).
     */
    private final double endY;

    /**
     * Length of this edge, which is infinite for rays and lines.
     */
    private final double length;

    /**
     * Constructor.
     *
     * @param startVertexIndex index of the start Voronoi vertex or {@link #NO_VERTEX}.
     * @param endVertexIndex   index of the end Voronoi vertex or {@link #NO_VERTEX}.
     * @param leftSite         index of the left site.
     * @param rightSite        index of the right site.
     * @param anchorX          X coordinate of the anchor point (see {@link #getAnchor()}).
     * @param anchorY          Y coordinate of the anchor point (see {@link #getAnchor()}).
     * @param directionX       X coordinate of the unit direction (from start to end).
     * @param directionY       Y coordinate of the unit direction (from start to end).
     * @param endX             X coordinate of the end point (only used by bounded edges).
     * @param endY             Y coordinate of the end point (only used by bounded edges).
     * @param length           length of the edge ({@link Double#POSITIVE_INFINITY} if it is not bounded).
     */
    VoronoiEdge2D(final int startVertexIndex, final int endVertexIndex, final int leftSite, final int rightSite,
                  final double anchorX, final double anchorY, final double directionX, final double directionY,
                  final double endX, final double endY, final double length) {
        this.startVertexIndex = startVertexIndex;
        this.endVertexIndex = endVertexIndex;
        this.leftSite = leftSite;
        this.rightSite = rightSite;
        this.anchorX = anchorX;
        this.anchorY = anchorY;
        this.directionX = directionX;
        this.directionY = directionY;
        this.endX = endX;
        this.endY = endY;
        this.length = length;
    }

    /**
     * Gets the index of the Voronoi vertex where this edge starts.
     *
     * @return index of the start vertex in {@link VoronoiDiagram2D#getVertices()}, or {@link #NO_VERTEX} if this
     * edge comes from infinity.
     */
    public int getStartVertexIndex() {
        return startVertexIndex;
    }

    /**
     * Gets the index of the Voronoi vertex where this edge ends.
     *
     * @return index of the end vertex in {@link VoronoiDiagram2D#getVertices()}, or {@link #NO_VERTEX} if this
     * edge goes to infinity.
     */
    public int getEndVertexIndex() {
        return endVertexIndex;
    }

    /**
     * Gets the index of the site located at the left of this edge.
     *
     * @return index of the left site.
     */
    public int getLeftSite() {
        return leftSite;
    }

    /**
     * Gets the index of the site located at the right of this edge.
     *
     * @return index of the right site.
     */
    public int getRightSite() {
        return rightSite;
    }

    /**
     * Indicates whether this edge is a segment connecting two Voronoi vertices.
     *
     * @return true if this edge is bounded, false if it is a ray or a line.
     */
    public boolean isBounded() {
        return startVertexIndex != NO_VERTEX && endVertexIndex != NO_VERTEX;
    }

    /**
     * Indicates whether this edge is a ray, that is, it has exactly one Voronoi vertex.
     *
     * @return true if this edge is a ray, false otherwise.
     */
    public boolean isRay() {
        return (startVertexIndex == NO_VERTEX) != (endVertexIndex == NO_VERTEX);
    }

    /**
     * Indicates whether this edge is a full line, that is, it has no Voronoi vertices. This only happens when all
     * the sites are colinear.
     *
     * @return true if this edge is a full line, false otherwise.
     */
    public boolean isLine() {
        return startVertexIndex == NO_VERTEX && endVertexIndex == NO_VERTEX;
    }

    /**
     * Gets the point where this edge starts.
     *
     * @return start point, or null if this edge comes from infinity. For segments and rays leaving a vertex this is
     * the {@link #getAnchor() anchor}.
     */
    public Point2D getStart() {
        return startVertexIndex == NO_VERTEX ? null : new InhomogeneousPoint2D(anchorX, anchorY);
    }

    /**
     * Gets the point where this edge ends.
     *
     * @return end point, or null if this edge goes to infinity. For rays coming from infinity this is the
     * {@link #getAnchor() anchor}.
     */
    public Point2D getEnd() {
        if (endVertexIndex == NO_VERTEX) {
            return null;
        }
        return startVertexIndex == NO_VERTEX ? getAnchor() : new InhomogeneousPoint2D(endX, endY);
    }

    /**
     * Gets a finite point lying on this edge: the start point of segments and of rays leaving a vertex, the end
     * point of rays coming from infinity, or the middle point of the segment connecting both sites for lines.
     *
     * @return a point of this edge.
     */
    public Point2D getAnchor() {
        return new InhomogeneousPoint2D(anchorX, anchorY);
    }

    /**
     * Gets the X coordinate of the unit direction of this edge. The direction goes from the start to the end of the
     * edge, so the left site is located at the left of the direction.
     *
     * @return X coordinate of the direction.
     */
    public double getDirectionX() {
        return directionX;
    }

    /**
     * Gets the Y coordinate of the unit direction of this edge. The direction goes from the start to the end of the
     * edge, so the left site is located at the left of the direction.
     *
     * @return Y coordinate of the direction.
     */
    public double getDirectionY() {
        return directionY;
    }

    /**
     * Gets the length of this edge.
     *
     * @return length of the edge, or {@link Double#POSITIVE_INFINITY} if it is a ray or a line.
     */
    public double getLength() {
        return length;
    }

    /**
     * Gets the line containing this edge, which is the perpendicular bisector of the left and right sites.
     *
     * @return line containing this edge.
     */
    public Line2D getLine() {
        // Line2D takes the normal (a, b) of the line as its "director vector", which is the edge direction
        // rotated 90 degrees, i.e. the direction joining both sites
        return new Line2D(new InhomogeneousPoint2D(anchorX, anchorY), new double[]{-directionY, directionX});
    }
}
