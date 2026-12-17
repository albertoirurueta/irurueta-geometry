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
 * Computes the closest point of a closed polygonal boundary (e.g. the sides of a triangle or a polygon) to a given
 * point, for any number of dimensions. Sides are segments, so the closest point of a side is either the orthogonal
 * projection of the point, when it falls within the side, or the closest end of the side.
 * Inhomogeneous coordinates are used.
 */
final class BoundaryDistance {

    /**
     * Constructor.
     * Prevents instantiation, because this class only has static methods.
     */
    private BoundaryDistance() {
    }

    /**
     * Computes the closest point of the boundary.
     *
     * @param point    coordinates of the point to be checked.
     * @param vertices coordinates of the vertices of the boundary. The last vertex is joined to the first one.
     *                 Consecutive vertices can be coincident.
     * @param result   array where coordinates of the closest point are stored.
     * @return distance from the point to the closest point of the boundary.
     */
    static double closestPoint(final double[] point, final double[][] vertices, final double[] result) {
        final var candidate = new double[point.length];
        var best = Double.POSITIVE_INFINITY;
        var previous = vertices[vertices.length - 1];
        for (final var vertex : vertices) {
            final var sqrDistance = closestPointOfSide(point, previous, vertex, candidate);
            if (sqrDistance < best) {
                best = sqrDistance;
                System.arraycopy(candidate, 0, result, 0, result.length);
            }
            previous = vertex;
        }
        return Math.sqrt(best);
    }

    /**
     * Gets inhomogeneous coordinates of a 2D point.
     *
     * @param point a point.
     * @return inhomogeneous coordinates.
     */
    static double[] coordinates(final Point2D point) {
        return new double[]{point.getInhomX(), point.getInhomY()};
    }

    /**
     * Gets inhomogeneous coordinates of a 3D point.
     *
     * @param point a point.
     * @return inhomogeneous coordinates.
     */
    static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Computes the closest point of a side.
     *
     * @param point  coordinates of the point to be checked.
     * @param start  coordinates of one end of the side.
     * @param end    coordinates of the other end of the side.
     * @param result array where coordinates of the closest point are stored.
     * @return squared distance from the point to the closest point of the side.
     */
    private static double closestPointOfSide(
            final double[] point, final double[] start, final double[] end, final double[] result) {
        var projection = 0.0;
        var sqrLength = 0.0;
        for (var i = 0; i < point.length; i++) {
            final var direction = end[i] - start[i];
            projection += (point[i] - start[i]) * direction;
            sqrLength += direction * direction;
        }

        // ends are copied, so that they are returned without rounding errors
        final var sideStart = projection <= 0.0 || sqrLength <= 0.0;
        final var sideEnd = projection >= sqrLength;
        var sqrDistance = 0.0;
        for (var i = 0; i < point.length; i++) {
            if (sideStart) {
                result[i] = start[i];
            } else if (sideEnd) {
                result[i] = end[i];
            } else {
                result[i] = start[i] + projection / sqrLength * (end[i] - start[i]);
            }
            final var difference = point[i] - result[i];
            sqrDistance += difference * difference;
        }
        return sqrDistance;
    }
}
