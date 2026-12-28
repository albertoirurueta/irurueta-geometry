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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;

import java.io.Serial;
import java.io.Serializable;
import java.util.Arrays;
import java.util.List;

/**
 * Distance between two uncertain 3D points, or length of the path through an ordered list of uncertain 3D points,
 * together with its variance and standard deviation.
 * <p>
 * The length of the path through the points {@code p_1, ..., p_N} is {@code L = sum d_i}, where
 * {@code d_i = |p_(i+1) - p_i|} (the distance between two points is the case {@code N = 2}). Its variance is
 * obtained by first-order propagation as {@code g' C g}, where {@code C} is the covariance of the coordinates of all
 * the points and {@code g} is the gradient of the length. The part of the gradient that refers to point {@code i} is
 * {@code u_(i-1) - u_i}, where {@code u_i = (p_(i+1) - p_i) / d_i}, leaving out the term that does not exist at
 * either end of the path.
 * <p>
 * This is a first-order approximation: it is only good when the errors of the points are small compared with the
 * distances between consecutive points.
 * <p>
 * When two consecutive points coincide (their computed distance is exactly 0), a {@link CoincidentPointsException}
 * is raised, because the distance has no gradient there, and hence its variance cannot be propagated. Points that
 * are not consecutive in a path can coincide, so a path can visit the same place twice and can be closed.
 * <p>
 * Covariances refer to inhomogeneous coordinates. They are checked to be finite and symmetric, but they are not
 * fully checked to be positive semi-definite: an invalid covariance is only rejected when the resulting variance is
 * negative beyond rounding error.
 * <p>
 * Instances of this class are immutable.
 */
public final class DistanceUncertainty3D implements Serializable {

    /**
     * Serialization version.
     */
    @Serial
    private static final long serialVersionUID = 1L;

    /**
     * Maximum difference between symmetric elements of a covariance matrix, relative to its largest absolute element.
     */
    private static final double SYMMETRY_TOLERANCE = 1e-9;

    /**
     * Maximum magnitude of a negative variance to be considered a rounding error, relative to the sum of the absolute
     * values of the products that are added to compute it.
     */
    private static final double NEGATIVE_VARIANCE_TOLERANCE = 1e-9;

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int COORDINATES = Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

    /**
     * Minimum number of points of a path.
     */
    private static final int MIN_POINTS = 2;

    /**
     * Distance between two points, or length of a path.
     */
    private final double distance;

    /**
     * Variance of the distance.
     */
    private final double variance;

    /**
     * Constructor.
     *
     * @param distance distance between two points, or length of a path.
     * @param variance variance of the distance.
     */
    private DistanceUncertainty3D(final double distance, final double variance) {
        this.distance = distance;
        this.variance = variance;
    }

    /**
     * Computes the distance between two points whose errors are independent, and its variance.
     * <p>
     * Coordinates of covariance matrices are in {@code x, y, z} order.
     *
     * @param point1      first point.
     * @param covariance1 3x3 covariance of the inhomogeneous coordinates of the first point.
     * @param point2      second point.
     * @param covariance2 3x3 covariance of the inhomogeneous coordinates of the second point.
     * @return distance between the points and its variance.
     * @throws IllegalArgumentException  if any argument is {@code null}, if a point has coordinates that are not
     *                                   finite (e.g. it is at infinity), if a covariance is not a 3x3 finite and
     *                                   symmetric matrix, or if the resulting variance is negative beyond rounding
     *                                   error (a covariance is not positive semi-definite).
     * @throws CoincidentPointsException if both points coincide.
     */
    public static DistanceUncertainty3D between(
            final Point3D point1, final Matrix covariance1, final Point3D point2, final Matrix covariance2)
            throws CoincidentPointsException {
        checkCovariance(covariance1, COORDINATES);
        checkCovariance(covariance2, COORDINATES);

        final var gradient = new double[MIN_POINTS * COORDINATES];
        final var distance = computeGradient(Arrays.asList(point1, point2), gradient);
        final var gradient1 = block(gradient, 0);
        final var gradient2 = block(gradient, 1);

        final var variance = product(gradient1, covariance1, gradient1)
                + product(gradient2, covariance2, gradient2);
        final var magnitude = magnitude(gradient1, covariance1, gradient1)
                + magnitude(gradient2, covariance2, gradient2);
        return create(distance, variance, magnitude);
    }

    /**
     * Computes the distance between two points whose errors are correlated, and its variance.
     * <p>
     * Coordinates of covariance matrices are in {@code x, y, z} order. The cross-covariance is {@code E[e1 e2']},
     * where {@code e1} and {@code e2} are the errors of the points: its rows refer to the coordinates of the first
     * point and its columns to the ones of the second point. Hence, it is the top right block of the 6x6 joint
     * covariance of both points, and it does not have to be symmetric.
     *
     * @param point1          first point.
     * @param covariance1     3x3 covariance of the inhomogeneous coordinates of the first point.
     * @param point2          second point.
     * @param covariance2     3x3 covariance of the inhomogeneous coordinates of the second point.
     * @param crossCovariance 3x3 cross-covariance between the first and the second point.
     * @return distance between the points and its variance.
     * @throws IllegalArgumentException  if any argument is {@code null}, if a point has coordinates that are not
     *                                   finite (e.g. it is at infinity), if a covariance is not a 3x3 finite and
     *                                   symmetric matrix, if the cross-covariance is not a 3x3 finite matrix, or if
     *                                   the resulting variance is negative beyond rounding error (the joint covariance
     *                                   is not positive semi-definite).
     * @throws CoincidentPointsException if both points coincide.
     */
    public static DistanceUncertainty3D between(
            final Point3D point1, final Matrix covariance1, final Point3D point2, final Matrix covariance2,
            final Matrix crossCovariance) throws CoincidentPointsException {
        checkCovariance(covariance1, COORDINATES);
        checkCovariance(covariance2, COORDINATES);
        checkMatrix(crossCovariance, COORDINATES);

        final var gradient = new double[MIN_POINTS * COORDINATES];
        final var distance = computeGradient(Arrays.asList(point1, point2), gradient);
        final var gradient1 = block(gradient, 0);
        final var gradient2 = block(gradient, 1);

        final var variance = product(gradient1, covariance1, gradient1)
                + product(gradient2, covariance2, gradient2)
                + 2.0 * product(gradient1, crossCovariance, gradient2);
        final var magnitude = magnitude(gradient1, covariance1, gradient1)
                + magnitude(gradient2, covariance2, gradient2)
                + 2.0 * magnitude(gradient1, crossCovariance, gradient2);
        return create(distance, variance, magnitude);
    }

    /**
     * Computes the length of the path through an ordered list of points whose errors are independent, and its
     * variance.
     * <p>
     * Coordinates of covariance matrices are in {@code x, y, z} order.
     *
     * @param points      points of the path, in order. At least 2 are required.
     * @param covariances 3x3 covariances of the inhomogeneous coordinates of each point, in the same order as the
     *                    points.
     * @return length of the path and its variance.
     * @throws IllegalArgumentException  if any argument or element of a list is {@code null}, if there are fewer
     *                                   than 2 points, if the number of covariances differs from the number of
     *                                   points, if a point has coordinates that are not finite (e.g. it is at
     *                                   infinity), if a covariance is not a 3x3 finite and symmetric matrix, or if
     *                                   the resulting variance is negative beyond rounding error (a covariance is not
     *                                   positive semi-definite).
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    public static DistanceUncertainty3D alongPath(
            final List<? extends Point3D> points, final List<Matrix> covariances) throws CoincidentPointsException {
        checkPoints(points);
        if (covariances == null || covariances.size() != points.size()) {
            throw new IllegalArgumentException("there must be one covariance for each point");
        }
        covariances.forEach(covariance -> checkCovariance(covariance, COORDINATES));

        final var gradient = new double[points.size() * COORDINATES];
        final var distance = computeGradient(points, gradient);

        var variance = 0.0;
        var magnitude = 0.0;
        var i = 0;
        for (final var covariance : covariances) {
            final var pointGradient = block(gradient, i);
            variance += product(pointGradient, covariance, pointGradient);
            magnitude += magnitude(pointGradient, covariance, pointGradient);
            i++;
        }
        return create(distance, variance, magnitude);
    }

    /**
     * Computes the length of the path through an ordered list of points whose errors are correlated, and its
     * variance.
     * <p>
     * Coordinates of the joint covariance are in {@code x1, y1, z1, x2, y2, z2, ..., xN, yN, zN} order, where
     * {@code N} is the number of points.
     *
     * @param points          points of the path, in order. At least 2 are required.
     * @param jointCovariance 3Nx3N covariance of the inhomogeneous coordinates of all the points.
     * @return length of the path and its variance.
     * @throws IllegalArgumentException  if any argument or element of the list is {@code null}, if there are fewer
     *                                   than 2 points, if a point has coordinates that are not finite (e.g. it is at
     *                                   infinity), if the joint covariance is not a 3Nx3N finite and symmetric
     *                                   matrix, or if the resulting variance is negative beyond rounding error (the
     *                                   joint covariance is not positive semi-definite).
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    public static DistanceUncertainty3D alongPath(
            final List<? extends Point3D> points, final Matrix jointCovariance) throws CoincidentPointsException {
        checkPoints(points);
        checkCovariance(jointCovariance, points.size() * COORDINATES);

        final var gradient = new double[points.size() * COORDINATES];
        final var distance = computeGradient(points, gradient);

        return create(distance, product(gradient, jointCovariance, gradient),
                magnitude(gradient, jointCovariance, gradient));
    }

    /**
     * Gets the distance between two points, or the length of the path.
     *
     * @return distance between two points, or length of the path.
     */
    public double getDistance() {
        return distance;
    }

    /**
     * Gets the variance of the distance.
     *
     * @return variance of the distance, which is zero or positive.
     */
    public double getVariance() {
        return variance;
    }

    /**
     * Gets the standard deviation of the distance.
     *
     * @return square root of the variance of the distance.
     */
    public double getStandardDeviation() {
        return Math.sqrt(variance);
    }

    /**
     * Checks that a path has enough points.
     *
     * @param points points of the path.
     * @throws IllegalArgumentException if the list is {@code null} or has fewer than 2 points.
     */
    private static void checkPoints(final List<? extends Point3D> points) {
        if (points == null || points.size() < MIN_POINTS) {
            throw new IllegalArgumentException("at least 2 points are required");
        }
    }

    /**
     * Checks that a matrix is square with the expected size and that all its elements are finite.
     *
     * @param matrix matrix to be checked.
     * @param size   expected number of rows and columns.
     * @return largest absolute value of the elements of the matrix.
     * @throws IllegalArgumentException if the matrix is {@code null}, has a different size or has elements that are
     *                                  not finite.
     */
    private static double checkMatrix(final Matrix matrix, final int size) {
        if (matrix == null || matrix.getRows() != size || matrix.getColumns() != size) {
            throw new IllegalArgumentException("matrix must be " + size + "x" + size);
        }

        var max = 0.0;
        for (var i = 0; i < size * size; i++) {
            final var value = matrix.getElementAtIndex(i);
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("matrix elements must be finite");
            }
            max = Math.max(max, Math.abs(value));
        }
        return max;
    }

    /**
     * Checks that a covariance matrix has the expected size, is finite and is symmetric.
     *
     * @param covariance covariance matrix to be checked.
     * @param size       expected number of rows and columns.
     * @throws IllegalArgumentException if the matrix is {@code null}, has a different size, has elements that are not
     *                                  finite or is not symmetric.
     */
    private static void checkCovariance(final Matrix covariance, final int size) {
        // finiteness must be checked first, because NaN elements are considered symmetric
        final var max = checkMatrix(covariance, size);
        if (!Utils.isSymmetric(covariance, SYMMETRY_TOLERANCE * max)) {
            throw new IllegalArgumentException("covariance matrix must be symmetric");
        }
    }

    /**
     * Computes the length of a path and its gradient with respect to the coordinates of all its points.
     *
     * @param points   points of the path, at least 2.
     * @param gradient array of zeros, having 3 elements per point, where the gradient is stored.
     * @return length of the path.
     * @throws IllegalArgumentException  if a point is {@code null} or has coordinates that are not finite.
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    private static double computeGradient(final List<? extends Point3D> points, final double[] gradient)
            throws CoincidentPointsException {
        // all points are checked before looking for coincident ones
        final var coordinates = new double[gradient.length];
        var offset = 0;
        for (final var point : points) {
            if (point == null) {
                throw new IllegalArgumentException("points cannot be null");
            }
            coordinates[offset] = point.getInhomX();
            coordinates[offset + 1] = point.getInhomY();
            coordinates[offset + 2] = point.getInhomZ();
            offset += COORDINATES;
        }
        if (!Arrays.stream(coordinates).allMatch(Double::isFinite)) {
            throw new IllegalArgumentException("point coordinates must be finite");
        }

        var length = 0.0;
        for (var start = 0; start < coordinates.length - COORDINATES; start += COORDINATES) {
            final var end = start + COORDINATES;
            // hypot avoids underflow, so that only equal points have zero distance
            final var distance = Math.hypot(
                    Math.hypot(coordinates[end] - coordinates[start], coordinates[end + 1] - coordinates[start + 1]),
                    coordinates[end + 2] - coordinates[start + 2]);
            if (distance == 0.0) {
                throw new CoincidentPointsException("distance has no gradient at coincident points");
            }
            length += distance;

            for (var k = 0; k < COORDINATES; k++) {
                final var direction = (coordinates[end + k] - coordinates[start + k]) / distance;
                gradient[start + k] -= direction;
                gradient[end + k] += direction;
            }
        }
        return length;
    }

    /**
     * Gets the part of a gradient that refers to a point.
     *
     * @param gradient gradient with respect to the coordinates of all points.
     * @param index    position of the point.
     * @return gradient with respect to the coordinates of the point.
     */
    private static double[] block(final double[] gradient, final int index) {
        return Arrays.copyOfRange(gradient, index * COORDINATES, (index + 1) * COORDINATES);
    }

    /**
     * Computes the product {@code a' M b}.
     *
     * @param a      left vector.
     * @param matrix matrix having as many rows as elements in {@code a} and as many columns as elements in {@code b}.
     * @param b      right vector.
     * @return result of the product.
     */
    private static double product(final double[] a, final Matrix matrix, final double[] b) {
        try {
            return Matrix.newFromArray(a, false)
                    .multiplyAndReturnNew(matrix)
                    .multiplyAndReturnNew(Matrix.newFromArray(b))
                    .getElementAtIndex(0);
        } catch (final WrongSizeException e) {
            // never happens, because sizes of matrices have already been checked
            throw new IllegalStateException(e);
        }
    }

    /**
     * Computes the sum of the absolute values of the products {@code a_i M_ij b_j}, which determines the size of the
     * rounding error of {@code a' M b}.
     *
     * @param a      left vector.
     * @param matrix matrix having as many rows as elements in {@code a} and as many columns as elements in {@code b}.
     * @param b      right vector.
     * @return sum of the absolute values of the products.
     */
    private static double magnitude(final double[] a, final Matrix matrix, final double[] b) {
        var sum = 0.0;
        for (var i = 0; i < a.length; i++) {
            for (var j = 0; j < b.length; j++) {
                sum += Math.abs(a[i] * matrix.getElementAt(i, j) * b[j]);
            }
        }
        return sum;
    }

    /**
     * Creates the result, removing negative variances due to rounding errors.
     *
     * @param distance  distance between two points, or length of a path.
     * @param variance  computed variance.
     * @param magnitude sum of the absolute values of the products added to compute the variance.
     * @return the result.
     * @throws IllegalArgumentException if the variance is negative beyond rounding error.
     */
    private static DistanceUncertainty3D create(
            final double distance, final double variance, final double magnitude) {
        if (variance < -NEGATIVE_VARIANCE_TOLERANCE * magnitude) {
            throw new IllegalArgumentException(
                    "variance is negative: covariances are not positive semi-definite");
        }
        return new DistanceUncertainty3D(distance, Math.max(variance, 0.0));
    }
}
