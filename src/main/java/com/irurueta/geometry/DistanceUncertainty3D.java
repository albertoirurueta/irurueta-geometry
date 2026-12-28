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
     *                                   error (a covariance is not positive semi-definite), or if the result is
     *                                   not finite because the provided values are too large.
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

        final var sums = new double[2];
        addProduct(gradient1, covariance1, gradient1, 1.0, sums);
        addProduct(gradient2, covariance2, gradient2, 1.0, sums);
        return create(distance, sums);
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
     *                                   is not positive semi-definite), or if the result is
     *                                   not finite because the provided values are too large.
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

        final var sums = new double[2];
        addProduct(gradient1, covariance1, gradient1, 1.0, sums);
        addProduct(gradient2, covariance2, gradient2, 1.0, sums);
        addProduct(gradient1, crossCovariance, gradient2, 2.0, sums);
        return create(distance, sums);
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
     *                                   positive semi-definite), or if the result is
     *                                   not finite because the provided values are too large.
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

        final var sums = new double[2];
        var i = 0;
        for (final var covariance : covariances) {
            final var pointGradient = block(gradient, i);
            addProduct(pointGradient, covariance, pointGradient, 1.0, sums);
            i++;
        }
        return create(distance, sums);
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
     *                                   joint covariance is not positive semi-definite), or if the result is
     *                                   not finite because the provided values are too large.
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    public static DistanceUncertainty3D alongPath(
            final List<? extends Point3D> points, final Matrix jointCovariance) throws CoincidentPointsException {
        checkPoints(points);
        checkCovariance(jointCovariance, points.size() * COORDINATES);

        final var gradient = new double[points.size() * COORDINATES];
        final var distance = computeGradient(points, gradient);

        final var sums = new double[2];
        addProduct(gradient, jointCovariance, gradient, 1.0, sums);
        return create(distance, sums);
    }

    /**
     * Gets the distance between two points, or the length of the path.
     * <p>
     * It can differ from {@link Point3D#distanceTo(Point3D)} by rounding errors, because it is computed so that
     * very close points that are not equal never have a distance of zero.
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
     * Adds the product {@code factor * a' M b} to the first element of provided sums, and the sum of the absolute
     * values of its terms {@code factor * a_i M_ij b_j}, which determines the size of its rounding error, to the
     * second one.
     * <p>
     * The product is computed term by term rather than with {@link Matrix} products, because the absolute values of
     * the terms are needed too, and both sums are obtained in a single pass without creating objects.
     *
     * @param a      left vector.
     * @param matrix matrix having as many rows as elements in {@code a} and as many columns as elements in {@code b}.
     * @param b      right vector.
     * @param factor factor of the product.
     * @param sums   array of length 2 where the product and the sum of the absolute values of its terms are added.
     */
    private static void addProduct(
            final double[] a, final Matrix matrix, final double[] b, final double factor, final double[] sums) {
        for (var i = 0; i < a.length; i++) {
            for (var j = 0; j < b.length; j++) {
                final var term = factor * a[i] * matrix.getElementAt(i, j) * b[j];
                sums[0] += term;
                sums[1] += Math.abs(term);
            }
        }
    }

    /**
     * Creates the result, removing negative variances due to rounding errors.
     *
     * @param distance distance between two points, or length of a path.
     * @param sums     computed variance, and sum of the absolute values of the terms added to compute it.
     * @return the result.
     * @throws IllegalArgumentException if the distance or the variance is not finite, or if the variance is negative
     *                                  beyond rounding error.
     */
    private static DistanceUncertainty3D create(final double distance, final double[] sums) {
        // the sum of absolute values is not finite whenever the variance is not
        if (!Double.isFinite(distance) || !Double.isFinite(sums[1])) {
            throw new IllegalArgumentException("distance or variance is not finite: values are too large");
        }
        if (sums[0] < -NEGATIVE_VARIANCE_TOLERANCE * sums[1]) {
            throw new IllegalArgumentException(
                    "variance is negative: covariances are not positive semi-definite");
        }
        return new DistanceUncertainty3D(distance, Math.max(sums[0], 0.0));
    }
}
