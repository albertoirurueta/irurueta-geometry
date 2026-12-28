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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.MultivariateGaussianRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link DistanceUncertainty3D}.
 */
class DistanceUncertainty3DTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 170L;

    /**
     * Number of random configurations checked by Monte Carlo tests.
     */
    private static final int CONFIGURATIONS = 5;

    /**
     * Number of samples of each Monte Carlo simulation.
     */
    private static final int SAMPLES = 100000;

    /**
     * Relative tolerance of Monte Carlo tests.
     */
    private static final double RELATIVE_TOLERANCE = 0.05;

    /**
     * Number of points of the paths checked by Monte Carlo tests.
     */
    private static final int PATH_POINTS = 5;

    /**
     * Maximum absolute value of random coordinates.
     */
    private static final double MAX_COORDINATE = 10.0;

    /**
     * Minimum distance between consecutive random points.
     */
    private static final double MIN_DISTANCE = 2.0;

    /**
     * Scale of the standard deviations of random errors relative to the minimum distance.
     */
    private static final double RELATIVE_SIGMA = 0.005;

    /**
     * Error of exact comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Number of coordinates of a point.
     */
    private static final int DIMS = 3;

    /**
     * Checks the variance of the distance between points with independent errors against sampled distances.
     */
    @Test
    void between_whenPointsAreIndependent_returnsVarianceOfSampledDistances()
            throws AlgebraException, GeometryException,
            InvalidCovarianceMatrixException {
        final var random = new Random(SEED);
        for (var t = 0; t < CONFIGURATIONS; t++) {
            final var points = randomPoints(random, 2);
            final var sigma = RELATIVE_SIGMA * MIN_DISTANCE;
            final var covariance1 = randomCovariance(random, sigma);
            final var covariance2 = randomCovariance(random, sigma);

            final var result = DistanceUncertainty3D.between(
                    points.get(0), covariance1, points.get(1), covariance2);

            final var joint = blockDiagonal(List.of(covariance1, covariance2));
            assertEquals(points.get(0).distanceTo(points.get(1)), result.getDistance(), ABSOLUTE_ERROR);
            final var sampled = sampledVariance(random, points, joint);
            assertEquals(sampled, result.getVariance(), RELATIVE_TOLERANCE * sampled);
        }
    }

    /**
     * Checks the variance of the distance between points with correlated errors against sampled distances.
     */
    @Test
    void between_whenCrossCovarianceIsGiven_returnsVarianceOfSampledDistances()
            throws AlgebraException, GeometryException,
            InvalidCovarianceMatrixException {
        final var random = new Random(SEED);
        for (var t = 0; t < CONFIGURATIONS; t++) {
            final var points = randomPoints(random, 2);
            final var sign = t % 2 == 0 ? 1.0 : -1.0;
            final var joint = correlatedCovariance(random, new double[]{1.0, sign}, RELATIVE_SIGMA * MIN_DISTANCE);
            final var covariance1 = joint.getSubmatrix(0, 0, 2, 2);
            final var covariance2 = joint.getSubmatrix(3, 3, 5, 5);
            final var cross = joint.getSubmatrix(0, 3, 2, 5);

            final var result = DistanceUncertainty3D.between(
                    points.get(0), covariance1, points.get(1), covariance2, cross);

            final var independent = DistanceUncertainty3D.between(
                    points.get(0), covariance1, points.get(1), covariance2);
            assertTrue(Math.abs(independent.getVariance() - result.getVariance())
                    > RELATIVE_TOLERANCE * result.getVariance());
            final var sampled = sampledVariance(random, points, joint);
            assertEquals(sampled, result.getVariance(), RELATIVE_TOLERANCE * sampled);
        }
    }

    /**
     * Checks the variance of the length of a path of independent points against sampled lengths.
     */
    @Test
    void alongPath_whenPointsAreIndependent_returnsVarianceOfSampledDistances()
            throws AlgebraException, GeometryException,
            InvalidCovarianceMatrixException {
        final var random = new Random(SEED);
        for (var t = 0; t < CONFIGURATIONS; t++) {
            final var points = randomPoints(random, PATH_POINTS);
            final var covariances = new ArrayList<Matrix>();
            for (var i = 0; i < PATH_POINTS; i++) {
                covariances.add(randomCovariance(random, RELATIVE_SIGMA * MIN_DISTANCE));
            }

            final var result = DistanceUncertainty3D.alongPath(points, covariances);

            assertEquals(length(points), result.getDistance(), ABSOLUTE_ERROR);
            final var sampled = sampledVariance(random, points, blockDiagonal(covariances));
            assertEquals(sampled, result.getVariance(), RELATIVE_TOLERANCE * sampled);
        }
    }

    /**
     * Checks the variance of the length of a path of correlated points against sampled lengths.
     */
    @Test
    void alongPath_whenPointsAreCorrelated_returnsVarianceOfSampledDistances()
            throws AlgebraException, GeometryException,
            InvalidCovarianceMatrixException {
        final var random = new Random(SEED);
        for (var t = 0; t < CONFIGURATIONS; t++) {
            final var points = randomPoints(random, PATH_POINTS);
            final var signs = new double[PATH_POINTS];
            Arrays.fill(signs, 1.0);
            final var joint = correlatedCovariance(random, signs, RELATIVE_SIGMA * MIN_DISTANCE);

            final var result = DistanceUncertainty3D.alongPath(points, joint);

            final var covariances = new ArrayList<Matrix>();
            for (var i = 0; i < PATH_POINTS; i++) {
                final var first = i * DIMS;
                covariances.add(joint.getSubmatrix(first, first, first + 2, first + 2));
            }
            final var independent = DistanceUncertainty3D.alongPath(points, covariances);
            assertTrue(Math.abs(independent.getVariance() - result.getVariance())
                    > RELATIVE_TOLERANCE * result.getVariance());
            final var sampled = sampledVariance(random, points, joint);
            assertEquals(sampled, result.getVariance(), RELATIVE_TOLERANCE * sampled);
        }
    }

    /**
     * Checks a pair along one axis, whose result can be computed by hand.
     */
    @Test
    void between_whenPointsAreAlongOneAxis_returnsHandComputedResult()
            throws AlgebraException, GeometryException {
        final var result = DistanceUncertainty3D.between(
                new InhomogeneousPoint3D(1.0, 1.0, 1.0), Matrix.diagonal(new double[]{4.0, 100.0, 100.0}),
                new InhomogeneousPoint3D(3.0, 1.0, 1.0), Matrix.diagonal(new double[]{9.0, 100.0, 100.0}));

        assertEquals(2.0, result.getDistance(), 0.0);
        assertEquals(13.0, result.getVariance(), ABSOLUTE_ERROR);
        assertEquals(Math.sqrt(13.0), result.getStandardDeviation(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a cross-covariance is equivalent to the joint covariance, and that transposing it does not change
     * the result of a pair, since both gradients are opposite.
     */
    @Test
    void between_whenCrossCovarianceIsNotSymmetric_equalsJointCovariance()
            throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var points = randomPoints(random, 2);
        final var joint = randomSymmetric(random, 2 * DIMS, 1.0);
        final var covariance1 = joint.getSubmatrix(0, 0, 2, 2);
        final var covariance2 = joint.getSubmatrix(3, 3, 5, 5);
        final var cross = joint.getSubmatrix(0, 3, 2, 5);

        final var result = DistanceUncertainty3D.between(
                points.get(0), covariance1, points.get(1), covariance2, cross);

        final var expected = DistanceUncertainty3D.alongPath(points, joint);
        assertEquals(expected.getDistance(), result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
        final var transposed = DistanceUncertainty3D.between(
                points.get(0), covariance1, points.get(1), covariance2, cross.transposeAndReturnNew());
        assertEquals(result.getVariance(), transposed.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the blocks of the joint covariance are taken in the documented order.
     */
    @Test
    void alongPath_whenCrossBlockIsTransposed_returnsDifferentVariance()
            throws AlgebraException, GeometryException {
        final var points = List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), new InhomogeneousPoint3D(1.0, 1.0, 0.0));
        final var joint = Matrix.identity(3 * DIMS, 3 * DIMS);
        // x error of the first point is correlated with y error of the last one
        joint.setElementAt(0, 7, 0.5);
        joint.setElementAt(7, 0, 0.5);
        final var transposed = Matrix.identity(3 * DIMS, 3 * DIMS);
        transposed.setElementAt(1, 6, 0.5);
        transposed.setElementAt(6, 1, 0.5);

        final var result = DistanceUncertainty3D.alongPath(points, joint);

        // gradients are (-1, 0, 0), (1, -1, 0) and (0, 1, 0)
        assertEquals(3.0, result.getVariance(), ABSOLUTE_ERROR);
        assertEquals(4.0, DistanceUncertainty3D.alongPath(points, transposed).getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a zero cross-covariance has no effect.
     */
    @Test
    void between_whenCrossCovarianceIsZero_equalsIndependentResult()
            throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var points = randomPoints(random, 2);
        final var covariance1 = randomCovariance(random, 1.0);
        final var covariance2 = randomCovariance(random, 1.0);

        final var result = DistanceUncertainty3D.between(
                points.get(0), covariance1, points.get(1), covariance2, new Matrix(DIMS, DIMS));

        final var expected = DistanceUncertainty3D.between(points.get(0), covariance1, points.get(1), covariance2);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that an independent path is equivalent to a block diagonal joint covariance.
     */
    @Test
    void alongPath_whenPointsAreIndependent_equalsBlockDiagonalJointCovariance()
            throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var points = randomPoints(random, 3);
        final var covariances = List.of(randomCovariance(random, 1.0), randomCovariance(random, 1.0),
                randomCovariance(random, 1.0));

        final var result = DistanceUncertainty3D.alongPath(points, covariances);

        final var expected = DistanceUncertainty3D.alongPath(points, blockDiagonal(covariances));
        assertEquals(expected.getDistance(), result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a path of 2 points is equivalent to the pair.
     */
    @Test
    void alongPath_whenPathHasTwoPoints_equalsPair() throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var points = randomPoints(random, 2);
        final var covariance1 = randomCovariance(random, 1.0);
        final var covariance2 = randomCovariance(random, 1.0);

        final var result = DistanceUncertainty3D.alongPath(points, List.of(covariance1, covariance2));

        final var expected = DistanceUncertainty3D.between(points.get(0), covariance1, points.get(1), covariance2);
        assertEquals(expected.getDistance(), result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that an error common to both points cancels out.
     */
    @Test
    void between_whenErrorIsCommonToBothPoints_returnsZeroVariance()
            throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        for (var t = 0; t < CONFIGURATIONS; t++) {
            final var points = randomPoints(random, 2);
            final var covariance = randomCovariance(random, 1.0);

            final var result = DistanceUncertainty3D.between(
                    points.get(0), covariance, points.get(1), covariance, covariance);

            assertEquals(0.0, result.getVariance(), ABSOLUTE_ERROR);
            assertEquals(0.0, result.getStandardDeviation(), Math.sqrt(ABSOLUTE_ERROR));
        }
    }

    /**
     * Checks that a variance that is negative only because of rounding becomes zero.
     */
    @Test
    void between_whenVarianceIsNegativeWithinRoundingError_returnsZeroVariance()
            throws AlgebraException, GeometryException {
        final var identity = Matrix.identity(DIMS, DIMS);

        final var result = DistanceUncertainty3D.between(
                new InhomogeneousPoint3D(0.0, 0.0, 0.0), identity,
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), identity,
                identity.multiplyByScalarAndReturnNew(1.0 + 1e-12));

        assertEquals(0.0, result.getVariance(), 0.0);
        assertEquals(0.0, result.getStandardDeviation(), 0.0);
    }

    /**
     * Checks that homogeneous and inhomogeneous points give the same result.
     */
    @Test
    void between_whenPointsAreHomogeneous_returnsSameResultAsInhomogeneous()
            throws AlgebraException, GeometryException {
        final var covariance = Matrix.identity(DIMS, DIMS);

        final var result = DistanceUncertainty3D.between(
                new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0), covariance,
                new HomogeneousPoint3D(-12.0, -18.0, -36.0, -3.0), covariance);

        final var expected = DistanceUncertainty3D.between(
                new InhomogeneousPoint3D(1.0, 2.0, 3.0), covariance,
                new InhomogeneousPoint3D(4.0, 6.0, 12.0), covariance);
        assertEquals(expected.getDistance(), result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that closed paths are accepted.
     */
    @Test
    void alongPath_whenPathIsClosed_returnsPerimeter() throws AlgebraException, GeometryException {
        final var points = List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), new InhomogeneousPoint3D(1.0, 1.0, 0.0),
                new InhomogeneousPoint3D(0.0, 1.0, 0.0), new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        final var identity = Matrix.identity(DIMS, DIMS);

        final var result = DistanceUncertainty3D.alongPath(
                points, List.of(identity, identity, identity, identity, identity));

        assertEquals(4.0, result.getDistance(), ABSOLUTE_ERROR);
        // squared norms of the gradients are 1, 2, 2, 2 and 1
        assertEquals(8.0, result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that inputs are not modified.
     */
    @Test
    void alongPath_whenComputed_doesNotModifyInputs() throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var point1 = new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0);
        final var point2 = new InhomogeneousPoint3D(4.0, 5.0, 6.0);
        final var covariance = randomCovariance(random, 1.0);
        final var copy = new Matrix(covariance);
        final var joint = blockDiagonal(List.of(covariance, covariance));
        final var jointCopy = new Matrix(joint);
        final var points = List.of(point1, point2);

        DistanceUncertainty3D.alongPath(points, List.of(covariance, covariance));
        DistanceUncertainty3D.alongPath(points, joint);

        assertEquals(copy, covariance);
        assertEquals(jointCopy, joint);
        assertArrayEquals(new double[]{2.0, 4.0, 6.0, 2.0},
                new double[]{point1.getHomX(), point1.getHomY(), point1.getHomZ(), point1.getHomW()}, 0.0);
        assertArrayEquals(new double[]{4.0, 5.0, 6.0},
                new double[]{point2.getInhomX(), point2.getInhomY(), point2.getInhomZ()}, 0.0);
    }

    /**
     * Checks that results can be serialized and deserialized.
     */
    @Test
    void serializeAndDeserialize_whenResult_preservesValues()
            throws AlgebraException, GeometryException, IOException, ClassNotFoundException {
        final var identity = Matrix.identity(DIMS, DIMS);
        final var result = DistanceUncertainty3D.between(
                new InhomogeneousPoint3D(0.0, 0.0, 0.0), identity,
                new InhomogeneousPoint3D(1.0, 2.0, 3.0), identity);

        final var bytes = SerializationHelper.serialize(result);
        final var deserialized = SerializationHelper.<DistanceUncertainty3D>deserialize(bytes);

        assertEquals(result.getDistance(), deserialized.getDistance(), 0.0);
        assertEquals(result.getVariance(), deserialized.getVariance(), 0.0);
    }

    /**
     * Checks that covariances of wrong size are rejected.
     */
    @Test
    void factories_whenCovarianceHasWrongSize_throwsIllegalArgumentException() throws AlgebraException {
        assertCovarianceRejected(Matrix.identity(2, 2));
        assertCovarianceRejected(new Matrix(DIMS, 2));
        assertCovarianceRejected(new Matrix(2, DIMS));
        assertCovarianceRejected(null);
    }

    /**
     * Checks that covariances having elements that are not finite are rejected.
     */
    @Test
    void factories_whenCovarianceIsNotFinite_throwsIllegalArgumentException() throws AlgebraException {
        for (final var value : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            final var covariance = Matrix.identity(DIMS, DIMS);
            covariance.setElementAt(1, 1, value);
            assertCovarianceRejected(covariance);
        }
    }

    /**
     * Checks that covariances that are not symmetric are rejected.
     */
    @Test
    void factories_whenCovarianceIsNotSymmetric_throwsIllegalArgumentException() throws AlgebraException {
        final var covariance = Matrix.identity(DIMS, DIMS);
        covariance.setElementAt(0, 1, 0.5);

        assertCovarianceRejected(covariance);
    }

    /**
     * Checks that a tiny covariance that is clearly not symmetric is rejected.
     */
    @Test
    void factories_whenTinyCovarianceIsNotSymmetric_throwsIllegalArgumentException() throws AlgebraException {
        final var covariance = Matrix.diagonal(new double[]{1e-14, 1e-14, 1e-14});
        covariance.setElementAt(0, 1, 5e-15);

        assertCovarianceRejected(covariance);
    }

    /**
     * Checks that a large covariance with an asymmetry due to rounding is accepted.
     */
    @Test
    void between_whenLargeCovarianceHasRoundingAsymmetry_returnsResult()
            throws AlgebraException, GeometryException {
        final var covariance = Matrix.diagonal(new double[]{1e8, 1e8, 1e8});
        covariance.setElementAt(0, 1, 1e7);
        covariance.setElementAt(1, 0, 1e7 + 1e-4);

        final var result = DistanceUncertainty3D.between(
                new InhomogeneousPoint3D(0.0, 0.0, 0.0), covariance,
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), covariance);

        assertEquals(2e8, result.getVariance(), 1e-3);
    }

    /**
     * Checks that invalid joint covariances are rejected.
     */
    @Test
    void alongPath_whenJointCovarianceIsInvalid_throwsIllegalArgumentException() throws AlgebraException {
        final var points = List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0));
        final var size = 2 * DIMS;
        final var notFinite = Matrix.identity(size, size);
        notFinite.setElementAt(4, 4, Double.NaN);
        final var infinite = Matrix.identity(size, size);
        infinite.setElementAt(4, 4, Double.POSITIVE_INFINITY);
        final var notSymmetric = Matrix.identity(size, size);
        notSymmetric.setElementAt(0, 5, 0.5);

        for (final var joint : Arrays.asList(null, Matrix.identity(DIMS, DIMS), new Matrix(size, DIMS),
                Matrix.identity(3 * DIMS, 3 * DIMS), notFinite, infinite, notSymmetric)) {
            assertThrows(IllegalArgumentException.class, () -> DistanceUncertainty3D.alongPath(points, joint));
        }
    }

    /**
     * Checks that invalid cross-covariances are rejected.
     */
    @Test
    void between_whenCrossCovarianceIsInvalid_throwsIllegalArgumentException() throws AlgebraException {
        final var point1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var point2 = new InhomogeneousPoint3D(1.0, 0.0, 0.0);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var notFinite = new Matrix(DIMS, DIMS);
        notFinite.setElementAt(0, 1, Double.NaN);
        final var infinite = new Matrix(DIMS, DIMS);
        infinite.setElementAt(0, 1, Double.NEGATIVE_INFINITY);

        for (final var cross : Arrays.asList(null, Matrix.identity(2, 2), new Matrix(DIMS, 2), notFinite,
                infinite)) {
            assertThrows(IllegalArgumentException.class,
                    () -> DistanceUncertainty3D.between(point1, identity, point2, identity, cross));
        }
    }

    /**
     * Checks that covariances giving a clearly negative variance are rejected.
     */
    @Test
    void factories_whenVarianceIsNegative_throwsIllegalArgumentException() throws AlgebraException {
        final var point1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var point2 = new InhomogeneousPoint3D(1.0, 0.0, 0.0);
        final var points = List.of(point1, point2);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var negative = identity.multiplyByScalarAndReturnNew(-1.0);
        final var cross = identity.multiplyByScalarAndReturnNew(2.0);

        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, negative, point2, negative));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, identity, point2, identity, cross));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, List.of(negative, negative)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, Matrix.identity(2 * DIMS, 2 * DIMS)
                        .multiplyByScalarAndReturnNew(-1.0)));
    }

    /**
     * Checks that finite values that are too large to give a finite distance or variance are rejected.
     */
    @Test
    void factories_whenResultIsNotFinite_throwsIllegalArgumentException() throws AlgebraException {
        final var point1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var point2 = new InhomogeneousPoint3D(1.0, 0.0, 0.0);
        final var far1 = new InhomogeneousPoint3D(-1e308, 0.0, 0.0);
        final var far2 = new InhomogeneousPoint3D(1e308, 0.0, 0.0);
        final var near = List.of(point1, point2);
        final var far = List.of(far1, far2);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var joint = Matrix.identity(2 * DIMS, 2 * DIMS);
        final var cross = new Matrix(DIMS, DIMS);
        final var huge = identity.multiplyByScalarAndReturnNew(1.5e308);
        final var hugeJoint = joint.multiplyByScalarAndReturnNew(1.5e308);

        // distance overflows
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(far1, identity, far2, identity));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(far1, identity, far2, identity, cross));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(far, List.of(identity, identity)));
        assertThrows(IllegalArgumentException.class, () -> DistanceUncertainty3D.alongPath(far, joint));

        // variance overflows
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, huge, point2, huge));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, huge, point2, huge, cross));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(near, List.of(huge, huge)));
        assertThrows(IllegalArgumentException.class, () -> DistanceUncertainty3D.alongPath(near, hugeJoint));
    }

    /**
     * Checks that paths having fewer than 2 points are rejected.
     */
    @Test
    void alongPath_whenFewerThanTwoPoints_throwsIllegalArgumentException() throws AlgebraException {
        final var identity = Matrix.identity(DIMS, DIMS);
        final var onePoint = List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        final var noPoints = List.<Point3D>of();

        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(noPoints, List.of()));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(onePoint, List.of(identity)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(noPoints, identity));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(onePoint, identity));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(null, List.of(identity)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(null, identity));
    }

    /**
     * Checks that the number of covariances must match the number of points.
     */
    @Test
    void alongPath_whenNumberOfCovariancesDiffers_throwsIllegalArgumentException() throws AlgebraException {
        final var identity = Matrix.identity(DIMS, DIMS);
        final var points = List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0));
        final List<Matrix> nullCovariances = null;

        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, List.of(identity)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, List.of(identity, identity, identity)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, nullCovariances));
    }

    /**
     * Checks that missing points and points whose coordinates are not finite are rejected.
     */
    @Test
    void factories_whenPointIsNullOrNotFinite_throwsIllegalArgumentException() throws AlgebraException {
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var cross = new Matrix(DIMS, DIMS);
        final var joint = Matrix.identity(2 * DIMS, 2 * DIMS);

        for (final var invalid : Arrays.asList(null, new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(Double.NaN, 0.0, 0.0),
                new InhomogeneousPoint3D(0.0, 0.0, Double.POSITIVE_INFINITY))) {
            final var points = Arrays.asList(point, invalid);
            assertThrows(IllegalArgumentException.class,
                    () -> DistanceUncertainty3D.between(point, identity, invalid, identity));
            assertThrows(IllegalArgumentException.class,
                    () -> DistanceUncertainty3D.between(invalid, identity, point, identity, cross));
            assertThrows(IllegalArgumentException.class,
                    () -> DistanceUncertainty3D.alongPath(points, List.of(identity, identity)));
            assertThrows(IllegalArgumentException.class,
                    () -> DistanceUncertainty3D.alongPath(points, joint));
        }
    }

    /**
     * Checks that invalid arguments are reported before coincident points.
     */
    @Test
    void alongPath_whenPointsCoincideAndOneIsNotFinite_throwsIllegalArgumentException() throws AlgebraException {
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var points = List.of(point, point, new InhomogeneousPoint3D(Double.NaN, 0.0, 0.0));
        final var joint = Matrix.identity(3 * DIMS, 3 * DIMS);

        assertThrows(IllegalArgumentException.class, () -> DistanceUncertainty3D.alongPath(points, joint));
    }

    /**
     * Checks that all factories reject coincident points.
     */
    @Test
    void factories_whenPointsCoincide_throwsCoincidentPointsException() throws AlgebraException {
        final var point = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var other = new InhomogeneousPoint3D(4.0, 5.0, 6.0);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var cross = new Matrix(DIMS, DIMS);
        final var joint = Matrix.identity(3 * DIMS, 3 * DIMS);

        for (final var equal : List.of(new InhomogeneousPoint3D(1.0, 2.0, 3.0),
                new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0))) {
            final var points = List.of(other, point, equal);
            assertThrows(CoincidentPointsException.class,
                    () -> DistanceUncertainty3D.between(point, identity, equal, identity));
            assertThrows(CoincidentPointsException.class,
                    () -> DistanceUncertainty3D.between(equal, identity, point, identity, cross));
            assertThrows(CoincidentPointsException.class,
                    () -> DistanceUncertainty3D.alongPath(points, List.of(identity, identity, identity)));
            assertThrows(CoincidentPointsException.class,
                    () -> DistanceUncertainty3D.alongPath(points, joint));
        }
    }

    /**
     * Checks that equal points that are not consecutive are accepted.
     */
    @Test
    void alongPath_whenEqualPointsAreNotConsecutive_returnsResult() throws AlgebraException, GeometryException {
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var points = List.of(point, new InhomogeneousPoint3D(1.0, 0.0, 0.0), point);
        final var identity = Matrix.identity(DIMS, DIMS);

        final var result = DistanceUncertainty3D.alongPath(points, List.of(identity, identity, identity));

        assertEquals(2.0, result.getDistance(), 0.0);
        assertEquals(6.0, result.getVariance(), ABSOLUTE_ERROR);
        assertEquals(2.0, DistanceUncertainty3D.alongPath(points, Matrix.identity(3 * DIMS, 3 * DIMS))
                .getDistance(), 0.0);
    }

    /**
     * Checks that all factories taking a covariance per point reject the provided one in any position.
     *
     * @param covariance invalid covariance.
     * @throws AlgebraException never.
     */
    private static void assertCovarianceRejected(final Matrix covariance) throws AlgebraException {
        final var point1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var point2 = new InhomogeneousPoint3D(1.0, 0.0, 0.0);
        final var points = List.of(point1, point2);
        final var identity = Matrix.identity(DIMS, DIMS);
        final var cross = new Matrix(DIMS, DIMS);

        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, covariance, point2, identity));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, identity, point2, covariance));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, covariance, point2, identity, cross));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.between(point1, identity, point2, covariance, cross));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, Arrays.asList(covariance, identity)));
        assertThrows(IllegalArgumentException.class,
                () -> DistanceUncertainty3D.alongPath(points, Arrays.asList(identity, covariance)));
    }

    /**
     * Creates random points whose consecutive distances are not too small.
     *
     * @param random random generator.
     * @param number number of points.
     * @return random points.
     */
    private static List<Point3D> randomPoints(final Random random, final int number) {
        final var points = new ArrayList<Point3D>();
        while (points.size() < number) {
            final var point = new InhomogeneousPoint3D(random.nextDouble(-MAX_COORDINATE, MAX_COORDINATE),
                    random.nextDouble(-MAX_COORDINATE, MAX_COORDINATE),
                    random.nextDouble(-MAX_COORDINATE, MAX_COORDINATE));
            if (points.isEmpty() || points.getLast().distanceTo(point) >= MIN_DISTANCE) {
                points.add(point);
            }
        }
        return points;
    }

    /**
     * Creates a random matrix with elements between -1 and 1.
     *
     * @param random  random generator.
     * @param rows    number of rows.
     * @param columns number of columns.
     * @return random matrix.
     * @throws AlgebraException never.
     */
    private static Matrix randomMatrix(final Random random, final int rows, final int columns)
            throws AlgebraException {
        final var matrix = new Matrix(rows, columns);
        for (var i = 0; i < rows * columns; i++) {
            matrix.setElementAtIndex(i, random.nextDouble(-1.0, 1.0));
        }
        return matrix;
    }

    /**
     * Creates a random positive definite matrix {@code sigma^2 * (A A' + 0.1 I)}.
     *
     * @param random random generator.
     * @param size   number of rows and columns.
     * @param sigma  scale of standard deviations.
     * @return random covariance.
     * @throws AlgebraException never.
     */
    private static Matrix randomSymmetric(final Random random, final int size, final double sigma)
            throws AlgebraException {
        final var a = randomMatrix(random, size, size);
        final var result = a.multiplyAndReturnNew(a.transposeAndReturnNew());
        result.add(Matrix.identity(size, size).multiplyByScalarAndReturnNew(0.1));
        result.multiplyByScalar(sigma * sigma);
        result.symmetrize();
        return result;
    }

    /**
     * Creates a random covariance of one point.
     *
     * @param random random generator.
     * @param sigma  scale of standard deviations.
     * @return random covariance.
     * @throws AlgebraException never.
     */
    private static Matrix randomCovariance(final Random random, final double sigma) throws AlgebraException {
        return randomSymmetric(random, DIMS, sigma);
    }

    /**
     * Creates a random joint covariance of several points having a large error that is shared among them.
     *
     * @param random random generator.
     * @param signs  sign of the shared error in each point.
     * @param sigma  scale of standard deviations.
     * @return random joint covariance.
     * @throws AlgebraException never.
     */
    private static Matrix correlatedCovariance(final Random random, final double[] signs, final double sigma)
            throws AlgebraException {
        final var size = signs.length * DIMS;
        final var shared = Matrix.identity(DIMS, DIMS);
        shared.add(randomMatrix(random, DIMS, DIMS).multiplyByScalarAndReturnNew(0.2));
        final var factor = new Matrix(size, DIMS);
        for (var i = 0; i < signs.length; i++) {
            factor.setSubmatrix(i * DIMS, 0, i * DIMS + 2, 2, shared.multiplyByScalarAndReturnNew(signs[i]));
        }
        final var independent = randomMatrix(random, size, size).multiplyByScalarAndReturnNew(0.2);

        final var result = factor.multiplyAndReturnNew(factor.transposeAndReturnNew());
        result.add(independent.multiplyAndReturnNew(independent.transposeAndReturnNew()));
        result.add(Matrix.identity(size, size).multiplyByScalarAndReturnNew(0.01));
        result.multiplyByScalar(sigma * sigma);
        result.symmetrize();
        return result;
    }

    /**
     * Creates the joint covariance of independent points.
     *
     * @param covariances covariance of each point.
     * @return block diagonal joint covariance.
     * @throws AlgebraException never.
     */
    private static Matrix blockDiagonal(final List<Matrix> covariances) throws AlgebraException {
        final var size = covariances.size() * DIMS;
        final var result = new Matrix(size, size);
        var first = 0;
        for (final var covariance : covariances) {
            result.setSubmatrix(first, first, first + 2, first + 2, covariance);
            first += DIMS;
        }
        return result;
    }

    /**
     * Computes the length of a path.
     *
     * @param points points of the path.
     * @return length of the path.
     */
    private static double length(final List<Point3D> points) {
        var result = 0.0;
        for (var i = 1; i < points.size(); i++) {
            result += points.get(i - 1).distanceTo(points.get(i));
        }
        return result;
    }

    /**
     * Computes the variance of the length of a path by sampling the errors of its points.
     *
     * @param random random generator.
     * @param points points of the path.
     * @param joint  joint covariance of the points.
     * @return sample variance of the length.
     * @throws AlgebraException                 if sizes are wrong.
     * @throws InvalidCovarianceMatrixException if the covariance is not valid.
     */
    private static double sampledVariance(final Random random, final List<Point3D> points, final Matrix joint)
            throws AlgebraException, InvalidCovarianceMatrixException {
        final var mean = new double[points.size() * DIMS];
        for (var i = 0; i < points.size(); i++) {
            mean[i * DIMS] = points.get(i).getInhomX();
            mean[i * DIMS + 1] = points.get(i).getInhomY();
            mean[i * DIMS + 2] = points.get(i).getInhomZ();
        }
        final var randomizer = new MultivariateGaussianRandomizer(random, mean, joint);

        final var sample = new double[mean.length];
        var average = 0.0;
        var sumOfSquares = 0.0;
        for (var n = 1; n <= SAMPLES; n++) {
            randomizer.next(sample);
            var value = 0.0;
            for (var i = DIMS; i < sample.length; i += DIMS) {
                final var x = sample[i] - sample[i - 3];
                final var y = sample[i + 1] - sample[i - 2];
                final var z = sample[i + 2] - sample[i - 1];
                value += Math.sqrt(x * x + y * y + z * z);
            }
            // Welford's online algorithm
            final var delta = value - average;
            average += delta / n;
            sumOfSquares += delta * (value - average);
        }
        return sumOfSquares / (SAMPLES - 1);
    }
}
