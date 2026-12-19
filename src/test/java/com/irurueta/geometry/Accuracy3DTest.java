/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.*;
import com.irurueta.statistics.ChiSqDist;
import com.irurueta.statistics.MaxIterationsExceededException;
import com.irurueta.statistics.NormalDist;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Arrays;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class Accuracy3DTest {

    private static final double MIN_ANGLE_DEGREES = 0.0;
    private static final double MAX_ANGLE_DEGREES = 90.0;
    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double MIN_RANDOM_VALUE = -10.0;
    private static final double MAX_RANDOM_VALUE = 10.0;

    private static final int TIMES = 50;

    private static final long SEED = 987654321L;
    private static final int SAMPLES = 100000;
    private static final double STANDARD_ERRORS = 4.0;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws AlgebraException, GeometryException, MaxIterationsExceededException {
        for (var t = 0; t < TIMES; t++) {
            // empty constructor
            var accuracy = new Accuracy3D();

            // check default values
            assertNull(accuracy.getCovarianceMatrix());
            assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(0.7385, accuracy.getConfidence(), 1e-3);
            assertEquals(ChiSqDist.cdf(4.0, 3), accuracy.getConfidence(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy(), 0.0);
            assertEquals(3, accuracy.getNumberOfDimensions());

            // constructor with covariance matrix
            final var randomizer = new UniformRandomizer();
            final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
            var previous = 0.0;
            for (var i = Ellipsoid.DIMENSIONS - 1; i >= 0; i--) {
                semiAxesLengths[i] = previous + randomizer.nextDouble();
                previous = semiAxesLengths[i];
            }

            final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
            for (var i = 0; i < Ellipsoid.DIMENSIONS; i++) {
                sqrSemiAxesLengths[i] = semiAxesLengths[i] * semiAxesLengths[i];
            }

            final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new MatrixRotation3D(new Quaternion(roll, pitch, yaw));

            final var ellipsoid = new Ellipsoid(Point3D.create(), semiAxesLengths, rotation);

            final var rotationMatrix = rotation.asInhomogeneousMatrix();
            final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(
                    Matrix.diagonal(sqrSemiAxesLengths).multiplyAndReturnNew(rotationMatrix));

            accuracy = new Accuracy3D(covarianceMatrix);

            // check
            assertSame(accuracy.getCovarianceMatrix(), covarianceMatrix);
            assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(0.7385, accuracy.getConfidence(), 1e-3);
            assertEquals(ChiSqDist.cdf(4.0, 3), accuracy.getConfidence(), 0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiAxesLengths[2],
                    accuracy.getSmallestAccuracy(), ABSOLUTE_ERROR);
            assertEquals(accuracy.getStandardDeviationFactor() * semiAxesLengths[0],
                    accuracy.getLargestAccuracy(), ABSOLUTE_ERROR);
            assertEquals(accuracy.getStandardDeviationFactor() * (semiAxesLengths[0] + semiAxesLengths[1]
                            + semiAxesLengths[2]) / 3.0, accuracy.getAverageAccuracy(), ABSOLUTE_ERROR);
            assertEquals(3, accuracy.getNumberOfDimensions());

            var ellipsoid2 = accuracy.toEllipsoid();
            assertEquals(ellipsoid.getCenter(), ellipsoid2.getCenter());
            assertArrayEquals(ArrayUtils.multiplyByScalarAndReturnNew(
                    ellipsoid.getSemiAxesLengths(), accuracy.getStandardDeviationFactor()),
                    ellipsoid2.getSemiAxesLengths(), ABSOLUTE_ERROR);
            assertTrue(ellipsoid.getRotation().equals(ellipsoid2.getRotation(), ABSOLUTE_ERROR));
            assertArrayEquals(ellipsoid2.getSemiAxesLengths(), ArrayUtils.multiplyByScalarAndReturnNew(semiAxesLengths,
                            accuracy.getStandardDeviationFactor()), ABSOLUTE_ERROR);
            assertTrue(ellipsoid2.getRotation().equals(rotation, ABSOLUTE_ERROR));

            // force IllegalArgumentException
            final var wrong1 = new Matrix(1, 1);
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(wrong1));

            // force NonSymmetricPositiveDefiniteMatrixException
            final var m = Matrix.diagonal(new double[]{
                    Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
            assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy3D(m));

            // constructor with confidence
            final var conf = randomizer.nextDouble(0.0, 1.0);
            accuracy = new Accuracy3D(conf);

            // check default values
            assertNull(accuracy.getCovarianceMatrix());
            assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
            assertEquals(Math.sqrt(ChiSqDist.invcdf(conf, 3)),
                    accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(accuracy.getConfidence(), conf, 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy(), 0.0);
            assertEquals(3, accuracy.getNumberOfDimensions());

            // force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(-1.0));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(2.0));

            // constructor with covariance matrix and confidence
            accuracy = new Accuracy3D(covarianceMatrix, conf);

            // check
            assertSame(accuracy.getCovarianceMatrix(), covarianceMatrix);
            assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
            assertEquals(Math.sqrt(ChiSqDist.invcdf(conf, 3)),
                    accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(accuracy.getConfidence(), conf, 0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiAxesLengths[2],
                    accuracy.getSmallestAccuracy(), ABSOLUTE_ERROR);
            assertEquals(accuracy.getStandardDeviationFactor() * semiAxesLengths[0],
                    accuracy.getLargestAccuracy(), ABSOLUTE_ERROR);
            assertEquals(accuracy.getStandardDeviationFactor() * (semiAxesLengths[0] + semiAxesLengths[1]
                            + semiAxesLengths[2]) / 3.0, accuracy.getAverageAccuracy(), ABSOLUTE_ERROR);
            assertEquals(3, accuracy.getNumberOfDimensions());

            ellipsoid2 = accuracy.toEllipsoid();
            assertEquals(ellipsoid.getCenter(), ellipsoid2.getCenter());
            assertArrayEquals(ArrayUtils.multiplyByScalarAndReturnNew(ellipsoid.getSemiAxesLengths(),
                            accuracy.getStandardDeviationFactor()), ellipsoid2.getSemiAxesLengths(), ABSOLUTE_ERROR);
            assertTrue(ellipsoid.getRotation().equals(ellipsoid2.getRotation(), ABSOLUTE_ERROR));
            assertArrayEquals(ArrayUtils.multiplyByScalarAndReturnNew(semiAxesLengths,
                            accuracy.getStandardDeviationFactor()), ellipsoid2.getSemiAxesLengths(), ABSOLUTE_ERROR);
            assertTrue(ellipsoid2.getRotation().equals(rotation, ABSOLUTE_ERROR));

            // force IllegalArgumentException
            final var wrong = new Matrix(1, 1);
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(wrong, conf));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(covarianceMatrix, -1.0));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(covarianceMatrix, 2.0));

            // force NonSymmetricPositiveDefiniteMatrixException
            assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy3D(m, conf));
        }
    }

    @Test
    void setCovarianceMatrix_whenValid_getCovarianceMatrixReturnsSameValue() throws AlgebraException {
        final var accuracy = new Accuracy3D();

        // check default value
        assertNull(accuracy.getCovarianceMatrix());

        // set new value
        final var covarianceMatrix = Matrix.identity(3, 3);
        accuracy.setCovarianceMatrix(covarianceMatrix);

        // check
        assertSame(covarianceMatrix, accuracy.getCovarianceMatrix());

        // force IllegalArgumentException
        final var wrong2 = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> accuracy.setCovarianceMatrix(wrong2));

        // force NonSymmetricPositiveDefiniteMatrixException
        final var m = Matrix.diagonal(new double[]{
                Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
        assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> accuracy.setCovarianceMatrix(m));
    }

    @Test
    void setStandardDeviationFactor_whenValid_getStandardDeviationFactorReturnsSameValue() throws MaxIterationsExceededException {
        final var accuracy = new Accuracy3D();

        // check default value
        assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var factor = randomizer.nextDouble(10.0);
        accuracy.setStandardDeviationFactor(factor);

        // check
        assertEquals(accuracy.getStandardDeviationFactor(), factor, 0.0);
        assertEquals(ChiSqDist.cdf(factor * factor, 3), accuracy.getConfidence(), 0.0);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setStandardDeviationFactor(0.0));
    }

    @Test
    void setConfidence_whenValid_getConfidenceReturnsSameValue() throws MaxIterationsExceededException {
        final var accuracy = new Accuracy3D();

        // check default value
        assertEquals(0.7385, accuracy.getConfidence(), 1e-3);
        assertEquals(ChiSqDist.cdf(4.0, 3), accuracy.getConfidence(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var conf = randomizer.nextDouble();
        accuracy.setConfidence(conf);

        // check
        assertEquals(accuracy.getConfidence(), conf, 0.0);
        assertEquals(Math.sqrt(ChiSqDist.invcdf(conf, 3)), accuracy.getStandardDeviationFactor(),
                0.0);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(2.0));
    }

    @Test
    void flattenTo2D_whenValid_returnsExpectedAccuracy2D() throws AlgebraException, GeometryException,
            MaxIterationsExceededException {
        final var randomizer = new UniformRandomizer();
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        var previous = 0.0;
        for (var i = Ellipsoid.DIMENSIONS - 1; i >= 0; i--) {
            semiAxesLengths[i] = previous + randomizer.nextDouble();
            previous = semiAxesLengths[i];
        }

        final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        for (var i = 0; i < Ellipsoid.DIMENSIONS; i++) {
            sqrSemiAxesLengths[i] = semiAxesLengths[i] * semiAxesLengths[i];
        }

        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new MatrixRotation3D(new Quaternion(roll, pitch, yaw));

        final var rotationMatrix = rotation.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(sqrSemiAxesLengths)
                .multiplyAndReturnNew(rotationMatrix.transposeAndReturnNew()));

        final var accuracy = new Accuracy3D(covarianceMatrix);

        final var flattenedAccuracy = accuracy.flattenTo2D();

        // the flattened covariance is the marginal one: the top-left 2x2 block of the 3D covariance
        assertTrue(covarianceMatrix.getSubmatrix(0, 0, 1, 1).equals(
                flattenedAccuracy.getCovarianceMatrix(), ABSOLUTE_ERROR));

        // the confidence is kept, and the factor comes from 2 degrees of freedom
        assertEquals(accuracy.getConfidence(), flattenedAccuracy.getConfidence(), 0.0);
        assertEquals(Math.sqrt(ChiSqDist.invcdf(accuracy.getConfidence(), 2)),
                flattenedAccuracy.getStandardDeviationFactor(), ABSOLUTE_ERROR);
        assertTrue(flattenedAccuracy.getStandardDeviationFactor() < accuracy.getStandardDeviationFactor());

        final var ellipse = accuracy.intersectWithPlane();
        final var flattenedEllipse = flattenedAccuracy.toEllipse();

        // the intersection with the xy plane is the conditional distribution on z, whose covariance is
        // never larger than the marginal one, hence once both are scaled by the same factor the
        // flattened ellipse contains the intersected one
        final var ratio = flattenedAccuracy.getStandardDeviationFactor() / accuracy.getStandardDeviationFactor();
        assertTrue(flattenedEllipse.getSemiMajorAxis() >= ratio * ellipse.getSemiMajorAxis() - ABSOLUTE_ERROR);
        assertTrue(flattenedEllipse.getSemiMinorAxis() >= ratio * ellipse.getSemiMinorAxis() - ABSOLUTE_ERROR);

        assertEquals(ellipse.getCenter(), Point2D.create());
        assertEquals(flattenedEllipse.getCenter(), Point2D.create());
    }

    @Test
    void setConfidence_whenNinetyFivePercent_returnsClosedFormFactor() {
        final var accuracy = new Accuracy3D();

        accuracy.setConfidence(0.95);

        // k is the root of erf(k / sqrt(2)) - sqrt(2 / pi) * k * exp(-k^2 / 2) = 0.95
        final var k = accuracy.getStandardDeviationFactor();
        assertEquals(2.795, k, 1e-3);
        assertEquals(0.95, erf(k / Math.sqrt(2.0)) - Math.sqrt(2.0 / Math.PI) * k * Math.exp(-0.5 * k * k), 1e-6);
        assertEquals(0.95, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenOne_returnsInfiniteFactor() {
        final var accuracy = new Accuracy3D();

        accuracy.setConfidence(1.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy.getConfidence(), 0.0);

        final var accuracy2 = new Accuracy3D(1.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy2.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy2.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenZeroOrNaN_throwsIllegalArgumentException() {
        final var accuracy = new Accuracy3D();
        final var factor = accuracy.getStandardDeviationFactor();
        final var confidence = accuracy.getConfidence();

        // a confidence of 0 would result in a degenerate factor of 0, which is rejected as a factor too
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(0.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(0.0));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy3D(Double.NaN));

        // values are left unchanged
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(confidence, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setStandardDeviationFactor_whenNaN_throwsIllegalArgumentException() {
        final var accuracy = new Accuracy3D();
        final var factor = accuracy.getStandardDeviationFactor();
        final var confidence = accuracy.getConfidence();

        assertThrows(IllegalArgumentException.class, () -> accuracy.setStandardDeviationFactor(Double.NaN));

        // values are left unchanged
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(confidence, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setStandardDeviationFactor_whenInfinite_setsFullConfidence() {
        final var accuracy = new Accuracy3D();

        accuracy.setStandardDeviationFactor(Double.POSITIVE_INFINITY);

        assertEquals(Double.POSITIVE_INFINITY, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy.getConfidence(), 0.0);
    }

    @Test
    void toEllipsoid_whenSamplingGaussian_shareInsideMatchesConfidence() throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var a = randomFactor(random);

        final var accuracy = new Accuracy3D(covarianceOf(a), 0.95);
        final var ellipsoid = accuracy.toEllipsoid();

        final var rotation = ellipsoid.getRotation().asInhomogeneousMatrix();
        final var semiAxes = ellipsoid.getSemiAxesLengths();

        var inside = 0;
        for (var n = 0; n < SAMPLES; n++) {
            final var x = sample(random, a);

            // coordinates in the reference system of the ellipsoid axes: R' * x
            var r = 0.0;
            for (var i = 0; i < 3; i++) {
                var u = 0.0;
                for (var j = 0; j < 3; j++) {
                    u += rotation.getElementAt(j, i) * x[j];
                }
                r += u * u / (semiAxes[i] * semiAxes[i]);
            }
            if (r <= 1.0) {
                inside++;
            }
        }

        final var confidence = accuracy.getConfidence();
        final var share = (double) inside / SAMPLES;
        final var standardError = Math.sqrt(confidence * (1.0 - confidence) / SAMPLES);
        assertEquals(confidence, share, STANDARD_ERRORS * standardError);
    }

    @Test
    void flattenTo2D_whenCorrelatedWithZ_shareInsideMatchesConfidence() throws AlgebraException,
            GeometryException {
        final var random = new Random(SEED);
        // a strong correlation between z and x, y: the flattened ellipse must still hold the confidence
        final var a = randomFactor(random);
        a[0][2] = 1.0;
        a[1][2] = -1.0;

        final var accuracy = new Accuracy3D(covarianceOf(a), 0.9);
        final var flattenedAccuracy = accuracy.flattenTo2D();
        final var ellipse = flattenedAccuracy.toEllipse();

        assertEquals(0.9, flattenedAccuracy.getConfidence(), 0.0);

        final var angle = ellipse.getRotationAngle();
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        final var semiMajorAxis = ellipse.getSemiMajorAxis();
        final var semiMinorAxis = ellipse.getSemiMinorAxis();

        var inside = 0;
        for (var n = 0; n < SAMPLES; n++) {
            final var x = sample(random, a);

            // projection to xy plane, in the reference system of the ellipse axes
            final var u = cos * x[0] + sin * x[1];
            final var v = -sin * x[0] + cos * x[1];
            final var r = u * u / (semiMajorAxis * semiMajorAxis) + v * v / (semiMinorAxis * semiMinorAxis);
            if (r <= 1.0) {
                inside++;
            }
        }

        final var confidence = accuracy.getConfidence();
        final var share = (double) inside / SAMPLES;
        final var standardError = Math.sqrt(confidence * (1.0 - confidence) / SAMPLES);
        assertEquals(confidence, share, STANDARD_ERRORS * standardError);
    }

    @Test
    void intersectWithPlane_whenSphere_returnsExpectedAccuracy2D() throws AlgebraException, GeometryException {
        final var randomizer = new UniformRandomizer();
        final var radius = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        Arrays.fill(sqrSemiAxesLengths, radius * radius);

        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new MatrixRotation3D(new Quaternion(roll, pitch, yaw));

        final var rotationMatrix = rotation.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(sqrSemiAxesLengths)
                .multiplyAndReturnNew(rotationMatrix));

        final var accuracy = new Accuracy3D(covarianceMatrix);

        final var ellipse = accuracy.intersectWithPlane();

        // check
        assertEquals(Point2D.create(), ellipse.getCenter());
        assertEquals(radius * accuracy.getStandardDeviationFactor(), ellipse.getSemiMajorAxis(),
                ABSOLUTE_ERROR);
        assertEquals(radius * accuracy.getStandardDeviationFactor(), ellipse.getSemiMinorAxis(),
                ABSOLUTE_ERROR);
    }

    @Test
    void intersectWithPlane_whenEllipsoid_returnsExpectedAccuracy2D() throws AlgebraException, GeometryException {
        final var randomizer = new UniformRandomizer();
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        var previous = 0.0;
        for (var i = Ellipsoid.DIMENSIONS - 1; i >= 0; i--) {
            semiAxesLengths[i] = previous + randomizer.nextDouble();
            previous = semiAxesLengths[i];
        }

        final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        for (var i = 0; i < Ellipsoid.DIMENSIONS; i++) {
            sqrSemiAxesLengths[i] = semiAxesLengths[i] * semiAxesLengths[i];
        }

        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new MatrixRotation3D(new Quaternion(roll, pitch, yaw));

        final var rotationMatrix = rotation.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(sqrSemiAxesLengths)
                .multiplyAndReturnNew(rotationMatrix));

        final var accuracy = new Accuracy3D(covarianceMatrix);
        accuracy.setStandardDeviationFactor(1.0);

        final var ellipse = accuracy.intersectWithPlane();

        // check
        assertEquals(ellipse.getCenter(), Point2D.create());
        assertTrue(ellipse.getSemiMajorAxis() <= semiAxesLengths[0]
                && ellipse.getSemiMajorAxis() >= semiAxesLengths[2]);
        assertTrue(ellipse.getSemiMinorAxis() <= semiAxesLengths[0]
                && ellipse.getSemiMinorAxis() >= semiAxesLengths[2]);
        assertTrue(ellipse.getSemiMajorAxis() >= ellipse.getSemiMinorAxis());
    }

    @Test
    void intersectWithPlane_whenEllipsoidRotatedOnlyAroundZAxis_returnsExpectedAccuracy2D() throws AlgebraException, GeometryException {
        final var randomizer = new UniformRandomizer();
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        var previous = 0.0;
        for (var i = Ellipsoid.DIMENSIONS - 1; i >= 0; i--) {
            semiAxesLengths[i] = previous + randomizer.nextDouble();
            previous = semiAxesLengths[i];
        }

        final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        for (var i = 0; i < Ellipsoid.DIMENSIONS; i++) {
            sqrSemiAxesLengths[i] = semiAxesLengths[i] * semiAxesLengths[i];
        }

        final var angle = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var axis = new double[]{0.0, 0.0, 1.0};
        final var rotation = new AxisRotation3D(axis, angle);

        final var rotationMatrix = rotation.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(sqrSemiAxesLengths)
                .multiplyAndReturnNew(rotationMatrix));

        final var accuracy = new Accuracy3D(covarianceMatrix);
        accuracy.setStandardDeviationFactor(1.0);

        final var ellipse = accuracy.intersectWithPlane();

        // check
        assertEquals(ellipse.getCenter(), Point2D.create());
        assertEquals(semiAxesLengths[0], ellipse.getSemiMajorAxis(), ABSOLUTE_ERROR);
        assertEquals(semiAxesLengths[1], ellipse.getSemiMinorAxis(), ABSOLUTE_ERROR);

        // because ellipses are symmetric, there is a rotation ambiguity
        assertTrue(Math.abs(ellipse.getRotationAngle() - angle) <= ABSOLUTE_ERROR ||
                Math.abs(Math.abs(ellipse.getRotationAngle() - angle) - Math.PI) <= ABSOLUTE_ERROR);
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws WrongSizeException, NonSymmetricPositiveDefiniteMatrixException, IOException,
            ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        var previous = 0.0;
        for (var i = Ellipsoid.DIMENSIONS - 1; i >= 0; i--) {
            semiAxesLengths[i] = previous + randomizer.nextDouble();
            previous = semiAxesLengths[i];
        }

        final var sqrSemiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        for (var i = 0; i < Ellipsoid.DIMENSIONS; i++) {
            sqrSemiAxesLengths[i] = semiAxesLengths[i] * semiAxesLengths[i];
        }

        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new MatrixRotation3D(new Quaternion(roll, pitch, yaw));

        final var rotationMatrix = rotation.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(sqrSemiAxesLengths)
                .multiplyAndReturnNew(rotationMatrix));
        final var conf = randomizer.nextDouble(0.0, 1.0);

        final var accuracy1 = new Accuracy3D(covarianceMatrix, conf);

        // check
        assertSame(covarianceMatrix, accuracy1.getCovarianceMatrix());
        assertTrue(accuracy1.getStandardDeviationFactor() > 0.0);
        assertEquals(conf, accuracy1.getConfidence(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(accuracy1);
        final var accuracy2 = SerializationHelper.<Accuracy3D>deserialize(bytes);

        // check
        assertEquals(accuracy1.getCovarianceMatrix(), accuracy2.getCovarianceMatrix());
        assertEquals(accuracy1.getStandardDeviationFactor(), accuracy2.getStandardDeviationFactor(), 0.0);
        assertEquals(accuracy1.getConfidence(), accuracy2.getConfidence(), 0.0);
    }

    /**
     * Checks that copy, copyFrom, copyTo and the copy constructor give equal and independent instances.
     */
    @Test
    void copy_whenCovarianceIsSet_returnsEqualIndependentInstances() throws AlgebraException {
        final var source = new Accuracy3D(covarianceOf(new double[][]{{1.0, 0.2, 0.1}, {0.0, 2.0, 0.3}, {0.0, 0.0, 3.0}}), 0.7);

        final var viaCopy = source.copy();
        final var viaConstructor = new Accuracy3D(source);
        final var viaCopyFrom = new Accuracy3D();
        viaCopyFrom.copyFrom(source);
        final var viaCopyTo = new Accuracy3D();
        source.copyTo(viaCopyTo);

        for (final var other : new Accuracy3D[]{viaCopy, viaConstructor, viaCopyFrom, viaCopyTo}) {
            assertNotSame(source, other);
            assertEquals(source.getCovarianceMatrix(), other.getCovarianceMatrix());
            assertNotSame(source.getCovarianceMatrix(), other.getCovarianceMatrix());
            assertEquals(source.getStandardDeviationFactor(), other.getStandardDeviationFactor(), 0.0);
            assertEquals(source.getConfidence(), other.getConfidence(), 0.0);
            assertEquals(source.getSmallestAccuracy(), other.getSmallestAccuracy(), 0.0);
            assertEquals(source.getLargestAccuracy(), other.getLargestAccuracy(), 0.0);
            assertEquals(source.getAverageAccuracy(), other.getAverageAccuracy(), 0.0);
            assertNotSame(source.sqrtSingularValues, other.sqrtSingularValues);
            assertArrayEquals(source.sqrtSingularValues, other.sqrtSingularValues, 0.0);
            assertNotSame(source.u, other.u);
            assertEquals(source.u, other.u);
        }

        // independence in both directions
        source.setConfidence(0.5);
        assertEquals(0.7, viaCopy.getConfidence(), 1e-9);
        viaCopy.getCovarianceMatrix().setElementAt(0, 0, 100.0);
        assertNotEquals(100.0, source.getCovarianceMatrix().getElementAt(0, 0));
    }

    /**
     * Checks that instances without covariance are copied, keeping it null, and replace previous state.
     */
    @Test
    void copyFrom_whenSourceHasNoCovariance_keepsCovarianceNull() throws AlgebraException {
        final var source = new Accuracy3D(0.6);
        final var destination = new Accuracy3D(covarianceOf(new double[][]{{1.0, 0.2, 0.1}, {0.0, 2.0, 0.3}, {0.0, 0.0, 3.0}}));
        final var previousCovariance = destination.getCovarianceMatrix();
        final var previousCopy = new Matrix(previousCovariance);

        destination.copyFrom(source);

        assertNull(destination.getCovarianceMatrix());
        assertNull(destination.sqrtSingularValues);
        assertNull(destination.u);
        assertEquals(source.getConfidence(), destination.getConfidence(), 0.0);
        assertEquals(source.getStandardDeviationFactor(), destination.getStandardDeviationFactor(), 0.0);
        assertEquals(source.getSmallestAccuracy(), destination.getSmallestAccuracy(), 0.0);
        assertEquals(previousCopy, previousCovariance);

        final var copy = source.copy();
        assertNull(copy.getCovarianceMatrix());
        assertEquals(source.getConfidence(), copy.getConfidence(), 0.0);
    }

    /**
     * Checks that copying an instance of a different concrete class fails leaving the destination unmodified.
     */
    @Test
    void copyFrom_whenDifferentConcreteClass_throwsIllegalArgumentException() throws AlgebraException {
        final var destination = new Accuracy3D(covarianceOf(new double[][]{{1.0, 0.2, 0.1}, {0.0, 2.0, 0.3}, {0.0, 0.0, 3.0}}), 0.7);
        final var other = new Accuracy2D(Matrix.diagonal(new double[]{1.0, 2.0}), 0.3);
        final var expected = new Matrix(destination.getCovarianceMatrix());

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));
        assertThrows(IllegalArgumentException.class, () -> other.copyTo(destination));

        assertEquals(expected, destination.getCovarianceMatrix());
        assertEquals(0.7, destination.getConfidence(), 0.0);
    }

    /**
     * Checks that null arguments throw and that copying into itself has no effect.
     */
    @Test
    void copyFrom_whenNullOrSelf_throwsNullPointerExceptionOrKeepsState() throws AlgebraException {
        final var accuracy = new Accuracy3D(covarianceOf(new double[][]{{1.0, 0.2, 0.1}, {0.0, 2.0, 0.3}, {0.0, 0.0, 3.0}}), 0.7);
        final var expected = new Matrix(accuracy.getCovarianceMatrix());
        final var expectedValues = accuracy.sqrtSingularValues.clone();

        assertThrows(NullPointerException.class, () -> accuracy.copyFrom(null));
        assertThrows(NullPointerException.class, () -> accuracy.copyTo(null));
        assertThrows(NullPointerException.class, () -> new Accuracy3D((Accuracy3D) null));

        accuracy.copyFrom(accuracy);
        accuracy.copyTo(accuracy);

        assertEquals(expected, accuracy.getCovarianceMatrix());
        assertArrayEquals(expectedValues, accuracy.sqrtSingularValues, 0.0);
        assertEquals(0.7, accuracy.getConfidence(), 0.0);
    }

    private static double[][] randomFactor(final Random random) {
        final var a = new double[3][3];
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                a[i][j] = (i == j ? 1.5 : 0.0) + random.nextDouble() - 0.5;
            }
        }
        return a;
    }

    private static Matrix covarianceOf(final double[][] a) throws AlgebraException {
        final var m = new Matrix(3, 3);
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                m.setElementAt(i, j, a[i][j]);
            }
        }
        return m.multiplyAndReturnNew(m.transposeAndReturnNew());
    }

    // x = A * z, with z ~ N(0, I), is distributed as N(0, A * A')
    private static double[] sample(final Random random, final double[][] a) {
        final var z = new double[]{random.nextGaussian(), random.nextGaussian(), random.nextGaussian()};
        final var x = new double[3];
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                x[i] += a[i][j] * z[j];
            }
        }
        return x;
    }

    private static double erf(final double x) {
        // erf(x) = 2 * Phi(x * sqrt(2)) - 1
        return 2.0 * NormalDist.cdf(x * Math.sqrt(2.0), 0.0, 1.0) - 1.0;
    }
}
