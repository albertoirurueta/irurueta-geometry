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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.statistics.ChiSqDist;
import com.irurueta.statistics.MaxIterationsExceededException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class Accuracy2DTest {

    private static final double MIN_ANGLE_DEGREES = -90.0;
    private static final double MAX_ANGLE_DEGREES = 90.0;
    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final long SEED = 123456789L;
    private static final int SAMPLES = 100000;
    private static final double STANDARD_ERRORS = 4.0;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws AlgebraException, GeometryException, MaxIterationsExceededException {
        // empty constructor
        var accuracy = new Accuracy2D();

        // check default values
        assertNull(accuracy.getCovarianceMatrix());
        assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(0.8647, accuracy.getConfidence(), 1e-3);
        assertEquals(ChiSqDist.cdf(4.0, 2), accuracy.getConfidence(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy(), 0.0);
        assertEquals(2, accuracy.getNumberOfDimensions());


        // constructor with covariance matrix
        final var randomizer = new UniformRandomizer();
        final var semiMinorAxis = randomizer.nextDouble();
        final var semiMajorAxis = semiMinorAxis + randomizer.nextDouble();
        final var rotationAngle = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var ellipse = new Ellipse(Point2D.create(), semiMajorAxis, semiMinorAxis, rotationAngle);

        final var rotation2D = new Rotation2D(rotationAngle);
        final var rotationMatrix = rotation2D.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(new double[]{
                semiMajorAxis * semiMajorAxis, semiMinorAxis * semiMinorAxis}).multiplyAndReturnNew(rotationMatrix));

        accuracy = new Accuracy2D(covarianceMatrix);

        // check
        assertSame(accuracy.getCovarianceMatrix(), covarianceMatrix);
        assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(0.8647, accuracy.getConfidence(), 1e-3);
        assertEquals(ChiSqDist.cdf(4.0, 2), accuracy.getConfidence(), 0.0);
        assertEquals(accuracy.getStandardDeviationFactor() * semiMinorAxis, accuracy.getSmallestAccuracy(),
                ABSOLUTE_ERROR);
        assertEquals(accuracy.getStandardDeviationFactor() * semiMajorAxis, accuracy.getLargestAccuracy(),
                ABSOLUTE_ERROR);
        assertEquals(0.5 * (accuracy.getSmallestAccuracy() + accuracy.getLargestAccuracy()),
                accuracy.getAverageAccuracy(), ABSOLUTE_ERROR);
        assertEquals(2, accuracy.getNumberOfDimensions());

        var ellipse2 = accuracy.toEllipse();
        assertEquals(ellipse.getCenter(), ellipse2.getCenter());
        assertEquals(ellipse.getRotationAngle(), ellipse2.getRotationAngle(), ABSOLUTE_ERROR);
        assertEquals(semiMajorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMajorAxis(),
                ABSOLUTE_ERROR);
        assertEquals(semiMinorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMinorAxis(),
                ABSOLUTE_ERROR);
        assertEquals(rotationAngle, ellipse2.getRotationAngle(), ABSOLUTE_ERROR);

        // force IllegalArgumentException
        final var wrong1 = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(wrong1));

        // force NonSymmetricPositiveDefiniteMatrixException
        final var m = Matrix.diagonal(new double[]{Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
        assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy2D(m));

        // constructor with confidence
        final var conf = randomizer.nextDouble(0.0, 1.0);
        accuracy = new Accuracy2D(conf);

        // check default values
        assertNull(accuracy.getCovarianceMatrix());
        assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
        assertEquals(Math.sqrt(ChiSqDist.invcdf(conf, 2)), accuracy.getStandardDeviationFactor(),
                0.0);
        assertEquals(accuracy.getConfidence(), conf, 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy(), 0.0);
        assertEquals(2, accuracy.getNumberOfDimensions());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(-1.0));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(2.0));

        // constructor with covariance matrix and confidence
        accuracy = new Accuracy2D(covarianceMatrix, conf);

        // check
        assertSame(covarianceMatrix, accuracy.getCovarianceMatrix());
        assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
        assertEquals(accuracy.getStandardDeviationFactor(), Math.sqrt(ChiSqDist.invcdf(conf, 2)),
                0.0);
        assertEquals(accuracy.getConfidence(), conf, 0.0);
        assertEquals(accuracy.getStandardDeviationFactor() * semiMinorAxis, accuracy.getSmallestAccuracy(),
                ABSOLUTE_ERROR);
        assertEquals(accuracy.getStandardDeviationFactor() * semiMajorAxis, accuracy.getLargestAccuracy(),
                ABSOLUTE_ERROR);
        assertEquals(0.5 * (accuracy.getSmallestAccuracy() + accuracy.getLargestAccuracy()),
                accuracy.getAverageAccuracy(), ABSOLUTE_ERROR);
        assertEquals(2, accuracy.getNumberOfDimensions());

        ellipse2 = accuracy.toEllipse();
        assertEquals(ellipse.getCenter(), ellipse2.getCenter());
        assertEquals(ellipse.getRotationAngle(), ellipse2.getRotationAngle(), ABSOLUTE_ERROR);
        assertEquals(semiMajorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMajorAxis(),
                ABSOLUTE_ERROR);
        assertEquals(semiMinorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMinorAxis(),
                ABSOLUTE_ERROR);
        assertEquals(rotationAngle, ellipse2.getRotationAngle(), ABSOLUTE_ERROR);

        // force IllegalArgumentException
        final var wrong2 = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(wrong2, conf));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(covarianceMatrix, -1.0));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(covarianceMatrix, 2.0));

        // force NonSymmetricPositiveDefiniteMatrixException
        assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy2D(m, conf));
    }

    @Test
    void setCovarianceMatrix_whenValid_getCovarianceMatrixReturnsSameValue() throws AlgebraException {
        final var accuracy = new Accuracy2D();

        // check default value
        assertNull(accuracy.getCovarianceMatrix());

        // set new value
        final var covarianceMatrix = Matrix.identity(2, 2);
        accuracy.setCovarianceMatrix(covarianceMatrix);

        // check
        assertSame(covarianceMatrix, accuracy.getCovarianceMatrix());

        // force IllegalArgumentException
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> accuracy.setCovarianceMatrix(m));

        // force NonSymmetricPositiveDefiniteMatrixException
        final var m2 = Matrix.diagonal(new double[]{Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
        assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> accuracy.setCovarianceMatrix(m2));
    }

    @Test
    void setStandardDeviationFactor_whenValid_getStandardDeviationFactorReturnsSameValue() throws MaxIterationsExceededException {
        final var accuracy = new Accuracy2D();

        // check default value
        assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var factor = randomizer.nextDouble(10.0);
        accuracy.setStandardDeviationFactor(factor);

        // check
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(ChiSqDist.cdf(factor * factor, 2), accuracy.getConfidence(), 0.0);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setStandardDeviationFactor(0.0));
    }

    @Test
    void setConfidence_whenValid_getConfidenceReturnsSameValue() throws MaxIterationsExceededException {
        final var accuracy = new Accuracy2D();

        // check default value
        assertEquals(0.8647, accuracy.getConfidence(), 1e-3);
        assertEquals(ChiSqDist.cdf(4.0, 2), accuracy.getConfidence(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var conf = randomizer.nextDouble();
        accuracy.setConfidence(conf);

        // check
        assertEquals(accuracy.getConfidence(), conf, 0.0);
        assertEquals(Math.sqrt(ChiSqDist.invcdf(conf, 2)), accuracy.getStandardDeviationFactor(),
                0.0);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(2.0));
    }

    @Test
    void setConfidence_whenNinetyFivePercent_returnsClosedFormFactor() {
        final var accuracy = new Accuracy2D();

        accuracy.setConfidence(0.95);

        // for 2 degrees of freedom, F(x) = 1 - exp(-x / 2), hence k = sqrt(-2 ln(1 - confidence))
        assertEquals(Math.sqrt(-2.0 * Math.log(0.05)), accuracy.getStandardDeviationFactor(), 1e-6);
        assertEquals(2.448, accuracy.getStandardDeviationFactor(), 1e-3);
        assertEquals(0.95, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenOne_returnsInfiniteFactor() {
        final var accuracy = new Accuracy2D();

        accuracy.setConfidence(1.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy.getConfidence(), 0.0);

        final var accuracy2 = new Accuracy2D(1.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy2.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy2.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenZeroOrNaN_throwsIllegalArgumentException() {
        final var accuracy = new Accuracy2D();
        final var factor = accuracy.getStandardDeviationFactor();
        final var confidence = accuracy.getConfidence();

        // a confidence of 0 would result in a degenerate factor of 0, which is rejected as a factor too
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(0.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(0.0));
        assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(Double.NaN));

        // values are left unchanged
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(confidence, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setStandardDeviationFactor_whenNaN_throwsIllegalArgumentException() {
        final var accuracy = new Accuracy2D();
        final var factor = accuracy.getStandardDeviationFactor();
        final var confidence = accuracy.getConfidence();

        assertThrows(IllegalArgumentException.class, () -> accuracy.setStandardDeviationFactor(Double.NaN));

        // values are left unchanged
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(confidence, accuracy.getConfidence(), 0.0);
    }

    @Test
    void setStandardDeviationFactor_whenInfinite_setsFullConfidence() {
        final var accuracy = new Accuracy2D();

        accuracy.setStandardDeviationFactor(Double.POSITIVE_INFINITY);

        assertEquals(Double.POSITIVE_INFINITY, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(1.0, accuracy.getConfidence(), 0.0);
    }

    @Test
    void toEllipse_whenSamplingGaussian_shareInsideMatchesConfidence() throws AlgebraException, GeometryException {
        final var random = new Random(SEED);
        final var a = new double[2][2];
        for (var i = 0; i < 2; i++) {
            for (var j = 0; j < 2; j++) {
                a[i][j] = (i == j ? 1.5 : 0.0) + random.nextDouble() - 0.5;
            }
        }

        final var covariance = covarianceOf(a);
        final var accuracy = new Accuracy2D(covariance, 0.95);
        final var ellipse = accuracy.toEllipse();

        final var angle = ellipse.getRotationAngle();
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        final var semiMajorAxis = ellipse.getSemiMajorAxis();
        final var semiMinorAxis = ellipse.getSemiMinorAxis();

        var inside = 0;
        for (var n = 0; n < SAMPLES; n++) {
            // x = A * z, with z ~ N(0, I), is distributed as N(0, A * A')
            final var z0 = random.nextGaussian();
            final var z1 = random.nextGaussian();
            final var x = a[0][0] * z0 + a[0][1] * z1;
            final var y = a[1][0] * z0 + a[1][1] * z1;

            // coordinates in the reference system of the ellipse axes
            final var u = cos * x + sin * y;
            final var v = -sin * x + cos * y;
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
    void serialize_whenDeserialized_returnsEqualInstance() throws WrongSizeException, NonSymmetricPositiveDefiniteMatrixException, IOException,
            ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var semiMinorAxis = randomizer.nextDouble();
        final var semiMajorAxis = semiMinorAxis + randomizer.nextDouble();
        final var rotationAngle = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation2D = new Rotation2D(rotationAngle);
        final var rotationMatrix = rotation2D.asInhomogeneousMatrix();
        final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(new double[]{
                        semiMajorAxis * semiMajorAxis,
                        semiMinorAxis * semiMinorAxis}).
                        multiplyAndReturnNew(rotationMatrix));
        final var conf = randomizer.nextDouble(0.0, 1.0);

        final var accuracy1 = new Accuracy2D(covarianceMatrix, conf);

        // check
        assertSame(accuracy1.getCovarianceMatrix(), covarianceMatrix);
        assertTrue(accuracy1.getStandardDeviationFactor() > 0.0);
        assertEquals(accuracy1.getConfidence(), conf, 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(accuracy1);
        final var accuracy2 = SerializationHelper.<Accuracy2D>deserialize(bytes);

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
        final var source = new Accuracy2D(covarianceOf(new double[][]{{1.0, 0.2}, {0.0, 2.0}}), 0.7);

        final var viaCopy = source.copy();
        final var viaConstructor = new Accuracy2D(source);
        final var viaCopyFrom = new Accuracy2D();
        viaCopyFrom.copyFrom(source);
        final var viaCopyTo = new Accuracy2D();
        source.copyTo(viaCopyTo);

        for (final var other : new Accuracy2D[]{viaCopy, viaConstructor, viaCopyFrom, viaCopyTo}) {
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
        final var source = new Accuracy2D(0.6);
        final var destination = new Accuracy2D(covarianceOf(new double[][]{{1.0, 0.2}, {0.0, 2.0}}));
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
        final var destination = new Accuracy2D(covarianceOf(new double[][]{{1.0, 0.2}, {0.0, 2.0}}), 0.7);
        final var other = new Accuracy3D(covarianceOf(new double[][]{{1.0, 0.2, 0.1}, {0.0, 2.0, 0.3}, {0.0, 0.0, 3.0}}), 0.3);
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
        final var accuracy = new Accuracy2D(covarianceOf(new double[][]{{1.0, 0.2}, {0.0, 2.0}}), 0.7);
        final var expected = new Matrix(accuracy.getCovarianceMatrix());
        final var expectedValues = accuracy.sqrtSingularValues.clone();

        assertThrows(NullPointerException.class, () -> accuracy.copyFrom(null));
        assertThrows(NullPointerException.class, () -> accuracy.copyTo(null));
        assertThrows(NullPointerException.class, () -> new Accuracy2D((Accuracy2D) null));

        accuracy.copyFrom(accuracy);
        accuracy.copyTo(accuracy);

        assertEquals(expected, accuracy.getCovarianceMatrix());
        assertArrayEquals(expectedValues, accuracy.sqrtSingularValues, 0.0);
        assertEquals(0.7, accuracy.getConfidence(), 0.0);
    }

    private static Matrix covarianceOf(final double[][] a) throws AlgebraException {
        final var m = new Matrix(a.length, a.length);
        for (var i = 0; i < a.length; i++) {
            for (var j = 0; j < a.length; j++) {
                m.setElementAt(i, j, a[i][j]);
            }
        }
        return m.multiplyAndReturnNew(m.transposeAndReturnNew());
    }
}
