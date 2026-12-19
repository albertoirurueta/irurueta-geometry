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

import com.irurueta.algebra.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.io.IOException;
import java.util.Arrays;
import java.util.Random;
import java.util.function.DoubleUnaryOperator;

import static org.junit.jupiter.api.Assertions.*;

class ConicTest {

    private static final double MIN_RANDOM_VALUE = -10.0;
    private static final double MAX_RANDOM_VALUE = 10.0;
    private static final double PRECISION_ERROR = 1e-8;
    private static final double LOCUS_THRESHOLD = 1e-8;
    private static final double PERPENDICULAR_THRESHOLD = 1e-5;
    private static final double[] UNIT_CIRCLE = {1.0, 0.0, 1.0, 0.0, 0.0, -1.0};

    private static final int CONIC_ROWS = 3;
    private static final int CONIC_COLS = 3;
    private static final int HOM_COORDS = 3;

    private static final double ABSOLUTE_ERROR = 1e-6;
    private static final double MIN_RANDOM_DEGREES = -180.0;
    private static final double MAX_RANDOM_DEGREES = 180.0;

    private static final int TIMES = 10;

    private static final long SEED = 20260101L;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3, BaseConic.BASECONIC_MATRIX_ROW_SIZE);
        assertEquals(3, BaseConic.BASECONIC_MATRIX_COLUMN_SIZE);
        assertEquals(6, BaseConic.N_PARAMS);
        assertEquals(1e-12, BaseConic.DEFAULT_LOCUS_THRESHOLD, 0.0);
        assertEquals(1e-12, BaseConic.DEFAULT_PERPENDICULAR_THRESHOLD, 0.0);
        assertEquals(0.0, BaseConic.MIN_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException,
            DecomposerException, CoincidentPointsException {

        final var randomizer = new UniformRandomizer();

        // Constructor
        var conic = new Conic();
        assertEquals(0.0, conic.getA(), 0.0);
        assertEquals(0.0, conic.getB(), 0.0);
        assertEquals(0.0, conic.getC(), 0.0);
        assertEquals(0.0, conic.getD(), 0.0);
        assertEquals(0.0, conic.getE(), 0.0);
        assertEquals(0.0, conic.getF(), 0.0);
        assertFalse(conic.isNormalized());

        // Constructor with params
        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        conic = new Conic(a, b, c, d, e, f);
        assertEquals(a, conic.getA(), 0.0);
        assertEquals(b, conic.getB(), 0.0);
        assertEquals(c, conic.getC(), 0.0);
        assertEquals(d, conic.getD(), 0.0);
        assertEquals(e, conic.getE(), 0.0);
        assertEquals(f, conic.getF(), 0.0);
        assertFalse(conic.isNormalized());

        // Constructor using matrix
        final var m = new Matrix(CONIC_ROWS, CONIC_COLS);
        // get random values
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        m.setElementAt(0, 0, a);
        m.setElementAt(0, 1, b);
        m.setElementAt(0, 2, d);
        m.setElementAt(1, 0, b);
        m.setElementAt(1, 1, c);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(2, 2, f);

        conic = new Conic(m);

        assertEquals(m.getElementAt(0, 0), conic.getA(), 0.0);
        assertEquals(m.getElementAt(0, 1), conic.getB(), 0.0);
        assertEquals(m.getElementAt(1, 1), conic.getC(), 0.0);
        assertEquals(m.getElementAt(0, 2), conic.getD(), 0.0);
        assertEquals(m.getElementAt(1, 2), conic.getE(), 0.0);
        assertEquals(m.getElementAt(2, 2), conic.getF(), 0.0);

        // Constructor using matrix with wrong size exception
        final var m2 = new Matrix(CONIC_ROWS, CONIC_COLS + 1);
        assertThrows(IllegalArgumentException.class, () -> new Conic(m2));

        // Constructor using non-symmetric matrix
        final var m3 = new Matrix(CONIC_ROWS, CONIC_COLS);
        m3.setElementAt(0, 0, a);
        m3.setElementAt(0, 1, b);
        m3.setElementAt(0, 2, d);
        m3.setElementAt(1, 0, b + 1.0);
        m3.setElementAt(1, 1, c);
        m3.setElementAt(1, 2, e + 1.0);
        m3.setElementAt(2, 0, d + 1.0);
        m3.setElementAt(2, 1, e);
        m3.setElementAt(2, 2, f);

        assertThrows(NonSymmetricMatrixException.class, () -> new Conic(m3));

        // Constructor from 5 points
        final var m4 = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var point1 = new HomogeneousPoint2D(m4.getElementAt(0, 0),
                m4.getElementAt(0, 1), m4.getElementAt(0, 2));
        var point2 = new HomogeneousPoint2D(m4.getElementAt(1, 0),
                m4.getElementAt(1, 1), m4.getElementAt(1, 2));
        var point3 = new HomogeneousPoint2D(m4.getElementAt(2, 0),
                m4.getElementAt(2, 1), m4.getElementAt(2, 2));
        var point4 = new HomogeneousPoint2D(m4.getElementAt(3, 0),
                m4.getElementAt(3, 1), m4.getElementAt(3, 2));
        var point5 = new HomogeneousPoint2D(m4.getElementAt(4, 0),
                m4.getElementAt(4, 1), m4.getElementAt(4, 2));

        // estimate conic that lies inside provided 5 homogeneous 2D
        // points
        var conicMatrix = new Matrix(5, 6);
        var x = point1.getHomX();
        var y = point1.getHomY();
        var w = point1.getHomW();
        conicMatrix.setElementAt(0, 0, x * x);
        conicMatrix.setElementAt(0, 1, x * y);
        conicMatrix.setElementAt(0, 2, y * y);
        conicMatrix.setElementAt(0, 3, x * w);
        conicMatrix.setElementAt(0, 4, y * w);
        conicMatrix.setElementAt(0, 5, w * w);
        x = point2.getHomX();
        y = point2.getHomY();
        w = point2.getHomW();
        conicMatrix.setElementAt(1, 0, x * x);
        conicMatrix.setElementAt(1, 1, x * y);
        conicMatrix.setElementAt(1, 2, y * y);
        conicMatrix.setElementAt(1, 3, x * w);
        conicMatrix.setElementAt(1, 4, y * w);
        conicMatrix.setElementAt(1, 5, w * w);
        x = point3.getHomX();
        y = point3.getHomY();
        w = point3.getHomW();
        conicMatrix.setElementAt(2, 0, x * x);
        conicMatrix.setElementAt(2, 1, x * y);
        conicMatrix.setElementAt(2, 2, y * y);
        conicMatrix.setElementAt(2, 3, x * w);
        conicMatrix.setElementAt(2, 4, y * w);
        conicMatrix.setElementAt(2, 5, w * w);
        x = point4.getHomX();
        y = point4.getHomY();
        w = point4.getHomW();
        conicMatrix.setElementAt(3, 0, x * x);
        conicMatrix.setElementAt(3, 1, x * y);
        conicMatrix.setElementAt(3, 2, y * y);
        conicMatrix.setElementAt(3, 3, x * w);
        conicMatrix.setElementAt(3, 4, y * w);
        conicMatrix.setElementAt(3, 5, w * w);
        x = point5.getHomX();
        y = point5.getHomY();
        w = point5.getHomW();
        conicMatrix.setElementAt(4, 0, x * x);
        conicMatrix.setElementAt(4, 1, x * y);
        conicMatrix.setElementAt(4, 2, y * y);
        conicMatrix.setElementAt(4, 3, x * w);
        conicMatrix.setElementAt(4, 4, y * w);
        conicMatrix.setElementAt(4, 5, w * w);

        while (com.irurueta.algebra.Utils.rank(conicMatrix) < 5) {
            final var m5 = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint2D(m5.getElementAt(0, 0), m5.getElementAt(0, 1),
                    m5.getElementAt(0, 2));
            point2 = new HomogeneousPoint2D(m5.getElementAt(1, 0), m5.getElementAt(1, 1),
                    m5.getElementAt(1, 2));
            point3 = new HomogeneousPoint2D(m5.getElementAt(2, 0), m5.getElementAt(2, 1),
                    m5.getElementAt(2, 2));
            point4 = new HomogeneousPoint2D(m5.getElementAt(3, 0), m5.getElementAt(3, 1),
                    m5.getElementAt(3, 2));
            point5 = new HomogeneousPoint2D(m5.getElementAt(4, 0), m5.getElementAt(4, 1),
                    m5.getElementAt(4, 2));

            conicMatrix = new Matrix(5, 6);
            x = point1.getHomX();
            y = point1.getHomY();
            w = point1.getHomW();
            conicMatrix.setElementAt(0, 0, x * x);
            conicMatrix.setElementAt(0, 1, x * y);
            conicMatrix.setElementAt(0, 2, y * y);
            conicMatrix.setElementAt(0, 3, x * w);
            conicMatrix.setElementAt(0, 4, y * w);
            conicMatrix.setElementAt(0, 5, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            w = point2.getHomW();
            conicMatrix.setElementAt(1, 0, x * x);
            conicMatrix.setElementAt(1, 1, x * y);
            conicMatrix.setElementAt(1, 2, y * y);
            conicMatrix.setElementAt(1, 3, x * w);
            conicMatrix.setElementAt(1, 4, y * w);
            conicMatrix.setElementAt(1, 5, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            w = point3.getHomW();
            conicMatrix.setElementAt(2, 0, x * x);
            conicMatrix.setElementAt(2, 1, x * y);
            conicMatrix.setElementAt(2, 2, y * y);
            conicMatrix.setElementAt(2, 3, x * w);
            conicMatrix.setElementAt(2, 4, y * w);
            conicMatrix.setElementAt(2, 5, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            w = point4.getHomW();
            conicMatrix.setElementAt(3, 0, x * x);
            conicMatrix.setElementAt(3, 1, x * y);
            conicMatrix.setElementAt(3, 2, y * y);
            conicMatrix.setElementAt(3, 3, x * w);
            conicMatrix.setElementAt(3, 4, y * w);
            conicMatrix.setElementAt(3, 5, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            w = point5.getHomW();
            conicMatrix.setElementAt(4, 0, x * x);
            conicMatrix.setElementAt(4, 1, x * y);
            conicMatrix.setElementAt(4, 2, y * y);
            conicMatrix.setElementAt(4, 3, x * w);
            conicMatrix.setElementAt(4, 4, y * w);
            conicMatrix.setElementAt(4, 5, w * w);
        }

        conic = new Conic(point1, point2, point3, point4, point5);
        assertTrue(conic.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point5, LOCUS_THRESHOLD));

        // Force CoincidentPointsException
        final var finalPoint1 = point1;
        final var finalPoint2 = point2;
        final var finalPoint3 = point3;
        final var finalPoint4 = point4;
        assertThrows(CoincidentPointsException.class, () -> new Conic(finalPoint1, finalPoint2, finalPoint3,
                finalPoint4, finalPoint4));
    }

    @Test
    void setParameters_whenValidCoefficients_coefficientGettersReturnSameValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        final var randomizer = new UniformRandomizer();

        final var conic = new Conic();
        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        conic.setA(a);
        conic.setB(b);
        conic.setC(c);
        conic.setD(d);
        conic.setE(e);
        conic.setF(f);
        assertEquals(conic.getA(), a, 0.0);
        assertEquals(conic.getB(), b, 0.0);
        assertEquals(conic.getC(), c, 0.0);
        assertEquals(conic.getD(), d, 0.0);
        assertEquals(conic.getE(), e, 0.0);
        assertEquals(conic.getF(), f, 0.0);

        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(conic.getA(), a, 0.0);
        assertEquals(conic.getB(), b, 0.0);
        assertEquals(conic.getC(), c, 0.0);
        assertEquals(conic.getD(), d, 0.0);
        assertEquals(conic.getE(), e, 0.0);
        assertEquals(conic.getF(), f, 0.0);

        final var m = new Matrix(CONIC_ROWS, CONIC_COLS);
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m.setElementAt(0, 0, a);
        m.setElementAt(0, 1, b);
        m.setElementAt(0, 2, d);
        m.setElementAt(1, 0, b);
        m.setElementAt(1, 1, c);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(2, 2, f);
        conic.setParameters(m);
        assertEquals(conic.getA(), m.getElementAt(0, 0), 0.0);
        assertEquals(conic.getB(), m.getElementAt(0, 1), 0.0);
        assertEquals(conic.getC(), m.getElementAt(1, 1), 0.0);
        assertEquals(conic.getD(), m.getElementAt(0, 2), 0.0);
        assertEquals(conic.getE(), m.getElementAt(1, 2), 0.0);
        assertEquals(conic.getF(), m.getElementAt(2, 2), 0.0);

        // Force IllegalArgumentException
        final var wrong = new Matrix(CONIC_ROWS + 1, CONIC_COLS + 1);
        assertThrows(IllegalArgumentException.class, () -> conic.setParameters(wrong));

        // Force NonSymmetricMatrixException
        final var m2 = new Matrix(CONIC_ROWS, CONIC_COLS);
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m2.setElementAt(0, 0, a);
        m2.setElementAt(0, 1, b);
        m2.setElementAt(0, 2, d);
        m2.setElementAt(1, 0, b + 1.0);
        m2.setElementAt(1, 1, c);
        m2.setElementAt(1, 2, e);
        m2.setElementAt(2, 0, d + 1.0);
        m2.setElementAt(2, 1, e + 1.0);
        m2.setElementAt(2, 2, f);
        assertThrows(NonSymmetricMatrixException.class, () -> conic.setParameters(m2));
        conic.setParameters(m2, 1.0);
    }

    @Test
    void asMatrix_whenValid_returnsExpectedMatrix() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        final var randomizer = new UniformRandomizer();
        final var conic = new Conic();
        final var m = new Matrix(CONIC_ROWS, CONIC_COLS);
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m.setElementAt(0, 0, a);
        m.setElementAt(0, 1, b);
        m.setElementAt(0, 2, d);
        m.setElementAt(1, 0, b);
        m.setElementAt(1, 1, c);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(2, 2, f);
        conic.setParameters(m);

        final var m2 = conic.asMatrix();

        assertTrue(m.equals(m2));
    }

    @Test
    void isLocus_whenPointsOnAndOffShape_returnsExpectedResult() throws WrongSizeException, DecomposerException, IllegalArgumentException,
            NonSymmetricMatrixException, CoincidentPointsException, NotReadyException, LockedException,
            com.irurueta.algebra.NotAvailableException {

        var m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var point1 = new HomogeneousPoint2D(
                m.getElementAt(0, 0), m.getElementAt(0, 1), m.getElementAt(0, 2));
        var point2 = new HomogeneousPoint2D(
                m.getElementAt(1, 0), m.getElementAt(1, 1), m.getElementAt(1, 2));
        var point3 = new HomogeneousPoint2D(
                m.getElementAt(2, 0), m.getElementAt(2, 1), m.getElementAt(2, 2));
        var point4 = new HomogeneousPoint2D(
                m.getElementAt(3, 0), m.getElementAt(3, 1), m.getElementAt(3, 2));
        var point5 = new HomogeneousPoint2D(
                m.getElementAt(4, 0), m.getElementAt(4, 1), m.getElementAt(4, 2));

        point1.normalize();
        point2.normalize();
        point3.normalize();
        point4.normalize();
        point5.normalize();

        // estimate conic that lies inside provided 5 inhomogeneous image
        // points
        var conicMatrix = new Matrix(5, 6);
        var x = point1.getHomX();
        var y = point1.getHomY();
        var w = point1.getHomW();
        conicMatrix.setElementAt(0, 0, x * x);
        conicMatrix.setElementAt(0, 1, 2.0 * x * y);
        conicMatrix.setElementAt(0, 2, y * y);
        conicMatrix.setElementAt(0, 3, 2.0 * x * w);
        conicMatrix.setElementAt(0, 4, 2.0 * y * w);
        conicMatrix.setElementAt(0, 5, w * w);
        x = point2.getHomX();
        y = point2.getHomY();
        w = point2.getHomW();
        conicMatrix.setElementAt(1, 0, x * x);
        conicMatrix.setElementAt(1, 1, 2.0 * x * y);
        conicMatrix.setElementAt(1, 2, y * y);
        conicMatrix.setElementAt(1, 3, 2.0 * x * w);
        conicMatrix.setElementAt(1, 4, 2.0 * y * w);
        conicMatrix.setElementAt(1, 5, w * w);
        x = point3.getHomX();
        y = point3.getHomY();
        w = point3.getHomW();
        conicMatrix.setElementAt(2, 0, x * x);
        conicMatrix.setElementAt(2, 1, 2.0 * x * y);
        conicMatrix.setElementAt(2, 2, y * y);
        conicMatrix.setElementAt(2, 3, 2.0 * x * w);
        conicMatrix.setElementAt(2, 4, 2.0 * y * w);
        conicMatrix.setElementAt(2, 5, w * w);
        x = point4.getHomX();
        y = point4.getHomY();
        w = point4.getHomW();
        conicMatrix.setElementAt(3, 0, x * x);
        conicMatrix.setElementAt(3, 1, 2.0 * x * y);
        conicMatrix.setElementAt(3, 2, y * y);
        conicMatrix.setElementAt(3, 3, 2.0 * x * w);
        conicMatrix.setElementAt(3, 4, 2.0 * y * w);
        conicMatrix.setElementAt(3, 5, w * w);
        x = point5.getHomX();
        y = point5.getHomY();
        w = point5.getHomW();
        conicMatrix.setElementAt(4, 0, x * x);
        conicMatrix.setElementAt(4, 1, 2.0 * x * y);
        conicMatrix.setElementAt(4, 2, y * y);
        conicMatrix.setElementAt(4, 3, 2.0 * x * w);
        conicMatrix.setElementAt(4, 4, 2.0 * y * w);
        conicMatrix.setElementAt(4, 5, w * w);

        while (com.irurueta.algebra.Utils.rank(conicMatrix) < 5) {
            m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint2D(m.getElementAt(0, 0), m.getElementAt(0, 1),
                    m.getElementAt(0, 2));
            point2 = new HomogeneousPoint2D(m.getElementAt(1, 0), m.getElementAt(1, 1),
                    m.getElementAt(1, 2));
            point3 = new HomogeneousPoint2D(m.getElementAt(2, 0), m.getElementAt(2, 1),
                    m.getElementAt(2, 2));
            point4 = new HomogeneousPoint2D(m.getElementAt(3, 0), m.getElementAt(3, 1),
                    m.getElementAt(3, 2));
            point5 = new HomogeneousPoint2D(m.getElementAt(4, 0), m.getElementAt(4, 1),
                    m.getElementAt(4, 2));

            point1.normalize();
            point2.normalize();
            point3.normalize();
            point4.normalize();
            point5.normalize();

            conicMatrix = new Matrix(5, 6);
            x = point1.getHomX();
            y = point1.getHomY();
            w = point1.getHomW();
            conicMatrix.setElementAt(0, 0, x * x);
            conicMatrix.setElementAt(0, 1, 2.0 * x * y);
            conicMatrix.setElementAt(0, 2, y * y);
            conicMatrix.setElementAt(0, 3, 2.0 * x * w);
            conicMatrix.setElementAt(0, 4, 2.0 * y * w);
            conicMatrix.setElementAt(0, 5, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            w = point2.getHomW();
            conicMatrix.setElementAt(1, 0, x * x);
            conicMatrix.setElementAt(1, 1, 2.0 * x * y);
            conicMatrix.setElementAt(1, 2, y * y);
            conicMatrix.setElementAt(1, 3, 2.0 * x * w);
            conicMatrix.setElementAt(1, 4, 2.0 * y * w);
            conicMatrix.setElementAt(1, 5, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            w = point3.getHomW();
            conicMatrix.setElementAt(2, 0, x * x);
            conicMatrix.setElementAt(2, 1, 2.0 * x * y);
            conicMatrix.setElementAt(2, 2, y * y);
            conicMatrix.setElementAt(2, 3, 2.0 * x * w);
            conicMatrix.setElementAt(2, 4, 2.0 * y * w);
            conicMatrix.setElementAt(2, 5, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            w = point4.getHomW();
            conicMatrix.setElementAt(3, 0, x * x);
            conicMatrix.setElementAt(3, 1, 2.0 * x * y);
            conicMatrix.setElementAt(3, 2, y * y);
            conicMatrix.setElementAt(3, 3, 2.0 * x * w);
            conicMatrix.setElementAt(3, 4, 2.0 * y * w);
            conicMatrix.setElementAt(3, 5, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            w = point5.getHomW();
            conicMatrix.setElementAt(4, 0, x * x);
            conicMatrix.setElementAt(4, 1, 2.0 * x * y);
            conicMatrix.setElementAt(4, 2, y * y);
            conicMatrix.setElementAt(4, 3, 2.0 * x * w);
            conicMatrix.setElementAt(4, 4, 2.0 * y * w);
            conicMatrix.setElementAt(4, 5, w * w);
        }

        final var decomposer = new SingularValueDecomposer(conicMatrix);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var a = v.getElementAt(0, 5);
        final var b = v.getElementAt(1, 5);
        final var c = v.getElementAt(2, 5);
        final var d = v.getElementAt(3, 5);
        final var e = v.getElementAt(4, 5);
        final var f = v.getElementAt(5, 5);

        final var conicPoint = new Matrix(CONIC_ROWS, 1);
        conicPoint.setElementAt(0, 0, point1.getHomX());
        conicPoint.setElementAt(1, 0, point1.getHomY());
        conicPoint.setElementAt(2, 0, point1.getHomW());

        var norm = com.irurueta.algebra.Utils.normF(conicPoint);
        conicPoint.multiplyByScalar(1.0 / norm);

        final var resultConicMatrix = new Matrix(CONIC_ROWS, CONIC_COLS);
        resultConicMatrix.setElementAt(0, 0, a);
        resultConicMatrix.setElementAt(0, 1, b);
        resultConicMatrix.setElementAt(0, 2, d);
        resultConicMatrix.setElementAt(1, 0, b);
        resultConicMatrix.setElementAt(1, 1, c);
        resultConicMatrix.setElementAt(1, 2, e);
        resultConicMatrix.setElementAt(2, 0, d);
        resultConicMatrix.setElementAt(2, 1, e);
        resultConicMatrix.setElementAt(2, 2, f);

        norm = com.irurueta.algebra.Utils.normF(resultConicMatrix);
        resultConicMatrix.multiplyByScalar(1.0 / norm);

        // find line tangent to conic resultConicMatrix at point conicPoint
        final var lineParams = resultConicMatrix.multiplyAndReturnNew(conicPoint);

        norm = com.irurueta.algebra.Utils.normF(lineParams);
        lineParams.multiplyByScalar(1.0 / norm);

        // use director vector of tangent line to find a point outside conic
        var directVectorA = lineParams.getElementAt(0, 0);
        var directVectorB = lineParams.getElementAt(1, 0);
        final var directVectorNorm = Math.sqrt(directVectorA * directVectorA + directVectorB * directVectorB);
        directVectorA /= directVectorNorm;
        directVectorB /= directVectorNorm;
        final var outsidePoint = new InhomogeneousPoint2D(point1.getInhomX() + directVectorA,
                point1.getInhomY() + directVectorB);

        // instantiate new conic instance
        final var conic = new Conic(resultConicMatrix);

        // check that initial 5 points lie inside the conic
        assertTrue(conic.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point5, LOCUS_THRESHOLD));

        // check point outside of conic
        assertFalse(conic.isLocus(outsidePoint, LOCUS_THRESHOLD));

        // test constructor from 5 points
        final var conic2 = new Conic(point1, point2, point3, point4, point5);
        assertTrue(conic2.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(conic2.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(conic2.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(conic2.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(conic2.isLocus(point5, LOCUS_THRESHOLD));
    }

    @Test
    void angleBetweenPoints_whenValid_returnsExpectedAngle() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        // initial 2D points
        final var point1Matrix = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                MAX_RANDOM_VALUE);
        final var point2Matrix = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                MAX_RANDOM_VALUE);

        // transformation matrix
        final var transform = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                MAX_RANDOM_VALUE);

        // transform points
        final var tPoint1 = transform.multiplyAndReturnNew(point1Matrix);
        final var tPoint2 = transform.multiplyAndReturnNew(point2Matrix);

        // compute angle of transformed points
        final var norm1 = com.irurueta.algebra.Utils.normF(tPoint1);
        final var norm2 = com.irurueta.algebra.Utils.normF(tPoint2);

        final var numerator = tPoint1.transposeAndReturnNew().multiplyAndReturnNew(
                tPoint2).getElementAt(0, 0);

        final var cosAngle = numerator / (norm1 * norm2);

        final var angle = Math.acos(cosAngle);

        // compute conic matrix as the product of transposed transform matrix
        // with itself
        final var transposedTransform = transform.transposeAndReturnNew();
        final var conicMatrix = transposedTransform.multiplyAndReturnNew(transform);

        // normalize conic matrix
        final var normConic = com.irurueta.algebra.Utils.normF(conicMatrix);
        conicMatrix.multiplyByScalar(1.0 / normConic);

        final var conic = new Conic(conicMatrix);

        final var point1 = new HomogeneousPoint2D(point1Matrix.getElementAt(0, 0),
                point1Matrix.getElementAt(1, 0), point1Matrix.getElementAt(2, 0));
        final var point2 = new HomogeneousPoint2D(point2Matrix.getElementAt(0, 0),
                point2Matrix.getElementAt(1, 0), point2Matrix.getElementAt(2, 0));

        assertEquals(conic.angleBetweenPoints(point1, point2), angle, PRECISION_ERROR);
    }

    @Test
    void arePerpendicularPoints_whenPerpendicularAndNot_returnsExpectedResult() throws WrongSizeException, DecomposerException, RankDeficientMatrixException,
            IllegalArgumentException, NonSymmetricMatrixException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            var matrixPoint1 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);

            var norm = com.irurueta.algebra.Utils.normF(matrixPoint1);
            matrixPoint1.multiplyByScalar(1.0 / norm);

            var matrixPoint2 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
            matrixPoint2.setElementAt(0, 0, matrixPoint1.getElementAt(1, 0)
                    + matrixPoint1.getElementAt(2, 0));
            matrixPoint2.setElementAt(1, 0, -matrixPoint1.getElementAt(0, 0));
            matrixPoint2.setElementAt(2, 0, -matrixPoint1.getElementAt(0, 0));

            norm = com.irurueta.algebra.Utils.normF(matrixPoint2);
            matrixPoint2.multiplyByScalar(1.0 / norm);

            var transform = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
            while (com.irurueta.algebra.Utils.rank(transform) < 3) {
                transform = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                        MAX_RANDOM_VALUE);
            }

            final var invTransform = com.irurueta.algebra.Utils.inverse(transform);

            var transformPointMatrix1 = transform.multiplyAndReturnNew(matrixPoint1);
            var transformPointMatrix2 = transform.multiplyAndReturnNew(matrixPoint2);

            final var transInvTransform = invTransform.transposeAndReturnNew();

            final var conicMatrix = transInvTransform.multiplyAndReturnNew(invTransform);
            norm = com.irurueta.algebra.Utils.normF(conicMatrix);
            conicMatrix.multiplyByScalar(1.0 / norm);

            var transformPoint1 = new HomogeneousPoint2D(transformPointMatrix1.toArray());
            var transformPoint2 = new HomogeneousPoint2D(transformPointMatrix2.toArray());

            final var conic = new Conic(conicMatrix);

            assertTrue(conic.arePerpendicularPoints(transformPoint1, transformPoint2, PERPENDICULAR_THRESHOLD));

            // trying non-perpendicular points
            matrixPoint1 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
            norm = com.irurueta.algebra.Utils.normF(matrixPoint1);
            matrixPoint1.multiplyByScalar(1.0 / norm);

            matrixPoint2 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
            norm = com.irurueta.algebra.Utils.normF(matrixPoint2);
            matrixPoint2.multiplyByScalar(1.0 / norm);

            var dotProduct = matrixPoint1.transposeAndReturnNew().multiplyAndReturnNew(matrixPoint2)
                    .getElementAt(0, 0);

            // ensure points are not perpendicular
            while (Math.abs(dotProduct) < PERPENDICULAR_THRESHOLD) {
                matrixPoint1 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                        MAX_RANDOM_VALUE);
                norm = com.irurueta.algebra.Utils.normF(matrixPoint1);
                matrixPoint1.multiplyByScalar(1.0 / norm);

                matrixPoint2 = Matrix.createWithUniformRandomValues(HOM_COORDS, 1, MIN_RANDOM_VALUE,
                        MAX_RANDOM_VALUE);
                norm = com.irurueta.algebra.Utils.normF(matrixPoint2);
                matrixPoint2.multiplyByScalar(1.0 / norm);

                dotProduct = matrixPoint1.transposeAndReturnNew().multiplyAndReturnNew(matrixPoint2)
                        .getElementAt(0, 0);
            }

            transformPointMatrix1 = transform.multiplyAndReturnNew(matrixPoint1);
            transformPointMatrix2 = transform.multiplyAndReturnNew(matrixPoint2);

            transformPoint1 = new HomogeneousPoint2D(transformPointMatrix1.toArray());
            transformPoint2 = new HomogeneousPoint2D(transformPointMatrix2.toArray());

            if (conic.arePerpendicularPoints(transformPoint1, transformPoint2, 20.0
                    * PERPENDICULAR_THRESHOLD)) {
                continue;
            }
            assertFalse(conic.arePerpendicularPoints(transformPoint1, transformPoint2,
                    20.0 * PERPENDICULAR_THRESHOLD));
            numValid++;
        }
        assertTrue(numValid > 0);
    }

    @Test
    void getDualConic_whenValid_returnsEquivalentDualConic() throws WrongSizeException, DecomposerException, RankDeficientMatrixException,
            IllegalArgumentException, NonSymmetricMatrixException, DualConicNotAvailableException {

        var transformMatrix = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                MAX_RANDOM_VALUE);
        while (com.irurueta.algebra.Utils.rank(transformMatrix) != 3) {
            transformMatrix = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
        }

        final var transformTransposedMatrix = transformMatrix.transposeAndReturnNew();

        final var conicMatrix = transformTransposedMatrix.multiplyAndReturnNew(transformMatrix);

        final var dualConicMatrix = com.irurueta.algebra.Utils.inverse(conicMatrix);

        final var conic = new Conic(conicMatrix);
        final var dualConic = conic.getDualConic();
        final var dualConic2 = new DualConic();
        conic.dualConic(dualConic2);

        final var dualConicMatrix2 = dualConic.asMatrix();
        assertEquals(dualConic.asMatrix(), dualConic2.asMatrix());

        // normalize dual conic matrices
        var norm = com.irurueta.algebra.Utils.normF(dualConicMatrix);
        dualConicMatrix.multiplyByScalar(1.0 / norm);

        norm = com.irurueta.algebra.Utils.normF(dualConicMatrix2);
        dualConicMatrix2.multiplyByScalar(1.0 / norm);

        // compute difference of normalized dual conic matrices
        final var diffMatrix = dualConicMatrix.subtractAndReturnNew(dualConicMatrix2);

        // ensure that difference matrix is almost zero by checking its norm
        norm = com.irurueta.algebra.Utils.normF(diffMatrix);
        assertEquals(0.0, norm, PRECISION_ERROR);
    }

    @Test
    void getConicType_whenEachConicKind_returnsExpectedType() {
        // passing a circle conic
        var a = 3.0;
        var b = 0.0;
        var c = 3.0;
        var d = 3.0;
        var e = 2.0;
        var f = 1.0;
        final var conic = new Conic();
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic.getConicType());

        // near-circle conic (within tolerance)
        conic.setParameters(3.0, 1e-14, 3.0 + 1e-14, d, e, f);
        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic.getConicType());

        // clearly not a circle
        conic.setParameters(3.0, 0.0, 3.1, d, e, f);
        assertEquals(ConicType.ELLIPSE_CONIC_TYPE, conic.getConicType());

        // conic type does not depend on the scale of the conic parameters
        conic.setParameters(1e-13, 0.0, 5e-13, 1e-13, 1e-13, 1e-13);
        assertEquals(ConicType.ELLIPSE_CONIC_TYPE, conic.getConicType());
        conic.setParameters(1e-13, 0.0, 1e-13, 1e-13, 1e-13, 1e-13);
        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic.getConicType());
        conic.setParameters(3e6, 1e-8, 3e6 + 1e-8, d, e, f);
        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic.getConicType());

        // passing a circle conic
        a = 2.0;
        b = 1.0;
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(ConicType.ELLIPSE_CONIC_TYPE, conic.getConicType());

        // passing a parabola conic
        a = 4.0;
        b = 2.0;
        c = 1.0;
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(ConicType.PARABOLA_CONIC_TYPE, conic.getConicType());

        // passing a hyperbola conic
        a = 2.0;
        b = 5.0;
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(ConicType.HYPERBOLA_CONIC_TYPE, conic.getConicType());

        // passing a rectangular hyperbola conic
        a = -1.0;
        conic.setParameters(a, b, c, d, e, f);
        assertEquals(ConicType.RECTANGULAR_HYPERBOLA_CONIC_TYPE, conic.getConicType());
    }

    @Test
    void normalize_whenNotNormalized_normalizesValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        final var t = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var transT = t.transposeAndReturnNew();

        // make symmetric matrix
        final var conicMatrix = transT.multiplyAndReturnNew(t);

        final var conic = new Conic(conicMatrix);
        assertFalse(conic.isNormalized());

        // normalize conic
        conic.normalize();
        assertTrue(conic.isNormalized());

        // return conic as matrix
        final var conicMatrix2 = conic.asMatrix();

        // compare that both matrices are equal up to scale, for that reason we
        // first normalize both matrices
        var norm = com.irurueta.algebra.Utils.normF(conicMatrix);
        conicMatrix.multiplyByScalar(1.0 / norm);

        norm = com.irurueta.algebra.Utils.normF(conicMatrix2);
        conicMatrix2.multiplyByScalar(1.0 / norm);

        // compute their difference
        final var diffMatrix = conicMatrix.subtractAndReturnNew(conicMatrix2);

        // finally, ensure that the norm of the difference matrix is almost zero
        // up to machine precision
        norm = com.irurueta.algebra.Utils.normF(diffMatrix);
        assertEquals(0.0, norm, PRECISION_ERROR);

        // check that when setting new values conic becomes non-normalized
        final var randomizer = new UniformRandomizer();
        final var value = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        conic.setA(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setB(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setC(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setD(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setE(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setF(value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setParameters(value, value, value, value, value, value);
        assertFalse(conic.isNormalized());

        conic.normalize();
        assertTrue(conic.isNormalized());
        conic.setParameters(conicMatrix);
        assertFalse(conic.isNormalized());

        // when setting all values to zero, attempting to normalize has no effect
        conic.setParameters(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertFalse(conic.isNormalized());
        conic.normalize();
        assertFalse(conic.isNormalized());
    }

    @Test
    void getTangentLineAt_whenPointOnShape_returnsTangentLine() throws NotLocusException {
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var center = new HomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), 1.0);
            final var radius = Math.abs(randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE));
            final var theta = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            // angle corresponding to line slope
            final double theta2;
            if (theta > Math.PI / 2.0) {
                theta2 = theta - Math.PI;
            } else if (theta < -Math.PI / 2.0) {
                theta2 = theta + Math.PI;
            } else {
                theta2 = theta;
            }

            final var circle = new Circle(center, radius);
            final var conic = circle.toConic();

            final var point = new HomogeneousPoint2D(
                    center.getInhomX() + radius * Math.cos(theta),
                    center.getInhomY() + radius * Math.sin(theta), 1.0);
            point.normalize();

            assertTrue(circle.isLocus(point));
            assertTrue(conic.isLocus(point));

            // find tangent line at locus point
            final var line = circle.getTangentLineAt(point);
            final var line2 = conic.getTangentLineAt(point);

            // check that point is also at lines' locus
            assertTrue(line.isLocus(point));
            assertTrue(line2.isLocus(point));

            assertTrue(line.equals(line2, ABSOLUTE_ERROR));

            // check that lines angle is equal to theta
            final var lineAngle1 = line.getAngle();
            final var lineAngle2 = line2.getAngle();
            var theta3 = theta2 - Math.PI / 2.0;
            if (theta3 < -Math.PI / 2.0) {
                theta3 += Math.PI;
            } else if (theta3 > Math.PI / 2.0) {
                theta3 -= Math.PI;
            }
            assertEquals(lineAngle1 * 180.0 / Math.PI, theta3 * 180.0 / Math.PI, ABSOLUTE_ERROR);
            assertEquals(lineAngle2 * 180.0 / Math.PI, theta3 * 180.0 / Math.PI, ABSOLUTE_ERROR);
        }
    }

    @Test
    void createCanonicalAbsoluteConic_whenCalled_returnsCanonicalConic() throws WrongSizeException {
        final var ac = Conic.createCanonicalAbsoluteConic();

        assertEquals(1.0, ac.getA(), 0.0);
        assertEquals(0.0, ac.getB(), 0.0);
        assertEquals(1.0, ac.getC(), 0.0);
        assertEquals(0.0, ac.getD(), 0.0);
        assertEquals(0.0, ac.getE(), 0.0);
        assertEquals(1.0, ac.getF(), 0.0);

        assertEquals(Matrix.identity(3, 3), ac.asMatrix());
    }

    @Test
    void setParametersFromPoints_whenValidPoints_setsExpectedParameters() throws WrongSizeException, DecomposerException, CoincidentPointsException {
        var m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var point1 = new HomogeneousPoint2D(m.getElementAt(0, 0),
                m.getElementAt(0, 1), m.getElementAt(0, 2));
        var point2 = new HomogeneousPoint2D(m.getElementAt(1, 0),
                m.getElementAt(1, 1), m.getElementAt(1, 2));
        var point3 = new HomogeneousPoint2D(m.getElementAt(2, 0),
                m.getElementAt(2, 1), m.getElementAt(2, 2));
        var point4 = new HomogeneousPoint2D(m.getElementAt(3, 0),
                m.getElementAt(3, 1), m.getElementAt(3, 2));
        var point5 = new HomogeneousPoint2D(m.getElementAt(4, 0),
                m.getElementAt(4, 1), m.getElementAt(4, 2));

        // estimate conic that lies inside provided 5 homogeneous 2D
        // points
        var conicMatrix = new Matrix(5, 6);
        var x = point1.getHomX();
        var y = point1.getHomY();
        var w = point1.getHomW();
        conicMatrix.setElementAt(0, 0, x * x);
        conicMatrix.setElementAt(0, 1, x * y);
        conicMatrix.setElementAt(0, 2, y * y);
        conicMatrix.setElementAt(0, 3, x * w);
        conicMatrix.setElementAt(0, 4, y * w);
        conicMatrix.setElementAt(0, 5, w * w);
        x = point2.getHomX();
        y = point2.getHomY();
        w = point2.getHomW();
        conicMatrix.setElementAt(1, 0, x * x);
        conicMatrix.setElementAt(1, 1, x * y);
        conicMatrix.setElementAt(1, 2, y * y);
        conicMatrix.setElementAt(1, 3, x * w);
        conicMatrix.setElementAt(1, 4, y * w);
        conicMatrix.setElementAt(1, 5, w * w);
        x = point3.getHomX();
        y = point3.getHomY();
        w = point3.getHomW();
        conicMatrix.setElementAt(2, 0, x * x);
        conicMatrix.setElementAt(2, 1, x * y);
        conicMatrix.setElementAt(2, 2, y * y);
        conicMatrix.setElementAt(2, 3, x * w);
        conicMatrix.setElementAt(2, 4, y * w);
        conicMatrix.setElementAt(2, 5, w * w);
        x = point4.getHomX();
        y = point4.getHomY();
        w = point4.getHomW();
        conicMatrix.setElementAt(3, 0, x * x);
        conicMatrix.setElementAt(3, 1, x * y);
        conicMatrix.setElementAt(3, 2, y * y);
        conicMatrix.setElementAt(3, 3, x * w);
        conicMatrix.setElementAt(3, 4, y * w);
        conicMatrix.setElementAt(3, 5, w * w);
        x = point5.getHomX();
        y = point5.getHomY();
        w = point5.getHomW();
        conicMatrix.setElementAt(4, 0, x * x);
        conicMatrix.setElementAt(4, 1, x * y);
        conicMatrix.setElementAt(4, 2, y * y);
        conicMatrix.setElementAt(4, 3, x * w);
        conicMatrix.setElementAt(4, 4, y * w);
        conicMatrix.setElementAt(4, 5, w * w);

        while (com.irurueta.algebra.Utils.rank(conicMatrix) < 5) {
            m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint2D(m.getElementAt(0, 0), m.getElementAt(0, 1),
                    m.getElementAt(0, 2));
            point2 = new HomogeneousPoint2D(m.getElementAt(1, 0), m.getElementAt(1, 1),
                    m.getElementAt(1, 2));
            point3 = new HomogeneousPoint2D(m.getElementAt(2, 0), m.getElementAt(2, 1),
                    m.getElementAt(2, 2));
            point4 = new HomogeneousPoint2D(m.getElementAt(3, 0), m.getElementAt(3, 1),
                    m.getElementAt(3, 2));
            point5 = new HomogeneousPoint2D(m.getElementAt(4, 0), m.getElementAt(4, 1),
                    m.getElementAt(4, 2));

            conicMatrix = new Matrix(5, 6);
            x = point1.getHomX();
            y = point1.getHomY();
            w = point1.getHomW();
            conicMatrix.setElementAt(0, 0, x * x);
            conicMatrix.setElementAt(0, 1, x * y);
            conicMatrix.setElementAt(0, 2, y * y);
            conicMatrix.setElementAt(0, 3, x * w);
            conicMatrix.setElementAt(0, 4, y * w);
            conicMatrix.setElementAt(0, 5, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            w = point2.getHomW();
            conicMatrix.setElementAt(1, 0, x * x);
            conicMatrix.setElementAt(1, 1, x * y);
            conicMatrix.setElementAt(1, 2, y * y);
            conicMatrix.setElementAt(1, 3, x * w);
            conicMatrix.setElementAt(1, 4, y * w);
            conicMatrix.setElementAt(1, 5, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            w = point3.getHomW();
            conicMatrix.setElementAt(2, 0, x * x);
            conicMatrix.setElementAt(2, 1, x * y);
            conicMatrix.setElementAt(2, 2, y * y);
            conicMatrix.setElementAt(2, 3, x * w);
            conicMatrix.setElementAt(2, 4, y * w);
            conicMatrix.setElementAt(2, 5, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            w = point4.getHomW();
            conicMatrix.setElementAt(3, 0, x * x);
            conicMatrix.setElementAt(3, 1, x * y);
            conicMatrix.setElementAt(3, 2, y * y);
            conicMatrix.setElementAt(3, 3, x * w);
            conicMatrix.setElementAt(3, 4, y * w);
            conicMatrix.setElementAt(3, 5, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            w = point5.getHomW();
            conicMatrix.setElementAt(4, 0, x * x);
            conicMatrix.setElementAt(4, 1, x * y);
            conicMatrix.setElementAt(4, 2, y * y);
            conicMatrix.setElementAt(4, 3, x * w);
            conicMatrix.setElementAt(4, 4, y * w);
            conicMatrix.setElementAt(4, 5, w * w);
        }

        final var conic = new Conic();
        conic.setParametersFromPoints(point1, point2, point3, point4, point5);
        assertTrue(conic.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(conic.isLocus(point5, LOCUS_THRESHOLD));

        // Force CoincidentPointsException
        final var finalPoint1 = point1;
        final var finalPoint2 = point2;
        final var finalPoint3 = point3;
        final var finalPoint4 = point4;
        assertThrows(CoincidentPointsException.class, () -> conic.setParametersFromPoints(finalPoint1, finalPoint2,
                finalPoint3, finalPoint4, finalPoint4));
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();

        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var conic1 = new Conic(a, b, c, d, e, f);

        // check
        assertEquals(a, conic1.getA(), 0.0);
        assertEquals(b, conic1.getB(), 0.0);
        assertEquals(c, conic1.getC(), 0.0);
        assertEquals(d, conic1.getD(), 0.0);
        assertEquals(e, conic1.getE(), 0.0);
        assertEquals(f, conic1.getF(), 0.0);
        assertFalse(conic1.isNormalized());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(conic1);
        final var conic2 = SerializationHelper.<Conic>deserialize(bytes);

        // check
        assertEquals(conic1.getA(), conic2.getA(), 0.0);
        assertEquals(conic1.getB(), conic2.getB(), 0.0);
        assertEquals(conic1.getC(), conic2.getC(), 0.0);
        assertEquals(conic1.getD(), conic2.getD(), 0.0);
        assertEquals(conic1.getE(), conic2.getE(), 0.0);
        assertEquals(conic1.getF(), conic2.getF(), 0.0);
        assertEquals(conic1.isNormalized(), conic2.isNormalized());
    }

    @Test
    void getClosestPoint_whenUnitCircle_returnsRadialProjection() throws DegenerateConicException {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);

        // outside
        var point = inhom(3.0, 4.0);
        var closest = conic.getClosestPoint(point);
        assertEquals(0.6, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.8, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(4.0, conic.getShortestDistance(point), ABSOLUTE_ERROR);
        assertEquals(4.0, conic.getShortestDistance(point, 1e-9), ABSOLUTE_ERROR);
        closest = conic.getClosestPoint(point, 1e-9);
        assertEquals(0.6, closest.getInhomX(), ABSOLUTE_ERROR);

        // inside
        point = inhom(0.0, -0.25);
        closest = conic.getClosestPoint(point);
        assertEquals(0.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-1.0, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.75, conic.getShortestDistance(point), ABSOLUTE_ERROR);

        // on the conic
        point = inhom(0.0, 1.0);
        closest = conic.getClosestPoint(point);
        assertEquals(0.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.0, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.0, conic.getShortestDistance(point), ABSOLUTE_ERROR);

        // at the center: any point is valid, distance is the radius
        point = inhom(0.0, 0.0);
        closest = conic.getClosestPoint(point);
        assertEquals(1.0, conic.getShortestDistance(point), ABSOLUTE_ERROR);
        assertEquals(1.0, closest.distanceTo(point), ABSOLUTE_ERROR);

        // translated circle with center at its center
        final var translated = new Conic(1.0, 0.0, 1.0, -2.0, 3.0, 9.0);
        // (x-2)^2 + (y+3)^2 = 4
        point = inhom(2.0, -3.0);
        assertEquals(2.0, translated.getShortestDistance(point), ABSOLUTE_ERROR);
        assertEquals(1.0, translated.getShortestDistance(inhom(2.0, 0.0)), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenCalled_doesNotModifyInput() throws DegenerateConicException {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var point = Point2D.create(CoordinatesType.HOMOGENEOUS_COORDINATES, new double[]{6.0, 8.0, 2.0});
        final var result = Point2D.create();
        conic.closestPoint(point, result, 1e-12);

        assertEquals(6.0, point.getHomX(), 0.0);
        assertEquals(8.0, point.getHomY(), 0.0);
        assertEquals(2.0, point.getHomW(), 0.0);
        assertEquals(0.6, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.8, result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenAxisAlignedEllipse_returnsExpectedPoint() throws DegenerateConicException {
        // x^2/9 + y^2/4 = 1
        final var conic = new Conic(1.0 / 9.0, 0.0, 1.0 / 4.0, 0.0, 0.0, -1.0);

        // points on the axes
        assertEquals(1.0, conic.getShortestDistance(inhom(4.0, 0.0)), ABSOLUTE_ERROR);
        assertEquals(1.0, conic.getShortestDistance(inhom(-4.0, 0.0)), ABSOLUTE_ERROR);
        assertEquals(1.0, conic.getShortestDistance(inhom(0.0, 3.0)), ABSOLUTE_ERROR);
        assertEquals(1.0, conic.getShortestDistance(inhom(0.0, -3.0)), ABSOLUTE_ERROR);
        assertEquals(0.0, conic.getShortestDistance(inhom(3.0, 0.0)), ABSOLUTE_ERROR);

        final var closest = conic.getClosestPoint(inhom(5.0, 0.0));
        assertEquals(3.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, closest.getInhomY(), ABSOLUTE_ERROR);

        // inside, on the major axis far from the center: closest is the vertex
        assertEquals(0.5, conic.getShortestDistance(inhom(2.5, 0.0)), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenEberlyEllipse_returnsPublishedSolution() throws DegenerateConicException {
        // Worked example from D. Eberly, "Distance from a Point to an Ellipse, an
        // Ellipsoid, or a Hyperellipsoid", Geometric Tools,
        // https://www.geometrictools.com/Documentation/DistancePointEllipseEllipsoid.pdf
        // Ellipse x^2/9 + y^2/4 = 1 (semi-axes 3 and 2).
        final var conic = new Conic(1.0 / 9.0, 0.0, 1.0 / 4.0, 0.0, 0.0, -1.0);

        // query point (1, 0): inside the ellipse on the major axis, where the
        // nearest points are (9/5, +-1.6) at distance 2 * sqrt(1 - 1/5)
        // (distance to the focal-type region of the evolute)
        final var expected = 2.0 * Math.sqrt(1.0 - 1.0 / 5.0);
        assertEquals(1.78885438199983, expected, 1e-12);

        final var point = inhom(1.0, 0.0);
        assertEquals(expected, conic.getShortestDistance(point), ABSOLUTE_ERROR);
        final var closest = conic.getClosestPoint(point);
        assertEquals(9.0 / 5.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.6, Math.abs(closest.getInhomY()), ABSOLUTE_ERROR);

        // query at the origin: distance is the minor semi-axis, closest (0, +-2)
        final var origin = inhom(0.0, 0.0);
        assertEquals(2.0, conic.getShortestDistance(origin), ABSOLUTE_ERROR);
        final var closestOrigin = conic.getClosestPoint(origin);
        assertEquals(0.0, closestOrigin.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(2.0, Math.abs(closestOrigin.getInhomY()), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenParabola_returnsExpectedPoint() throws DegenerateConicException {
        // y = x^2  <=>  x^2 - y = 0
        final var conic = new Conic(1.0, 0.0, 0.0, 0.0, -0.5, 0.0);

        // point on the axis of symmetry above the vertex
        // closest points satisfy x = +-sqrt(t - 1/2) for p = (0, t), t > 1/2
        final var t = 3.0;
        final var x = Math.sqrt(t - 0.5);
        var closest = conic.getClosestPoint(inhom(0.0, t));
        assertEquals(x, Math.abs(closest.getInhomX()), ABSOLUTE_ERROR);
        assertEquals(x * x, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(Math.hypot(x, x * x - t), conic.getShortestDistance(inhom(0.0, t)), ABSOLUTE_ERROR);

        // point below the vertex: closest is the vertex
        closest = conic.getClosestPoint(inhom(0.0, -2.0));
        assertEquals(0.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(2.0, conic.getShortestDistance(inhom(0.0, -2.0)), ABSOLUTE_ERROR);

        // point (2, 0): stationary condition 2 x^3 + (1 - 2 y_p) x - x_p = 0
        // -> 2x^3 + x - 2 = 0
        closest = conic.getClosestPoint(inhom(2.0, 0.0));
        final var cx = closest.getInhomX();
        assertEquals(0.0, 2.0 * cx * cx * cx + cx - 2.0, ABSOLUTE_ERROR);
        assertEquals(cx * cx, closest.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void getClosestPoint_whenHyperbola_returnsExpectedPoint() throws DegenerateConicException {
        // xy = 1  <=>  2 * 0.5 xy - 1 = 0
        final var conic = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -1.0);

        // by symmetry, points on the line y = x close to a vertex (closer than
        // the radius of curvature sqrt(2)) have that vertex as closest point
        var closest = conic.getClosestPoint(inhom(1.5, 1.5));
        assertEquals(1.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.0, closest.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(Math.sqrt(0.5), conic.getShortestDistance(inhom(1.5, 1.5)), ABSOLUTE_ERROR);

        // beyond the center of curvature the closest points are off the diagonal
        assertEquals(bruteForceHyperbola(3.0, 3.0), conic.getShortestDistance(inhom(3.0, 3.0)), 1e-4);

        closest = conic.getClosestPoint(inhom(-0.5, -0.5));
        assertEquals(-1.0, closest.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-1.0, closest.getInhomY(), ABSOLUTE_ERROR);

        // origin: equidistant to both branches
        assertEquals(Math.sqrt(2.0), conic.getShortestDistance(inhom(0.0, 0.0)), ABSOLUTE_ERROR);

        // general point: brute force check
        final var point = inhom(2.0, -0.7);
        assertEquals(bruteForceHyperbola(2.0, -0.7), conic.getShortestDistance(point), 1e-4);
    }

    @Test
    void getClosestPoint_whenRotatedTranslatedEllipse_returnsExpectedPoint() throws CoincidentPointsException, DegenerateConicException {
        final var cx = 1.5;
        final var cy = -2.0;
        final var ra = 4.0;
        final var rb = 1.5;
        final var theta = Math.toRadians(30.0);
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);

        final var points = new Point2D[5];
        for (var i = 0; i < points.length; i++) {
            final var t = 0.7 * i + 0.3;
            final var ex = ra * Math.cos(t);
            final var ey = rb * Math.sin(t);
            points[i] = inhom(cx + cos * ex - sin * ey, cy + sin * ex + cos * ey);
        }
        final var conic = new Conic(points[0], points[1], points[2], points[3], points[4]);

        // point along the (rotated) major axis, outside the ellipse
        final var px = cx + cos * 6.0;
        final var py = cy + sin * 6.0;
        assertEquals(2.0, conic.getShortestDistance(inhom(px, py)), 1e-6);
        final var closest = conic.getClosestPoint(inhom(px, py));
        assertEquals(cx + cos * ra, closest.getInhomX(), 1e-6);
        assertEquals(cy + sin * ra, closest.getInhomY(), 1e-6);

        // arbitrary point
        assertEquals(bruteForceEllipse(cx, cy, ra, rb, theta, 5.0, 3.0),
                conic.getShortestDistance(inhom(5.0, 3.0)), 1e-4);
    }

    @Test
    void getClosestPoint_whenRandomEllipses_satisfiesClosestPointProperties() throws DegenerateConicException {
        final var randomizer = new UniformRandomizer();

        for (var n = 0; n < 50; n++) {
            final var cx = randomizer.nextDouble(-5.0, 5.0);
            final var cy = randomizer.nextDouble(-5.0, 5.0);
            final var ra = randomizer.nextDouble(1.0, 5.0);
            final var rb = randomizer.nextDouble(1.0, 5.0);
            final var theta = randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES) * Math.PI / 180.0;
            final var px = randomizer.nextDouble(-10.0, 10.0);
            final var py = randomizer.nextDouble(-10.0, 10.0);

            final var conic = ellipse(cx, cy, ra, rb, theta, 1.0);
            final var point = inhom(px, py);

            final var closest = conic.getClosestPoint(point);
            final var distance = conic.getShortestDistance(point);

            // point is not mutated
            assertEquals(px, point.getInhomX(), 0.0);
            assertEquals(py, point.getInhomY(), 0.0);

            // closest point is locus
            assertTrue(conic.isLocus(closest, 1e-5));

            // distance matches the point to closest point distance
            assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);

            // no sampled point is closer
            final var brute = bruteForceEllipse(cx, cy, ra, rb, theta, px, py);
            assertTrue(distance <= brute + 1e-6);
            assertEquals(brute, distance, 1e-3);

            // invariance to scaling
            final var scale = randomizer.nextDouble(0.1, 10.0) * (randomizer.nextBoolean() ? 1.0 : -1.0);
            final var scaled = ellipse(cx, cy, ra, rb, theta, scale);
            assertEquals(distance, scaled.getShortestDistance(point), 1e-5);
            final var scaledClosest = scaled.getClosestPoint(point);
            assertEquals(closest.getInhomX(), scaledClosest.getInhomX(), 1e-4);
            assertEquals(closest.getInhomY(), scaledClosest.getInhomY(), 1e-4);
        }
    }

    @Test
    void getClosestPoint_whenRandomParabolasAndHyperbolas_satisfiesClosestPointProperties()
            throws DegenerateConicException {
        final var randomizer = new UniformRandomizer();

        for (var i = 0; i < 50; i++) {
            final var k = randomizer.nextDouble(0.3, 3.0);
            final var px = randomizer.nextDouble(-4.0, 4.0);
            final var py = randomizer.nextDouble(-4.0, 4.0);

            final var point = inhom(px, py);

            // parabola y = k x^2
            final var parabola = new Conic(k, 0.0, 0.0, 0.0, -0.5, 0.0);
            var closest = parabola.getClosestPoint(point);
            var distance = parabola.getShortestDistance(point);
            assertEquals(k * closest.getInhomX() * closest.getInhomX(), closest.getInhomY(), 1e-5);
            assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);
            var brute = bruteForceCurve(x -> k * x * x, px, py, -40.0, 40.0);
            assertTrue(distance <= brute + 1e-6);
            assertEquals(brute, distance, 1e-5);

            // hyperbola x y = k (the branch in the third quadrant is the point reflection of the first one)
            final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -k);
            closest = hyperbola.getClosestPoint(point);
            distance = hyperbola.getShortestDistance(point);
            assertEquals(k, closest.getInhomX() * closest.getInhomY(), 1e-5);
            assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);
            brute = Math.min(bruteForceCurve(x -> k / x, px, py, 0.001, 100.0),
                    bruteForceCurve(x -> k / x, -px, -py, 0.001, 100.0));
            assertTrue(distance <= brute + 1e-6);
            assertEquals(brute, distance, 1e-5);
        }
    }

    @Test
    void getClosestPoint_whenLambdaPolynomialRootsDoNotConvergeDirectly_returnsClosestPoint()
            throws DegenerateConicException {
        // Laguerre's method does not converge for the polynomial in lambda of this configuration (the failure
        // depends on the sign and scale of the conic matrix), but it does for the polynomial with reversed
        // coefficients
        final var cx = -4.5533877105230450;
        final var cy = -4.2046038316246160;
        final var ra = 2.0122569827019587;
        final var rb = 1.7752077434658529;
        final var theta = 2.7611805934962614;
        final var point = inhom(-2.2207718846818487, 0.87174650757156870);

        final var expectedDistance = bruteForceEllipse(cx, cy, ra, rb, theta, point.getInhomX(), point.getInhomY());
        for (final var scale : new double[]{1.0, -1.0, 3.0}) {
            final var conic = ellipse(cx, cy, ra, rb, theta, scale);

            final var closest = conic.getClosestPoint(point);

            assertEquals(-3.7974749891832404, closest.getInhomX(), 1e-6);
            assertEquals(-2.597615318532773, closest.getInhomY(), 1e-6);
            assertEquals(expectedDistance, conic.getShortestDistance(point), 1e-4);
        }
    }

    @Test
    void getClosestPoint_whenPointIsVeryCloseToHyperbolaAxis_returnsClosestPoint() throws DegenerateConicException {
        // x y = k with a point at 1e-5 of its symmetry axis y = -x, where the roots of the polynomial in lambda
        // are almost double
        final var k = 2.7130575986465604;
        final var px = -2.2499122188315273;
        final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -k);
        final var point = inhom(px, -px + 1e-5);

        final var closest = hyperbola.getClosestPoint(point);
        final var distance = hyperbola.getShortestDistance(point);

        assertEquals(k, closest.getInhomX() * closest.getInhomY(), 1e-5);
        assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);
        final var brute = Math.min(bruteForceCurve(x -> k / x, point.getInhomX(), point.getInhomY(), 0.001, 100.0),
                bruteForceCurve(x -> k / x, -point.getInhomX(), -point.getInhomY(), 0.001, 100.0));
        assertEquals(brute, distance, 1e-5);
    }

    @ParameterizedTest
    @ValueSource(doubles = {1e-6, 1e-9, 0.0})
    void getClosestPoint_whenPointIsNearHyperbolaAxis_returnsClosestPoint(final double offset)
            throws DegenerateConicException {
        // x y = k with a point at "offset" of its symmetry axis y = -x, where the closest point is not unique
        final var k = 2.7;
        final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -k);
        final var point = inhom(-2.25, 2.25 + offset);

        final var closest = hyperbola.getClosestPoint(point);
        final var distance = hyperbola.getShortestDistance(point);

        assertEquals(k, closest.getInhomX() * closest.getInhomY(), 1e-5);
        assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);
        final var brute = Math.min(bruteForceCurve(x -> k / x, point.getInhomX(), point.getInhomY(), 0.001, 100.0),
                bruteForceCurve(x -> k / x, -point.getInhomX(), -point.getInhomY(), 0.001, 100.0));
        assertEquals(brute, distance, 1e-5);
    }

    @ParameterizedTest
    @ValueSource(doubles = {1e-6, 1e-9, 0.0})
    void getClosestPoint_whenPointIsNearEllipseMajorAxis_returnsClosestPoint(final double offset)
            throws DegenerateConicException {
        // point inside the evolute segment of the major axis (|u| < (ra^2 - rb^2) / ra), where the closest point is
        // not unique
        assertClosestPointOnEllipse(0.0, 0.0, 4.0, 1.5, 0.0, 1.0, offset);
        assertClosestPointOnEllipse(0.0, 0.0, 4.0, 1.5, 0.0, 0.0, offset);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), 1.0, offset);
        assertClosestPointOnEllipse(-2.0, 3.0, 3.0, 0.5, Math.toRadians(-70.0), -1.5, offset);
    }

    @ParameterizedTest
    @ValueSource(doubles = {1e-6, 1e-9, 0.0})
    void getClosestPoint_whenPointIsNearEllipseMinorAxis_returnsClosestPoint(final double offset)
            throws DegenerateConicException {
        // points on the minor axis (offset along the major axis direction), inside and outside the ellipse
        assertClosestPointOnEllipse(0.0, 0.0, 4.0, 1.5, 0.0, offset, 0.5);
        assertClosestPointOnEllipse(0.0, 0.0, 4.0, 1.5, 0.0, offset, 3.0);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), offset, 0.5);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), offset, -3.0);
    }

    @Test
    void getClosestPoint_whenPointIsExactlyOnEllipseAxes_returnsClosestPoint() throws DegenerateConicException {
        assertClosestPointOnEllipse(0.0, 0.0, 4.0, 1.5, 0.0, 0.0, 0.0);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), 0.0, 0.0);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), 2.0, 0.0);
        assertClosestPointOnEllipse(1.5, -0.5, 4.0, 1.5, Math.toRadians(30.0), 0.0, 0.7);
    }

    @ParameterizedTest
    @ValueSource(doubles = {1e-6, 1e-9, 0.0})
    void getShortestDistance_whenPointIsNearScaledAndTranslatedHyperbolaAxis_isScaleIndependent(final double offset)
            throws DegenerateConicException {
        final var k = 2.7;
        final var expected = Math.min(bruteForceCurve(x -> k / x, -2.25, 2.25 + offset, 0.001, 100.0),
                bruteForceCurve(x -> k / x, 2.25, -2.25 - offset, 0.001, 100.0));

        for (final var scale : new double[]{1.0, -1.0, 3.0}) {
            for (final var translation : new double[][]{{0.0, 0.0}, {5.0, -3.0}}) {
                final var tx = translation[0];
                final var ty = translation[1];
                // (x - tx)(y - ty) = k
                final var hyperbola = new Conic(0.0, 0.5 * scale, 0.0, -0.5 * ty * scale, -0.5 * tx * scale,
                        (tx * ty - k) * scale);
                final var point = inhom(tx - 2.25, ty + 2.25 + offset);

                final var distance = hyperbola.getShortestDistance(point);
                final var closest = hyperbola.getClosestPoint(point);

                assertEquals(expected, distance, 1e-5);
                assertEquals(distance, point.distanceTo(closest), ABSOLUTE_ERROR);
                assertEquals(k, (closest.getInhomX() - tx) * (closest.getInhomY() - ty), 1e-5);
            }
        }
    }

    @ParameterizedTest
    @ValueSource(doubles = {1e-6, 1e-9, 0.0})
    void getShortestDistance_whenPointIsNearScaledEllipseAxes_isScaleIndependent(final double offset)
            throws DegenerateConicException {
        final var theta = Math.toRadians(30.0);
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);
        for (final var scale : new double[]{1.0, -1.0, 3.0}) {
            final var ellipse = ellipse(1.5, -0.5, 4.0, 1.5, theta, scale);
            // near the major axis and near the minor axis
            for (final var uv : new double[][]{{1.0, offset}, {offset, 0.5}}) {
                final var px = 1.5 + cos * uv[0] - sin * uv[1];
                final var py = -0.5 + sin * uv[0] + cos * uv[1];
                final var point = inhom(px, py);

                assertEquals(bruteForceEllipse(1.5, -0.5, 4.0, 1.5, theta, px, py),
                        ellipse.getShortestDistance(point), 1e-4);
            }
        }
    }

    @Test
    void getClosestPoint_whenPointIsCenterOfHyperbola_returnsPointOnConic() throws DegenerateConicException {
        // hard case with both coordinates of the query point null in the canonical frame
        final var k = 2.7;
        final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -k);

        final var closest = hyperbola.getClosestPoint(inhom(0.0, 0.0));

        assertEquals(k, closest.getInhomX() * closest.getInhomY(), 1e-5);
        assertEquals(Math.sqrt(2.0 * k), closest.distanceTo(inhom(0.0, 0.0)), 1e-5);
    }

    @Test
    void getClosestPoint_whenPointIsNearAxisOfDegenerateConics_stillThrowsDegenerateConicException() {
        final var point = inhom(1.0, 1.0 + 1e-9);
        final var linePair = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, 0.0);
        final var imaginary = new Conic(1.0, 0.0, 2.0, 0.0, 0.0, 1.0);
        final var nan = new Conic(Double.NaN, 0.0, 1.0, 0.0, 0.0, -1.0);

        assertThrows(DegenerateConicException.class, () -> linePair.getClosestPoint(point));
        assertThrows(DegenerateConicException.class, () -> imaginary.getClosestPoint(point));
        assertThrows(DegenerateConicException.class, () -> nan.getClosestPoint(point));
        assertThrows(DegenerateConicException.class, () -> imaginary.getShortestDistance(point));
    }

    @Test
    void computeClosestPointInCanonicalFrame_whenNoCandidateIsOnConic_throwsDegenerateConicException() {
        // x^2 + 2 y^2 + 1 = 0 has no real points, so every candidate is rejected
        final var conic = new double[]{1.0, 0.0, 2.0, 0.0, 0.0, 1.0};

        assertThrows(DegenerateConicException.class,
                () -> Conic.computeClosestPointInCanonicalFrame(1e-9, 0.0, conic, 1e-9));
    }

    @Test
    void computeClosestPointInCanonicalFrame_whenConicIsNull_throwsDegenerateConicException() {
        final var conic = new double[]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        assertThrows(DegenerateConicException.class,
                () -> Conic.computeClosestPointInCanonicalFrame(1.0, 1.0, conic, 1e-9));
    }

    @Test
    void computeClosestPointInCanonicalFrame_whenPointIsNearAxisWithinHardCaseThreshold_returnsPointOnConic()
            throws DegenerateConicException {
        // ellipse x^2 / 4 + y^2 - 1 = 0 and points at 5e-7 (relaxed hard case gate), 1e-9 and 0 from its major axis
        final var conic = new double[]{0.25, 0.0, 1.0, 0.0, 0.0, -1.0};
        for (final var offset : new double[]{5e-7, 1e-9, 0.0}) {
            final var x = Conic.computeClosestPointInCanonicalFrame(0.5, offset, conic, 1e-9);

            assertEquals(1.0, x[0] * x[0] / 4.0 + x[1] * x[1], 1e-6);
            assertEquals(bruteForceEllipse(0.0, 0.0, 2.0, 1.0, 0.0, 0.5, offset),
                    Math.hypot(x[0] - 0.5, x[1] - offset), 1e-4);
        }
    }

    @Test
    void addCandidate_whenCandidateIsFarFromBest_isIgnored() {
        // addCandidate tests use no rotation (cs = 1, sn = 0) and the query point at the origin
        final var best = new double[]{1.0, 0.0, 0.25};

        Conic.addCandidate(-1.0, 0.0, 1.0, 0.0, 0.0, 0.0, null, false, best);

        assertArrayEquals(new double[]{1.0, 0.0, 0.25}, best, 0.0);
    }

    @Test
    void addCandidate_whenUnverifiedCandidateIsCloser_replacesBest() {
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        Conic.addCandidate(1.0, 0.5, 1.0, 0.0, 0.0, 0.0, null, false, best);

        assertArrayEquals(new double[]{1.0, 0.5, 1.25}, best, 0.0);
    }

    @Test
    void addCandidate_whenCandidateIsNotFinite_isDiscarded() {
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        Conic.addCandidate(Double.POSITIVE_INFINITY, 0.0, 1.0, 0.0, 0.0, 0.0, null, false, best);
        Conic.addCandidate(0.0, Double.NaN, 1.0, 0.0, 0.0, 0.0, null, false, best);

        assertTrue(Double.isNaN(best[0]));
        assertEquals(Double.POSITIVE_INFINITY, best[2], 0.0);
    }

    @Test
    void addCandidate_whenCandidateIsOnConic_isAcceptedWithoutProjection() {
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        Conic.addCandidate(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, UNIT_CIRCLE, true, best);

        assertArrayEquals(new double[]{1.0, 0.0, 1.0}, best, 0.0);
    }

    @Test
    void addCandidate_whenCandidateIsNearConic_isProjectedOntoConic() {
        // typical near-double root: accurate to about 1e-4, residual above threshold but small displacement
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        Conic.addCandidate(1.0001, 0.0, 1.0, 0.0, 0.0, 0.0, UNIT_CIRCLE, true, best);

        // projection stops as soon as the residual is within the threshold
        assertEquals(1.0, best[0], 1e-5);
        assertTrue(best[0] < 1.0001);
        assertEquals(0.0, best[1], 0.0);
        assertEquals(best[0] * best[0], best[2], 0.0);
    }

    @Test
    void addCandidate_whenProjectionDisplacementIsTooLarge_rejectsCandidate() {
        // a wrong root, 1% away from the conic: it could be projected, but the correction is too large
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        Conic.addCandidate(1.01, 0.0, 1.0, 0.0, 0.0, 0.0, UNIT_CIRCLE, true, best);

        assertTrue(Double.isNaN(best[0]));
        assertEquals(Double.POSITIVE_INFINITY, best[2], 0.0);
    }

    @Test
    void addCandidate_whenGradientVanishes_rejectsCandidate() {
        // f != 0 only: no point satisfies the equation and its gradient is null
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        final var params = new double[]{0.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        Conic.addCandidate(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, params, true, best);

        assertTrue(Double.isNaN(best[0]));
    }

    @Test
    void addCandidate_whenGradientIsNotFinite_rejectsCandidate() {
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        final var params = new double[]{Double.MAX_VALUE, 0.0, 1.0, 0.0, 0.0, -1.0};
        Conic.addCandidate(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, params, true, best);

        assertTrue(Double.isNaN(best[0]));
    }

    @Test
    void addCandidate_whenProjectionDoesNotConverge_rejectsCandidate() {
        // x^2 + 1 = 0 has no real solution: Newton steps never reach the conic
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        final var params = new double[]{1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        Conic.addCandidate(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, params, true, best);

        assertTrue(Double.isNaN(best[0]));
    }

    @Test
    void polishRoot_whenRootIsSimple_convergesToRoot() {
        // (x - 2)(x + 3) = x^2 + x - 6
        final var poly = new double[]{-6.0, 1.0, 1.0};

        assertEquals(2.0, Conic.polishRoot(poly, 2.1), 1e-15);
        assertEquals(-3.0, Conic.polishRoot(poly, -2.9), 1e-15);
    }

    @Test
    void polishRoot_whenRootIsZero_returnsZero() {
        // x (x - 1) = x^2 - x
        final var poly = new double[]{0.0, -1.0, 1.0};

        assertEquals(0.0, Conic.polishRoot(poly, 0.0), 0.0);
        assertEquals(0.0, Conic.polishRoot(poly, 1e-9), 1e-15);
    }

    @Test
    void polishRoot_whenNewtonStepOvershoots_keepsBestEstimate() {
        // x^3 - 2 x + 2: Newton cycles between 0 and 1 (p(0) = 2, p(1) = 1), so the step from 1 back to 0
        // increases the residual and must be rejected
        final var poly = new double[]{2.0, -2.0, 0.0, 1.0};

        assertEquals(1.0, Conic.polishRoot(poly, 0.0), 0.0);
    }

    @Test
    void polishRoot_whenDerivativeVanishes_returnsInitialEstimate() {
        // x^2 + 1 has a zero derivative at 0
        final var poly = new double[]{1.0, 0.0, 1.0};

        assertEquals(0.0, Conic.polishRoot(poly, 0.0), 0.0);
    }

    @Test
    void polishRoot_whenStepIsNotFinite_returnsInitialEstimate() {
        // derivative underflows to a subnormal value, so the Newton step overflows
        final var poly = new double[]{1e300, Double.MIN_VALUE};

        assertEquals(0.0, Conic.polishRoot(poly, 0.0), 0.0);
    }

    @Test
    void getClosestPoint_whenConicIsResizedAndTranslated_returnsEquivalentPoint() throws DegenerateConicException {
        final var randomizer = new UniformRandomizer();
        final var sizes = new double[]{1e-6, 1e-4, 1e-2, 1.0, 1e2, 1e3, 1e4, 1e6};

        for (final var size : sizes) {
            // circle and axis aligned ellipse centered at origin, point on major axis:
            // closest point is the vertex (size, 0) at distance size
            final var circle = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -size * size);
            final var ellipse = new Conic(1.0, 0.0, 4.0, 0.0, 0.0, -size * size);
            final var onAxis = inhom(2.0 * size, 0.0);
            assertEquals(size, circle.getShortestDistance(onAxis), 1e-9 * size);
            assertEquals(size, ellipse.getShortestDistance(onAxis), 1e-9 * size);
            final var vertex = ellipse.getClosestPoint(onAxis);
            assertEquals(size, vertex.getInhomX(), 1e-9 * size);
            assertEquals(0.0, vertex.getInhomY(), 1e-9 * size);

            // parabola y = x^2 / size, point (0, 2 * size): closest points have
            // x^2 = 1.5 * size^2 and distance sqrt(1.75) * size
            final var parabola = new Conic(1.0 / size, 0.0, 0.0, 0.0, -0.5, 0.0);
            assertEquals(Math.sqrt(1.75) * size, parabola.getShortestDistance(inhom(0.0, 2.0 * size)),
                    1e-8 * size);

            // hyperbola x y = size^2, point at origin: closest points are
            // (size, size) and (-size, -size)
            final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -size * size);
            assertEquals(Math.sqrt(2.0) * size, hyperbola.getShortestDistance(inhom(0.0, 0.0)), 1e-9 * size);

            // random rotated and translated ellipses: results scale with the conic
            for (var n = 0; n < 10; n++) {
                final var cx = randomizer.nextDouble(-5.0, 5.0);
                final var cy = randomizer.nextDouble(-5.0, 5.0);
                final var ra = randomizer.nextDouble(1.0, 5.0);
                final var rb = randomizer.nextDouble(1.0, 5.0);
                final var theta = randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES) * Math.PI / 180.0;
                final var px = randomizer.nextDouble(-10.0, 10.0);
                final var py = randomizer.nextDouble(-10.0, 10.0);

                final var unit = ellipse(cx, cy, ra, rb, theta, 1.0);
                final var scaled = ellipse(size * cx, size * cy, size * ra, size * rb, theta, 1.0);
                final var expected = unit.getShortestDistance(inhom(px, py));
                assertEquals(size * expected, scaled.getShortestDistance(inhom(size * px, size * py)),
                        1e-7 * size);
            }
        }

        // unit circle and ellipse far away from the origin
        final var t = 1e4;
        final var farCircle = new Conic(1.0, 0.0, 1.0, -t, -t, 2.0 * t * t - 1.0);
        assertEquals(1.0, farCircle.getShortestDistance(inhom(t + 2.0, t)), 1e-6);
        final var farEllipse = ellipse(t, t, 2.0, 1.0, Math.toRadians(30.0), 1.0);
        final var nearEllipse = ellipse(0.0, 0.0, 2.0, 1.0, Math.toRadians(30.0), 1.0);
        assertEquals(nearEllipse.getShortestDistance(inhom(1.0, 3.0)),
                farEllipse.getShortestDistance(inhom(t + 1.0, t + 3.0)), 1e-6);

        // degenerate conics are still detected at any size
        for (final var size : sizes) {
            final var point = inhom(2.0 * size, size);
            final var linePair = new Conic(1.0, 0.0, -1.0, 0.0, 0.0, 0.0);
            assertThrows(DegenerateConicException.class, () -> linePair.getShortestDistance(point));
            // parallel lines y = +-size
            final var parallelLines = new Conic(0.0, 0.0, 1.0, 0.0, 0.0, -size * size);
            assertThrows(DegenerateConicException.class, () -> parallelLines.getShortestDistance(point));
            // imaginary circle
            final var imaginary = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, size * size);
            assertThrows(DegenerateConicException.class, () -> imaginary.getShortestDistance(point));
            // single point at (size, size)
            final var singlePoint = new Conic(1.0, 0.0, 1.0, -size, -size, 2.0 * size * size);
            assertThrows(DegenerateConicException.class, () -> singlePoint.getShortestDistance(point));
        }
    }

    @Test
    void getClosestPoint_whenDegenerateConicOrInvalidArguments_throwsException() {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var point = inhom(2.0, 0.0);
        final var result = Point2D.create();

        assertThrows(IllegalArgumentException.class, () -> conic.getClosestPoint(point, -1.0));
        assertThrows(IllegalArgumentException.class, () -> conic.getShortestDistance(point, -1.0));
        assertThrows(IllegalArgumentException.class, () -> conic.closestPoint(point, result, -1.0));

        final var infinite = Point2D.create(CoordinatesType.HOMOGENEOUS_COORDINATES, new double[]{1.0, 0.0, 0.0});
        assertThrows(IllegalArgumentException.class, () -> conic.getClosestPoint(infinite));
        assertThrows(IllegalArgumentException.class, () -> conic.getShortestDistance(infinite));

        // line pair x^2 - y^2 = 0
        final var linePair = new Conic(1.0, 0.0, -1.0, 0.0, 0.0, 0.0);
        assertThrows(DegenerateConicException.class, () -> linePair.getClosestPoint(point));
        assertThrows(DegenerateConicException.class, () -> linePair.getShortestDistance(point));

        // single point x^2 + y^2 = 0
        final var singlePoint = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, 0.0);
        assertThrows(DegenerateConicException.class, () -> singlePoint.getClosestPoint(point));

        // double line x^2 = 0
        final var doubleLine = new Conic(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertThrows(DegenerateConicException.class, () -> doubleLine.getClosestPoint(point));

        // zero conic
        final var zero = new Conic();
        assertThrows(DegenerateConicException.class, () -> zero.getClosestPoint(point));

        // imaginary ellipse x^2 + y^2 + 1 = 0
        final var imaginary = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, 1.0);
        assertThrows(DegenerateConicException.class, () -> imaginary.getClosestPoint(point));
        assertThrows(DegenerateConicException.class, () -> imaginary.getShortestDistance(point));
    }

    @Test
    void getIntersections_whenUnitCircle_returnsExpectedPoints() throws NoIntersectionException {
        // x^2 + y^2 - 1 = 0
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var sqrt3over2 = Math.sqrt(3.0) / 2.0;
        final var sqrt2over2 = Math.sqrt(2.0) / 2.0;

        // secant line y = 0.5 meets the circle at (+-sqrt(3)/2, 0.5)
        var points = conic.getIntersections(new Line2D(0.0, 1.0, -0.5));
        assertHomogeneousPoints(points, new double[]{-sqrt3over2, 0.5, 1.0}, new double[]{sqrt3over2, 0.5, 1.0});
        points = conic.getIntersections(new Line2D(0.0, 1.0, -0.5), 1e-9);
        assertHomogeneousPoints(points, new double[]{-sqrt3over2, 0.5, 1.0}, new double[]{sqrt3over2, 0.5, 1.0});

        // tangent line y = 1 touches the circle at (0, 1)
        points = conic.getIntersections(new Line2D(0.0, 1.0, -1.0));
        assertHomogeneousPoints(points, new double[]{0.0, 1.0, 1.0});

        // tangent line x = -1 touches the circle at (-1, 0)
        points = conic.getIntersections(new Line2D(1.0, 0.0, 1.0));
        assertHomogeneousPoints(points, new double[]{-1.0, 0.0, 1.0});

        // external line y = 2
        final var external = new Line2D(0.0, 1.0, -2.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external));
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external, 1e-9));

        // lines through the center
        points = conic.getIntersections(new Line2D(1.0, -1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{-sqrt2over2, -sqrt2over2, 1.0},
                new double[]{sqrt2over2, sqrt2over2, 1.0});
        points = conic.getIntersections(new Line2D(0.0, 1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{-1.0, 0.0, 1.0}, new double[]{1.0, 0.0, 1.0});

        // the returned points are homogeneous and can be normalized to inhomogeneous coordinates
        for (final var point : points) {
            assertInstanceOf(HomogeneousPoint2D.class, point);
            assertFalse(((HomogeneousPoint2D) point).isAtInfinity());
        }

        // line scaled by a negative factor gives the same result
        points = conic.getIntersections(new Line2D(0.0, -4.0, 2.0));
        assertHomogeneousPoints(points, new double[]{-sqrt3over2, 0.5, 1.0}, new double[]{sqrt3over2, 0.5, 1.0});

        // translated and scaled circle (x - 2)^2 + (y + 3)^2 = 4 and the line x = 2
        final var translated = new Conic(1.0, 0.0, 1.0, -2.0, 3.0, 9.0);
        points = translated.getIntersections(new Line2D(1.0, 0.0, -2.0));
        assertHomogeneousPoints(points, new double[]{2.0, -5.0, 1.0}, new double[]{2.0, -1.0, 1.0});
    }

    @Test
    void getIntersections_whenAxisAlignedEllipse_returnsExpectedPoints() throws NoIntersectionException {
        // x^2 / 4 + y^2 = 1
        final var conic = new Conic(0.25, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var sqrt3over2 = Math.sqrt(3.0) / 2.0;

        // secant x = 1
        var points = conic.getIntersections(new Line2D(1.0, 0.0, -1.0));
        assertHomogeneousPoints(points, new double[]{1.0, -sqrt3over2, 1.0}, new double[]{1.0, sqrt3over2, 1.0});

        // tangent x = 2 and y = -1
        points = conic.getIntersections(new Line2D(1.0, 0.0, -2.0));
        assertHomogeneousPoints(points, new double[]{2.0, 0.0, 1.0});
        points = conic.getIntersections(new Line2D(0.0, 1.0, 1.0));
        assertHomogeneousPoints(points, new double[]{0.0, -1.0, 1.0});

        // external x = 3
        final var external = new Line2D(1.0, 0.0, -3.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external));

        // through the center: y = x / 2 meets the ellipse at (+-sqrt(2), +-sqrt(2) / 2)
        points = conic.getIntersections(new Line2D(1.0, -2.0, 0.0));
        final var sqrt2 = Math.sqrt(2.0);
        assertHomogeneousPoints(points, new double[]{-sqrt2, -sqrt2 / 2.0, 1.0},
                new double[]{sqrt2, sqrt2 / 2.0, 1.0});

        // the major axis meets the ellipse at its vertices
        points = conic.getIntersections(new Line2D(0.0, 1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{-2.0, 0.0, 1.0}, new double[]{2.0, 0.0, 1.0});
    }

    @Test
    void getIntersections_whenParabola_returnsExpectedPoints() throws NoIntersectionException {
        // y = x^2 <=> x^2 - y = 0
        final var conic = new Conic(1.0, 0.0, 0.0, 0.0, -0.5, 0.0);

        // secant y = x + 2 meets the parabola at (2, 4) and (-1, 1)
        var points = conic.getIntersections(new Line2D(1.0, -1.0, 2.0));
        assertHomogeneousPoints(points, new double[]{2.0, 4.0, 1.0}, new double[]{-1.0, 1.0, 1.0});

        // tangent line at (1, 1): y = 2x - 1
        points = conic.getIntersections(new Line2D(2.0, -1.0, -1.0));
        assertHomogeneousPoints(points, new double[]{1.0, 1.0, 1.0});

        // tangent line at the vertex
        points = conic.getIntersections(new Line2D(0.0, 1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{0.0, 0.0, 1.0});

        // external line y = -1
        final var external = new Line2D(0.0, 1.0, 1.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external));

        // vertical line x = 1 (parallel to the axis) meets the parabola at (1, 1) and at the point at infinity
        // in the direction of the axis (0, 1, 0)
        points = conic.getIntersections(new Line2D(1.0, 0.0, -1.0));
        assertHomogeneousPoints(points, new double[]{1.0, 1.0, 1.0}, new double[]{0.0, 1.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));

        // the axis itself x = 0 meets the parabola at the vertex and at infinity
        points = conic.getIntersections(new Line2D(1.0, 0.0, 0.0));
        assertHomogeneousPoints(points, new double[]{0.0, 0.0, 1.0}, new double[]{0.0, 1.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));

        // the line at infinity is tangent to the parabola at the point at infinity of its axis
        points = conic.getIntersections(new Line2D(0.0, 0.0, 1.0));
        assertHomogeneousPoints(points, new double[]{0.0, 1.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));
    }

    @Test
    void getIntersections_whenHyperbola_returnsExpectedPoints() throws NoIntersectionException {
        // x * y = 1 <=> 2 * 0.5 * x * y - 1 = 0
        final var conic = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -1.0);

        // secant through the origin y = x meets the branches at (1, 1) and (-1, -1)
        var points = conic.getIntersections(new Line2D(1.0, -1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{1.0, 1.0, 1.0}, new double[]{-1.0, -1.0, 1.0});

        // secant x + y = 2.5 meets the same branch at (2, 0.5) and (0.5, 2)
        points = conic.getIntersections(new Line2D(1.0, 1.0, -2.5));
        assertHomogeneousPoints(points, new double[]{2.0, 0.5, 1.0}, new double[]{0.5, 2.0, 1.0});

        // tangent line x + y = 2 at (1, 1)
        points = conic.getIntersections(new Line2D(1.0, 1.0, -2.0));
        assertHomogeneousPoints(points, new double[]{1.0, 1.0, 1.0});

        // line parallel to the asymptote y = 0: y = 2 meets at (0.5, 2) and at infinity (1, 0, 0)
        points = conic.getIntersections(new Line2D(0.0, 1.0, -2.0));
        assertHomogeneousPoints(points, new double[]{0.5, 2.0, 1.0}, new double[]{1.0, 0.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));

        // line parallel to the asymptote x = 0: x = -4 meets at (-4, -0.25) and at infinity (0, 1, 0)
        points = conic.getIntersections(new Line2D(1.0, 0.0, 4.0));
        assertHomogeneousPoints(points, new double[]{-4.0, -0.25, 1.0}, new double[]{0.0, 1.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));

        // the asymptotes themselves meet the hyperbola only at infinity (tangent at infinity)
        points = conic.getIntersections(new Line2D(0.0, 1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{1.0, 0.0, 0.0});
        assertEquals(1, countPointsAtInfinity(points));

        // line x + y = 0 passes between the branches and does not meet them
        final var missing = new Line2D(1.0, 1.0, 0.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(missing));

        // line x + y = 1 also passes between the branches
        final var missing2 = new Line2D(1.0, 1.0, -1.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(missing2));
    }

    @Test
    void getIntersections_whenRotatedTranslatedEllipse_returnsExpectedPoints() throws CoincidentPointsException, NoIntersectionException {
        final var cx = 1.5;
        final var cy = -2.0;
        final var ra = 4.0;
        final var rb = 1.5;
        final var theta = Math.toRadians(30.0);
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);

        final var samples = new Point2D[5];
        for (var i = 0; i < samples.length; i++) {
            final var t = 0.7 * i + 0.3;
            final var ex = ra * Math.cos(t);
            final var ey = rb * Math.sin(t);
            samples[i] = inhom(cx + cos * ex - sin * ey, cy + sin * ex + cos * ey);
        }
        final var conic = new Conic(samples[0], samples[1], samples[2], samples[3], samples[4]);

        // major axis through the center, meets the ellipse at its vertices
        final var center = inhom(cx, cy);
        final var axisPoint = inhom(cx + cos, cy + sin);
        final var majorAxis = new Line2D(center, axisPoint);
        var points = conic.getIntersections(majorAxis);
        assertHomogeneousPoints(points,
                new double[]{cx - cos * ra, cy - sin * ra, 1.0},
                new double[]{cx + cos * ra, cy + sin * ra, 1.0});

        // minor axis through the center, meets the ellipse at the co-vertices
        final var minorAxis = new Line2D(center, inhom(cx - sin, cy + cos));
        points = conic.getIntersections(minorAxis);
        assertHomogeneousPoints(points,
                new double[]{cx + sin * rb, cy - cos * rb, 1.0},
                new double[]{cx - sin * rb, cy + cos * rb, 1.0});

        // tangent at the vertex: line perpendicular to the major axis through the vertex
        final var vertex = inhom(cx + cos * ra, cy + sin * ra);
        final var tangent = new Line2D(vertex, inhom(cx + cos * ra - sin, cy + sin * ra + cos));
        points = conic.getIntersections(tangent, 1e-9);
        assertHomogeneousPoints(points, new double[]{cx + cos * ra, cy + sin * ra, 1.0});

        // external line parallel to the minor axis, beyond the vertex
        final var external = new Line2D(inhom(cx + cos * (ra + 1.0), cy + sin * (ra + 1.0)),
                inhom(cx + cos * (ra + 1.0) - sin, cy + sin * (ra + 1.0) + cos));
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external));

        // every returned point is locus of the conic and of the line
        assertLocus(conic, majorAxis, conic.getIntersections(majorAxis), LOCUS_THRESHOLD);
    }

    @Test
    void getIntersections_whenRandomConicsAndLines_returnsPointsOnBoth() throws NoIntersectionException {
        final var randomizer = new UniformRandomizer(new Random(SEED));

        var secants = 0;
        var externals = 0;
        var skipped = 0;
        for (var n = 0; n < 1000; n++) {
            // random conic passing through 5 random points (any type)
            final var samples = new Point2D[5];
            for (var i = 0; i < samples.length; i++) {
                samples[i] = inhom(randomizer.nextDouble(-5.0, 5.0), randomizer.nextDouble(-5.0, 5.0));
            }
            final Conic conic;
            try {
                conic = new Conic(samples[0], samples[1], samples[2], samples[3], samples[4]);
            } catch (final CoincidentPointsException ignore) {
                continue;
            }

            // random line through two random points
            final var ax = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var ay = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var bx = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var by = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var dx = bx - ax;
            final var dy = by - ay;
            final var line = lineThrough(ax, ay, bx, by, randomizer.nextDouble(0.1, 10.0));

            // independent reference: substitute (x, y) = (ax, ay) + t * (dx, dy) into the conic equation, which gives
            // qa * t^2 + qb * t + qc = 0, and solve it with the quadratic formula
            final var a = conic.getA();
            final var b = conic.getB();
            final var c = conic.getC();
            final var d = conic.getD();
            final var e = conic.getE();
            final var f = conic.getF();
            final var norm = Math.sqrt(a * a + c * c + f * f + 2.0 * (b * b + d * d + e * e));
            final var qa = (a * dx * dx + 2.0 * b * dx * dy + c * dy * dy) / norm / (dx * dx + dy * dy);
            final var qb = 2.0 * (a * ax * dx + b * (ax * dy + ay * dx) + c * ay * dy + d * dx + e * dy) / norm
                    / Math.hypot(dx, dy);
            final var qc = (a * ax * ax + 2.0 * b * ax * ay + c * ay * ay + 2.0 * d * ax + 2.0 * e * ay + f) / norm;
            final var discriminant = qb * qb - 4.0 * qa * qc;
            if (Math.abs(qa) < 1e-3 || Math.abs(discriminant) < 1e-6 * (qb * qb + Math.abs(4.0 * qa * qc))) {
                // line almost parallel to an asymptote or axis, or almost tangent: reference is ill-conditioned
                skipped++;
                continue;
            }

            final var conicBefore = conicParameters(conic);
            final var lineBefore = new double[]{line.getA(), line.getB(), line.getC()};

            if (discriminant < 0.0) {
                externals++;
                assertThrows(NoIntersectionException.class, () -> conic.getIntersections(line));
                assertArrayEquals(conicBefore, conicParameters(conic), 0.0);
                continue;
            }

            secants++;
            final var points = conic.getIntersections(line);

            // the conic and the line are not modified
            assertArrayEquals(conicBefore, conicParameters(conic), 0.0);
            assertArrayEquals(lineBefore, new double[]{line.getA(), line.getB(), line.getC()}, 0.0);

            // the number of points matches the sign of the discriminant
            assertEquals(2, points.length);

            // every point is locus of the conic and the line
            assertLocus(conic, line, points, LOCUS_THRESHOLD);

            // returned points agree with the reference roots (both finite, since qa != 0)
            final var sqrtDiscriminant = Math.sqrt(discriminant);
            final var t1 = (-qb - sqrtDiscriminant) / (2.0 * qa);
            final var t2 = (-qb + sqrtDiscriminant) / (2.0 * qa);
            final var length = Math.hypot(dx, dy);
            assertHomogeneousPoints(points,
                    new double[]{ax + t1 * dx / length, ay + t1 * dy / length, 1.0},
                    new double[]{ax + t2 * dx / length, ay + t2 * dy / length, 1.0});

            // invariance to scaling of the conic and of the line by nonzero factors (also negative)
            final var conicScale = randomizer.nextDouble(0.01, 100.0) * (randomizer.nextBoolean() ? 1.0 : -1.0);
            final var lineScale = randomizer.nextDouble(0.01, 100.0) * (randomizer.nextBoolean() ? 1.0 : -1.0);
            final var scaledConic = new Conic(conicScale * a, conicScale * b, conicScale * c, conicScale * d,
                    conicScale * e, conicScale * f);
            final var scaledLine = new Line2D(lineScale * lineBefore[0], lineScale * lineBefore[1],
                    lineScale * lineBefore[2]);
            final var scaledPoints = scaledConic.getIntersections(scaledLine);
            assertEquals(2, scaledPoints.length);
            assertHomogeneousPoints(scaledPoints, hom(points[0]), hom(points[1]));
        }

        // make sure the test is not vacuous
        assertTrue(secants > 100);
        assertTrue(externals > 100);
        assertTrue(skipped < 500);
    }

    @Test
    void getIntersections_whenLineCrossesEllipseInterior_returnsTwoPoints() throws NoIntersectionException {
        final var randomizer = new UniformRandomizer(new Random(SEED));

        for (var n = 0; n < 200; n++) {
            final var cx = randomizer.nextDouble(-5.0, 5.0);
            final var cy = randomizer.nextDouble(-5.0, 5.0);
            final var ra = randomizer.nextDouble(1.0, 5.0);
            final var rb = randomizer.nextDouble(1.0, 5.0);
            final var theta = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var scale = randomizer.nextDouble(0.1, 10.0) * (randomizer.nextBoolean() ? 1.0 : -1.0);
            final var conic = ellipse(cx, cy, ra, rb, theta, scale);

            // a line passing through the center always crosses the ellipse at two points
            final var angle = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var line = lineThrough(cx, cy, cx + Math.cos(angle), cy + Math.sin(angle),
                    randomizer.nextDouble(0.1, 10.0));

            final var points = conic.getIntersections(line);
            assertEquals(2, points.length);
            assertLocus(conic, line, points, LOCUS_THRESHOLD);

            // both points are symmetric with respect to the center
            final var p1 = inhomCoordinates(points[0]);
            final var p2 = inhomCoordinates(points[1]);
            assertEquals(2.0 * cx, p1[0] + p2[0], 1e-6);
            assertEquals(2.0 * cy, p1[1] + p2[1], 1e-6);

            // distance to the center matches the radius of the ellipse along that direction
            final var u = Math.cos(angle - theta);
            final var v = Math.sin(angle - theta);
            final var radius = 1.0 / Math.sqrt(u * u / (ra * ra) + v * v / (rb * rb));
            assertEquals(radius, Math.hypot(p1[0] - cx, p1[1] - cy), 1e-6);
            assertEquals(radius, Math.hypot(p2[0] - cx, p2[1] - cy), 1e-6);
        }
    }

    @Test
    void getIntersections_whenLineIsTangent_returnsTangentPoint() throws NoIntersectionException {
        final var randomizer = new UniformRandomizer(new Random(SEED));

        for (var n = 0; n < 200; n++) {
            final var cx = randomizer.nextDouble(-5.0, 5.0);
            final var cy = randomizer.nextDouble(-5.0, 5.0);
            final var ra = randomizer.nextDouble(1.0, 5.0);
            final var rb = randomizer.nextDouble(1.0, 5.0);
            final var theta = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var conic = ellipse(cx, cy, ra, rb, theta, 1.0);

            // point of the ellipse
            final var t = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var ex = ra * Math.cos(t);
            final var ey = rb * Math.sin(t);
            final var x = cx + Math.cos(theta) * ex - Math.sin(theta) * ey;
            final var y = cy + Math.sin(theta) * ex + Math.cos(theta) * ey;

            // tangent line at that point is l = C * p
            final var a = conic.getA();
            final var b = conic.getB();
            final var c = conic.getC();
            final var d = conic.getD();
            final var e = conic.getE();
            final var f = conic.getF();
            final var line = new Line2D(a * x + b * y + d, b * x + c * y + e, d * x + e * y + f);

            final var points = conic.getIntersections(line, 1e-9);
            assertEquals(1, points.length);
            assertHomogeneousPoints(points, 1e-6, new double[]{x, y, 1.0});
        }
    }

    @Test
    void getIntersections_whenInvalidThresholdOrNoIntersection_throwsException() {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var line = new Line2D(0.0, 1.0, -0.5);
        final var result1 = new HomogeneousPoint2D();
        final var result2 = new HomogeneousPoint2D();

        // negative threshold
        assertThrows(IllegalArgumentException.class, () -> conic.getIntersections(line, -1.0));
        assertThrows(IllegalArgumentException.class, () -> conic.intersections(line, result1, result2, -1e-12));

        // zero threshold is valid
        assertDoesNotThrow(() -> conic.getIntersections(line, 0.0));

        // invalid lines
        final var zeroLine = new Line2D();
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(zeroLine));
        final var nanLine = new Line2D(Double.NaN, 1.0, 0.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(nanLine));
        final var infiniteLine = new Line2D(Double.POSITIVE_INFINITY, 1.0, 0.0);
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(infiniteLine));

        // invalid conics
        final var zeroConic = new Conic();
        assertThrows(NoIntersectionException.class, () -> zeroConic.getIntersections(line));
        final var nanConic = new Conic(Double.NaN, 0.0, 1.0, 0.0, 0.0, -1.0);
        assertThrows(NoIntersectionException.class, () -> nanConic.getIntersections(line));
    }

    @Test
    void intersections_whenResultsAreAliased_throwsException() {
        // a secant line, so without the aliasing guard the first point would be silently
        // overwritten by the second when result1 and result2 are the same instance
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        final var line = new Line2D(0.0, 1.0, 0.0);
        final var result = new HomogeneousPoint2D();

        assertThrows(IllegalArgumentException.class,
                () -> conic.intersections(line, result, result, BaseConic.DEFAULT_LOCUS_THRESHOLD));
    }

    @Test
    void getIntersections_whenSmallScaleConicAndSecantLine_returnsTwoPoints() throws NoIntersectionException {
        // non-degenerate conic (det(C) != 0) and line for which s11, s12 and s22 (the normalized
        // coefficients of the quadratic restricted to the line) are all individually small
        // (scale on the order of 1e-4), yet the discriminant is robustly positive relative to
        // that scale (discriminant / scale^2 is on the order of 1, far from the tangency
        // boundary): the line must be classified as secant regardless of threshold, never as
        // "contained in the conic"
        final var conic = new Conic(0.97148058, 1.08681696, -0.46350177, -1.20004696, -0.77587515, 1.29421231);
        final var line = new Line2D(-0.53690877, -1.30525107, 0.90117393);

        for (final var threshold : new double[]{BaseConic.DEFAULT_LOCUS_THRESHOLD, 1e-6, 1e-3}) {
            final var points = conic.getIntersections(line, threshold);
            assertEquals(2, points.length);
            assertLocus(conic, line, points, 1e-6);
        }
    }

    @Test
    void getIntersections_whenDegenerateConics_returnsExpectedResult() throws NoIntersectionException {
        // pair of lines x * y = 0, singular point at the origin
        final var linePair = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, 0.0);

        // each of the lines is contained in the conic
        final var xAxis = new Line2D(0.0, 1.0, 0.0);
        final var yAxis = new Line2D(1.0, 0.0, 0.0);
        final var ex1 = assertThrows(NoIntersectionException.class, () -> linePair.getIntersections(xAxis));
        assertNotNull(ex1.getMessage());
        assertThrows(NoIntersectionException.class, () -> linePair.getIntersections(yAxis));

        // line through the singular point meets the pair of lines at the singular point (double root)
        var points = linePair.getIntersections(new Line2D(1.0, -1.0, 0.0));
        assertHomogeneousPoints(points, new double[]{0.0, 0.0, 1.0});

        // any other line meets each line of the pair once
        points = linePair.getIntersections(new Line2D(1.0, 1.0, -2.0));
        assertHomogeneousPoints(points, new double[]{0.0, 2.0, 1.0}, new double[]{2.0, 0.0, 1.0});

        // line parallel to one of the lines of the pair meets the other and the point at infinity of the former
        points = linePair.getIntersections(new Line2D(0.0, 1.0, -3.0));
        assertHomogeneousPoints(points, new double[]{0.0, 3.0, 1.0}, new double[]{1.0, 0.0, 0.0});

        // double line x^2 = 0
        final var doubleLine = new Conic(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertThrows(NoIntersectionException.class, () -> doubleLine.getIntersections(yAxis));
        points = doubleLine.getIntersections(xAxis);
        assertHomogeneousPoints(points, new double[]{0.0, 0.0, 1.0});

        // pair of parallel lines x^2 - 1 = 0
        final var parallelLines = new Conic(1.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        assertThrows(NoIntersectionException.class, () -> parallelLines.getIntersections(new Line2D(1.0, 0.0, -1.0)));
        assertThrows(NoIntersectionException.class, () -> parallelLines.getIntersections(new Line2D(1.0, 0.0, 1.0)));
        points = parallelLines.getIntersections(new Line2D(0.0, 1.0, -5.0));
        assertHomogeneousPoints(points, new double[]{-1.0, 5.0, 1.0}, new double[]{1.0, 5.0, 1.0});

        // imaginary ellipse x^2 + y^2 + 1 = 0 does not meet any real line
        final var imaginary = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, 1.0);
        assertThrows(NoIntersectionException.class, () -> imaginary.getIntersections(new Line2D(0.0, 1.0, 0.0)));
    }

    @Test
    void getIntersections_whenCalled_doesNotModifyInputs() throws NoIntersectionException {
        final var conic = new Conic(2.0, 0.3, 3.0, -1.0, 0.5, -4.0);
        final var conicBefore = conicParameters(conic);
        final var line = new Line2D(3.0, -2.0, 1.0);
        final var lineBefore = new double[]{line.getA(), line.getB(), line.getC()};

        assertFalse(conic.isNormalized());
        assertFalse(line.isNormalized());

        final var points = conic.getIntersections(line);
        assertEquals(2, points.length);
        assertArrayEquals(conicBefore, conicParameters(conic), 0.0);
        assertArrayEquals(lineBefore, new double[]{line.getA(), line.getB(), line.getC()}, 0.0);
        assertFalse(conic.isNormalized());
        assertFalse(line.isNormalized());

        // also when no intersection is found
        final var external = new Line2D(0.0, 1.0, 100.0);
        final var externalBefore = new double[]{external.getA(), external.getB(), external.getC()};
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(external));
        assertArrayEquals(conicBefore, conicParameters(conic), 0.0);
        assertArrayEquals(externalBefore, new double[]{external.getA(), external.getB(), external.getC()}, 0.0);
        assertFalse(conic.isNormalized());
        assertFalse(external.isNormalized());
    }

    @Test
    void intersections_whenResultPointsProvided_fillsResultPoints() throws NoIntersectionException {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);

        // two points: both results are set and the count is returned
        final var result1 = new HomogeneousPoint2D(7.0, 8.0, 9.0);
        final var result2 = new HomogeneousPoint2D(7.0, 8.0, 9.0);
        var count = conic.intersections(new Line2D(0.0, 1.0, -0.5), result1, result2, 1e-9);
        assertEquals(2, count);
        final var sqrt3over2 = Math.sqrt(3.0) / 2.0;
        assertHomogeneousPoints(new Point2D[]{result1, result2}, new double[]{-sqrt3over2, 0.5, 1.0},
                new double[]{sqrt3over2, 0.5, 1.0});

        // one point: result2 is left untouched
        final var tangent1 = new HomogeneousPoint2D(7.0, 8.0, 9.0);
        final var tangent2 = new HomogeneousPoint2D(7.0, 8.0, 9.0);
        count = conic.intersections(new Line2D(0.0, 1.0, -1.0), tangent1, tangent2, 1e-9);
        assertEquals(1, count);
        assertHomogeneousPoints(new Point2D[]{tangent1}, new double[]{0.0, 1.0, 1.0});
        assertEquals(7.0, tangent2.getHomX(), 0.0);
        assertEquals(8.0, tangent2.getHomY(), 0.0);
        assertEquals(9.0, tangent2.getHomW(), 0.0);

        // inhomogeneous results can also be used for finite points
        final var inhom1 = new InhomogeneousPoint2D();
        final var inhom2 = new InhomogeneousPoint2D();
        count = conic.intersections(new Line2D(0.0, 1.0, -0.5), inhom1, inhom2, 1e-9);
        assertEquals(2, count);
        final var minX = Math.min(inhom1.getInhomX(), inhom2.getInhomX());
        final var maxX = Math.max(inhom1.getInhomX(), inhom2.getInhomX());
        assertEquals(-sqrt3over2, minX, ABSOLUTE_ERROR);
        assertEquals(sqrt3over2, maxX, ABSOLUTE_ERROR);
        assertEquals(0.5, inhom1.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.5, inhom2.getInhomY(), ABSOLUTE_ERROR);

        // array version returns one point for a tangent line and two for a secant
        assertEquals(1, conic.getIntersections(new Line2D(0.0, 1.0, -1.0)).length);
        assertEquals(2, conic.getIntersections(new Line2D(0.0, 1.0, -0.5)).length);
    }

    @Test
    void getIntersections_whenThresholdProvided_usesThreshold() throws NoIntersectionException {
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);

        // line y = 1 - 1e-6 is secant, but almost tangent
        final var line = new Line2D(0.0, 1.0, -(1.0 - 1e-6));
        assertEquals(2, conic.getIntersections(line).length);

        // with a large threshold it is considered tangent
        final var points = conic.getIntersections(line, 1e-3);
        assertEquals(1, points.length);
        assertLocus(conic, line, points, 1e-4);

        // line y = 1 + 1e-6 does not meet the circle, but with a large threshold it is considered tangent
        final var almost = new Line2D(0.0, 1.0, -(1.0 + 1e-6));
        assertThrows(NoIntersectionException.class, () -> conic.getIntersections(almost));
        assertEquals(1, conic.getIntersections(almost, 1e-3).length);

        // a tiny circle is a valid conic: scale of the conic does not affect the outcome
        final var tiny = new Conic(1e-10, 0.0, 1e-10, 0.0, 0.0, -1e-10);
        assertEquals(2, tiny.getIntersections(new Line2D(0.0, 1.0, -0.5)).length);
        final var huge = new Conic(1e10, 0.0, 1e10, 0.0, 0.0, -1e10);
        assertEquals(2, huge.getIntersections(new Line2D(0.0, 1.0, -0.5)).length);
        assertEquals(1, huge.getIntersections(new Line2D(0.0, 1.0, -1.0)).length);
        assertThrows(NoIntersectionException.class, () -> huge.getIntersections(new Line2D(0.0, 1.0, -2.0)));
    }

    @Test
    void getIntersections_whenLinesWithDifferentOrientations_returnsExpectedPoints() throws NoIntersectionException {
        // lines for which each one of the homogeneous coordinates of the line has the smallest magnitude
        final var conic = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);

        // |a| is the smallest: y = 0.5
        var points = conic.getIntersections(new Line2D(1e-3, 1.0, -0.5));
        assertLocus(conic, new Line2D(1e-3, 1.0, -0.5), points, LOCUS_THRESHOLD);

        // |b| is the smallest: x = 0.5
        final var lineB = new Line2D(1.0, 1e-3, -0.5);
        points = conic.getIntersections(lineB);
        assertEquals(2, points.length);
        assertLocus(conic, lineB, points, LOCUS_THRESHOLD);

        // |c| is the smallest: lines almost through the origin
        final var lineC = new Line2D(1.0, 2.0, 1e-3);
        points = conic.getIntersections(lineC);
        assertEquals(2, points.length);
        assertLocus(conic, lineC, points, LOCUS_THRESHOLD);

        // negative coefficients in all the previous cases
        final var negative = new Line2D(-1.0, -2.0, -1e-3);
        points = conic.getIntersections(negative);
        assertEquals(2, points.length);
        assertLocus(conic, negative, points, LOCUS_THRESHOLD);
    }

    @Test
    void getIntersections_whenThesisEquation144_returnsExpectedPoints() throws NoIntersectionException {
        // Source: A. Irurueta PhD thesis, section 1.2.6.1 "Line-conic intersections", Proof 1.2, equations 1.34 to
        // 1.44 (derivation only, the thesis does not print a numeric example): if m and m' are two points of line l
        // (l'm = l'm' = 0), then m + lambda * m' belongs to the line and is locus of conic C when
        // S(m) + 2 * lambda * S(m, m') + lambda^2 * S(m') = 0, where S(u, v) = u' * C * v.
        // The values below are the analytical solution of that equation, computed by hand for each case.

        // Case 1: unit circle and line y = 0.5, with m = (0, 0.5, 1) and m' = (1, 0.5, 1) on the line.
        // S(m) = -0.75, S(m') = 0.25, S(m, m') = -0.75 ==> lambda^2 - 6 * lambda - 3 = 0 ==> lambda = 3 +- 2 * sqrt(3)
        final var circle = new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0);
        var m = new double[]{0.0, 0.5, 1.0};
        var mp = new double[]{1.0, 0.5, 1.0};
        assertEquals(-0.75, bilinear(circle, m, m), 1e-12);
        assertEquals(0.25, bilinear(circle, mp, mp), 1e-12);
        assertEquals(-0.75, bilinear(circle, m, mp), 1e-12);
        var lambdas = new double[]{3.0 + 2.0 * Math.sqrt(3.0), 3.0 - 2.0 * Math.sqrt(3.0)};
        var expected = new double[2][];
        for (var i = 0; i < lambdas.length; i++) {
            final var lambda = lambdas[i];
            // the quadratic of equation 1.44 vanishes at lambda
            assertEquals(0.0, bilinear(circle, m, m) + 2.0 * lambda * bilinear(circle, m, mp)
                    + lambda * lambda * bilinear(circle, mp, mp), 1e-9);
            expected[i] = new double[]{m[0] + lambda * mp[0], m[1] + lambda * mp[1], m[2] + lambda * mp[2]};
        }
        var points = circle.getIntersections(new Line2D(0.0, 1.0, -0.5));
        assertHomogeneousPoints(points, expected[0], expected[1]);

        // Case 2: parabola x^2 - y = 0 (a = 1, e = -0.5) and the vertical line x = 1, with m = (1, 0, 1) and
        // m' = (1, 1, 1). S(m) = 1, S(m') = 0, S(m, m') = 0.5 ==> 1 + lambda = 0 ==> lambda = -1 (finite root, which
        // gives the point at infinity m - m' = (0, -1, 0)). The other root is lambda -> infinity (leading coefficient
        // S(m') = 0), which corresponds to m' itself = (1, 1, 1).
        final var parabola = new Conic(1.0, 0.0, 0.0, 0.0, -0.5, 0.0);
        m = new double[]{1.0, 0.0, 1.0};
        mp = new double[]{1.0, 1.0, 1.0};
        assertEquals(1.0, bilinear(parabola, m, m), 1e-12);
        assertEquals(0.0, bilinear(parabola, mp, mp), 1e-12);
        assertEquals(0.5, bilinear(parabola, m, mp), 1e-12);
        points = parabola.getIntersections(new Line2D(1.0, 0.0, -1.0));
        assertHomogeneousPoints(points, new double[]{m[0] - mp[0], m[1] - mp[1], m[2] - mp[2]}, mp);

        // Case 3: hyperbola x * y = 1 (b = 0.5, f = -1) and line x + y = 2.5, with m = (2, 0.5, 1) and
        // m' = (0.5, 2, 1) (both on the line and on the conic). S(m) = S(m') = 0, S(m, m') = 0.5 * (2 * 2 + 0.5 * 0.5)
        // - 1 = 1.125, so the equation is 2 * lambda * 1.125 = 0 ==> lambda = 0 (point m) and lambda -> infinity
        // (point m').
        final var hyperbola = new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -1.0);
        m = new double[]{2.0, 0.5, 1.0};
        mp = new double[]{0.5, 2.0, 1.0};
        assertEquals(0.0, bilinear(hyperbola, m, m), 1e-12);
        assertEquals(0.0, bilinear(hyperbola, mp, mp), 1e-12);
        assertEquals(1.125, bilinear(hyperbola, m, mp), 1e-12);
        points = hyperbola.getIntersections(new Line2D(1.0, 1.0, -2.5));
        assertHomogeneousPoints(points, m, mp);
    }

    @Test
    void getIntersections_whenDualConicProperty_matchesRankTwoMatrix() throws NoIntersectionException {
        // Property: the matrix [l]x * C * [l]x, where [l]x is the skew-symmetric matrix of line l, is a rank-2
        // matrix proportional to p * q' + q * p', where p and q are the two intersection points of the line with
        // the conic (dual conic of the pair of points). Source: this is the property attributed to Hartley and
        // Zisserman, Multiple View Geometry in Computer Vision, exercise 2.8(viii), in the repository documentation
        // (docs/modules/ROOT/pages/reference.adoc). The book itself has NOT been consulted: the check below relies
        // on that paraphrase and on the mathematical identity, which is verified numerically here.

        // unit circle and line y = 0.5
        assertDualConic(new Conic(1.0, 0.0, 1.0, 0.0, 0.0, -1.0), new Line2D(0.0, 1.0, -0.5));

        // parabola with a vertical line (one of the points is at infinity)
        assertDualConic(new Conic(1.0, 0.0, 0.0, 0.0, -0.5, 0.0), new Line2D(1.0, 0.0, -1.0));

        // hyperbola with a line parallel to an asymptote (one of the points is at infinity)
        assertDualConic(new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -1.0), new Line2D(0.0, 1.0, -2.0));

        // rotated and translated ellipse with a general line
        assertDualConic(ellipse(1.5, -2.0, 4.0, 1.5, Math.toRadians(30.0), -3.0), new Line2D(0.3, -1.1, -2.0));

        // random ellipses and lines through their center
        final var randomizer = new UniformRandomizer(new Random(SEED));
        for (var n = 0; n < 50; n++) {
            final var cx = randomizer.nextDouble(-5.0, 5.0);
            final var cy = randomizer.nextDouble(-5.0, 5.0);
            final var conic = ellipse(cx, cy, randomizer.nextDouble(1.0, 5.0), randomizer.nextDouble(1.0, 5.0),
                    Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES)), 1.0);
            final var angle = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            assertDualConic(conic, lineThrough(cx, cy, cx + Math.cos(angle), cy + Math.sin(angle), 1.0));
        }
    }

    /**
     * Checks that the copy constructor creates an equal and independent conic, keeping the normalization flag.
     */
    @Test
    void constructor_whenCopy_createsEqualIndependentInstance() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Conic(a, b, c, d, e, f);
        source.normalize();

        final var copy = new Conic(source);

        assertNotSame(source, copy);
        assertSameState(source, copy);
        assertTrue(copy.isNormalized());

        copy.setA(copy.getA() + MAX_RANDOM_VALUE);
        assertNotEquals(source.getA(), copy.getA());
    }

    /**
     * Checks that the copy constructor throws for a {@code null} argument.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Conic((Conic) null));
    }

    /**
     * Checks that copy returns a new instance of the same class with the same state.
     */
    @Test
    void copy_whenNotNormalized_returnsEqualInstanceOfSameClass() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Conic(a, b, c, d, e, f);

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertEquals(Conic.class, copy.getClass());
        assertSameState(source, copy);
        assertFalse(copy.isNormalized());
    }

    /**
     * Checks that copy through the base type keeps the concrete class and the normalization flag.
     */
    @Test
    void copy_whenCalledThroughBaseType_keepsConcreteClassAndNormalization() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Conic(a, b, c, d, e, f);
        source.normalize();
        final Copyable<BaseConic> base = source;

        final var copy = base.copy();

        assertEquals(Conic.class, copy.getClass());
        assertSameState(source, copy);
        assertTrue(copy.isNormalized());
    }

    /**
     * Checks that copyFrom replaces the whole state, including the normalization flag.
     */
    @Test
    void copyFrom_whenSameClass_replacesState() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Conic(a, b, c, d, e, f);
        source.normalize();
        final var destination = new Conic();

        destination.copyFrom(source);

        assertSameState(source, destination);
        assertTrue(destination.isNormalized());

        destination.setA(destination.getA() + MAX_RANDOM_VALUE);
        assertNotEquals(source.getA(), destination.getA());
    }

    /**
     * Checks that copyFrom rejects an instance of another concrete class and leaves the destination unmodified.
     */
    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var destination = new Conic(a, b, c, d, e, f);
        final var other = new DualConic(a, b, c, d, e, f);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));

        final var expected = new Conic(a, b, c, d, e, f);
        assertSameState(expected, destination);
        assertFalse(destination.isNormalized());
    }

    /**
     * Checks that copyFrom throws for a {@code null} argument.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new Conic();

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    /**
     * Checks that copying an instance into itself has no effect.
     */
    @Test
    void copyFrom_whenSelf_keepsState() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var instance = new Conic(a, b, c, d, e, f);
        instance.normalize();
        final var expected = instance.copy();

        instance.copyFrom(instance);

        assertSameState(expected, instance);
        assertTrue(instance.isNormalized());
    }

    /**
     * Checks that copyTo stores the state in the provided instance.
     */
    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Conic(a, b, c, d, e, f);
        source.normalize();
        final var result = new Conic();

        source.copyTo(result);

        assertSameState(source, result);
        assertTrue(result.isNormalized());
    }

    /**
     * Checks that copyTo rejects an instance of another concrete class and leaves it unmodified.
     */
    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentException() {
        final var source = new Conic();
        final var result = new DualConic();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertSameState(new DualConic(), result);
    }

    /**
     * Checks that copyTo throws for a {@code null} argument.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new Conic();

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertClosestPointOnEllipse(
            final double cx, final double cy, final double ra, final double rb, final double theta,
            final double u, final double v) throws DegenerateConicException {
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);
        final var ellipse = ellipse(cx, cy, ra, rb, theta, 1.0);
        final var px = cx + cos * u - sin * v;
        final var py = cy + sin * u + cos * v;
        final var point = inhom(px, py);

        final var closest = ellipse.getClosestPoint(point);
        final var distance = ellipse.getShortestDistance(point);

        final var du = (closest.getInhomX() - cx) * cos + (closest.getInhomY() - cy) * sin;
        final var dv = -(closest.getInhomX() - cx) * sin + (closest.getInhomY() - cy) * cos;
        assertEquals(1.0, du * du / (ra * ra) + dv * dv / (rb * rb), 1e-6);
        assertEquals(point.distanceTo(closest), distance, ABSOLUTE_ERROR);
        assertEquals(bruteForceEllipse(cx, cy, ra, rb, theta, px, py), distance, 1e-4);
    }

    private static Point2D inhom(final double x, final double y) {
        return Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, new double[]{x, y});
    }

    private static Conic ellipse(
            final double cx, final double cy, final double ra, final double rb, final double theta,
            final double scale) {
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);
        final var ia = 1.0 / (ra * ra);
        final var ib = 1.0 / (rb * rb);
        final var a00 = cos * cos * ia + sin * sin * ib;
        final var a01 = cos * sin * (ia - ib);
        final var a11 = sin * sin * ia + cos * cos * ib;
        final var g0 = -(a00 * cx + a01 * cy);
        final var g1 = -(a01 * cx + a11 * cy);
        final var f = cx * (a00 * cx + a01 * cy) + cy * (a01 * cx + a11 * cy) - 1.0;
        return new Conic(scale * a00, scale * a01, scale * a11, scale * g0, scale * g1, scale * f);
    }

    private static double bruteForceEllipse(
            final double cx, final double cy, final double ra, final double rb, final double theta,
            final double px, final double py) {
        final var cos = Math.cos(theta);
        final var sin = Math.sin(theta);
        final var n = 200000;
        var best = Double.MAX_VALUE;
        for (var i = 0; i < n; i++) {
            final var t = 2.0 * Math.PI * i / n;
            final var ex = ra * Math.cos(t);
            final var ey = rb * Math.sin(t);
            final var x = cx + cos * ex - sin * ey;
            final var y = cy + sin * ex + cos * ey;
            best = Math.min(best, Math.hypot(x - px, y - py));
        }
        return best;
    }

    private static double bruteForceHyperbola(final double px, final double py) {
        var best = Double.MAX_VALUE;
        for (var i = 1; i <= 200000; i++) {
            final var x = i * 1e-3;
            best = Math.min(best, Math.hypot(x - px, 1.0 / x - py));
            best = Math.min(best, Math.hypot(-x - px, -1.0 / x - py));
        }
        return best;
    }

    /**
     * Minimum distance from a point to the graph y = curve(x) for x in [from, to]: coarse sampling followed by a
     * fine sampling around every local minimum of the coarse samples that is close to the best one, so that the
     * error is far below the coarse sampling step even when the point is very close to the curve.
     */
    private static double bruteForceCurve(
            final DoubleUnaryOperator curve, final double px, final double py, final double from, final double to) {
        final var coarseStep = 1e-3;
        final var count = (int) Math.floor((to - from) / coarseStep) + 1;
        final var values = new double[count];
        var best = Double.MAX_VALUE;
        for (var i = 0; i < count; i++) {
            final var x = from + i * coarseStep;
            values[i] = Math.hypot(x - px, curve.applyAsDouble(x) - py);
            best = Math.min(best, values[i]);
        }

        final var fineStep = 1e-8;
        final var steps = (int) Math.round(2.0 * coarseStep / fineStep);
        final var limit = best + 1e-2;
        for (var i = 0; i < count; i++) {
            final var isLocalMinimum = (i == 0 || values[i] <= values[i - 1])
                    && (i == count - 1 || values[i] <= values[i + 1]);
            if (!isLocalMinimum || values[i] > limit) {
                continue;
            }

            final var center = from + i * coarseStep;
            for (var j = 0; j <= steps; j++) {
                final var x = center - coarseStep + j * fineStep;
                if (x >= from && x <= to) {
                    best = Math.min(best, Math.hypot(x - px, curve.applyAsDouble(x) - py));
                }
            }
        }
        return best;
    }

    private static Line2D lineThrough(
            final double ax, final double ay, final double bx, final double by, final double scale) {
        // cross product of the homogeneous coordinates of both points
        return new Line2D(scale * (ay - by), scale * (bx - ax), scale * (ax * by - ay * bx));
    }

    private static double[] conicParameters(final Conic conic) {
        return new double[]{conic.getA(), conic.getB(), conic.getC(), conic.getD(), conic.getE(), conic.getF()};
    }

    private static double[][] conicMatrix(final Conic conic) {
        return new double[][]{
                {conic.getA(), conic.getB(), conic.getD()},
                {conic.getB(), conic.getC(), conic.getE()},
                {conic.getD(), conic.getE(), conic.getF()}
        };
    }

    /**
     * Computes u' * C * v.
     */
    private static double bilinear(final Conic conic, final double[] u, final double[] v) {
        final var c = conicMatrix(conic);
        var result = 0.0;
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                result += u[i] * c[i][j] * v[j];
            }
        }
        return result;
    }

    /**
     * Gets homogeneous coordinates of a point scaled to unit norm.
     */
    private static double[] hom(final Point2D point) {
        final var x = point.getHomX();
        final var y = point.getHomY();
        final var w = point.getHomW();
        final var norm = Math.sqrt(x * x + y * y + w * w);
        return new double[]{x / norm, y / norm, w / norm};
    }

    private static double[] inhomCoordinates(final Point2D point) {
        return new double[]{point.getHomX() / point.getHomW(), point.getHomY() / point.getHomW()};
    }

    private static int countPointsAtInfinity(final Point2D[] points) {
        var count = 0;
        for (final var point : points) {
            if (Math.abs(hom(point)[2]) < 1e-9) {
                count++;
            }
        }
        return count;
    }

    /**
     * Sine of the angle between two homogeneous vectors (zero when they represent the same point).
     */
    private static double angleBetween(final double[] u, final double[] v) {
        final var nu = Math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        final var nv = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        final var cx = u[1] * v[2] - u[2] * v[1];
        final var cy = u[2] * v[0] - u[0] * v[2];
        final var cz = u[0] * v[1] - u[1] * v[0];
        return Math.sqrt(cx * cx + cy * cy + cz * cz) / (nu * nv);
    }

    private static void assertHomogeneousPoints(final Point2D[] points, final double[]... expected) {
        assertHomogeneousPoints(points, 1e-6, expected);
    }

    /**
     * Asserts that points contain the expected homogeneous points (in any order, up to scale and sign).
     */
    private static void assertHomogeneousPoints(
            final Point2D[] points, final double tolerance, final double[]... expected) {
        assertEquals(expected.length, points.length);
        final var used = new boolean[points.length];
        for (final var e : expected) {
            var found = false;
            for (var i = 0; i < points.length && !found; i++) {
                if (!used[i] && angleBetween(e, hom(points[i])) <= tolerance) {
                    used[i] = true;
                    found = true;
                }
            }
            assertTrue(found, "Expected point not found: " + Arrays.toString(e));
        }
    }

    /**
     * Asserts that every point is locus of both the conic and the line, without modifying them.
     */
    private static void assertLocus(
            final Conic conic, final Line2D line, final Point2D[] points, final double threshold) {
        for (final var point : points) {
            // isLocus normalizes its operands, so copies are used
            assertTrue(new Conic(conic.getA(), conic.getB(), conic.getC(), conic.getD(), conic.getE(), conic.getF())
                    .isLocus(new HomogeneousPoint2D(point), threshold));
            assertTrue(new Line2D(line.getA(), line.getB(), line.getC())
                    .isLocus(new HomogeneousPoint2D(point), threshold));
        }
    }

    /**
     * Checks that [l]x * C * [l]x is proportional to p * q' + q * p', where p and q are the intersections of line l
     * with conic C.
     */
    private static void assertDualConic(final Conic conic, final Line2D line) throws NoIntersectionException {
        final var points = conic.getIntersections(line);
        assertEquals(2, points.length);

        final var a = line.getA();
        final var b = line.getB();
        final var c = line.getC();
        final var skew = new double[][]{{0.0, -c, b}, {c, 0.0, -a}, {-b, a, 0.0}};
        final var cm = conicMatrix(conic);
        final var m = new double[3][3];
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                for (var k = 0; k < 3; k++) {
                    for (var l = 0; l < 3; l++) {
                        m[i][j] += skew[i][k] * cm[k][l] * skew[l][j];
                    }
                }
            }
        }

        final var p = hom(points[0]);
        final var q = hom(points[1]);
        final var n = new double[3][3];
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                n[i][j] = p[i] * q[j] + q[i] * p[j];
            }
        }

        var normM = 0.0;
        var normN = 0.0;
        var dot = 0.0;
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                normM += m[i][j] * m[i][j];
                normN += n[i][j] * n[i][j];
                dot += m[i][j] * n[i][j];
            }
        }
        normM = Math.sqrt(normM);
        normN = Math.sqrt(normN);
        final var sign = dot >= 0.0 ? 1.0 : -1.0;
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                assertEquals(sign * n[i][j] / normN, m[i][j] / normM, 1e-8);
            }
        }

        // rank 2: determinant of the normalized matrix vanishes
        final var det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])) / (normM * normM * normM);
        assertEquals(0.0, det, 1e-9);
    }

    /**
     * Checks that two instances have the same parameters.
     *
     * @param expected expected instance.
     * @param actual   actual instance.
     */
    private static void assertSameState(final BaseConic expected, final BaseConic actual) {
        assertEquals(expected.getA(), actual.getA(), 0.0);
        assertEquals(expected.getB(), actual.getB(), 0.0);
        assertEquals(expected.getC(), actual.getC(), 0.0);
        assertEquals(expected.getD(), actual.getD(), 0.0);
        assertEquals(expected.getE(), actual.getE(), 0.0);
        assertEquals(expected.getF(), actual.getF(), 0.0);
    }
}
