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

import com.irurueta.algebra.Utils;
import com.irurueta.algebra.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class QuadricTest {

    private static final double MIN_RANDOM_VALUE = -10.0;
    private static final double MAX_RANDOM_VALUE = 10.0;
    private static final double PRECISION_ERROR = 1e-8;
    private static final double LOCUS_THRESHOLD = 1e-8;
    private static final double PERPENDICULAR_THRESHOLD = 1e-6;
    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final int QUADRIC_ROWS = 4;
    private static final int QUADRIC_COLS = 4;
    private static final int HOM_COORDS = 4;

    private static final double MIN_RANDOM_DEGREES = -180.0;
    private static final double MAX_RANDOM_DEGREES = 180.0;

    private static final int TIMES = 100;

    /**
     * Tolerance of distances and coordinates of closest points.
     */
    private static final double CLOSEST_POINT_ERROR = 1e-9;

    /**
     * Relative threshold used to detect degenerate quadrics in closest point tests.
     */
    private static final double CLOSEST_POINT_THRESHOLD = 1e-9;

    /**
     * Largest semi-axis of the ellipsoid used in Eberly's examples.
     */
    private static final double EBERLY_E0 = 3.0;

    /**
     * Middle semi-axis of the ellipsoid used in Eberly's examples.
     */
    private static final double EBERLY_E1 = 2.0;

    /**
     * Smallest semi-axis of the ellipsoid used in Eberly's examples.
     */
    private static final double EBERLY_E2 = 1.0;

    /**
     * First coordinate of a query point on the plane z = 0 inside the
     * subellipse of Eberly's ellipsoid example.
     */
    private static final double EBERLY_Y0 = 1.0;

    /**
     * Second coordinate of a query point on the plane z = 0 inside the
     * subellipse of Eberly's ellipsoid example.
     */
    private static final double EBERLY_Y1 = 0.5;

    /**
     * Scale factor applied to a quadric matrix to check scale independence.
     */
    private static final double QUADRIC_SCALE = -1e6;

    /**
     * Seed of the random generator used in randomized closest point tests, so
     * that they are deterministic.
     */
    private static final long CLOSEST_POINT_SEED = 20261203L;

    /**
     * Number of randomized quadrics checked in closest point property tests.
     * It is larger than the iterations (22 and 62) where stress runs with
     * other seeds found root estimation failures, so that such iteration
     * indices are exercised.
     */
    private static final int CLOSEST_POINT_TIMES = 100;

    /**
     * Relaxed threshold to check that closest points belong to the quadric.
     */
    private static final double CLOSEST_POINT_LOCUS_THRESHOLD = 1e-7;

    /**
     * Relative tolerance of distances compared with the brute force reference.
     */
    private static final double BRUTE_FORCE_ERROR = 1e-7;

    /**
     * Number of polar angles of the grid of ray directions used by the brute
     * force reference.
     */
    private static final int BRUTE_FORCE_POLAR_STEPS = 180;

    /**
     * Number of azimuthal angles of the grid of ray directions used by the
     * brute force reference.
     */
    private static final int BRUTE_FORCE_AZIMUTH_STEPS = 360;

    /**
     * Smallest angular step of the local refinement of the brute force
     * reference.
     */
    private static final double BRUTE_FORCE_MIN_STEP = 1e-12;

    /**
     * Relative threshold below which the quadratic coefficient of a ray
     * intersection is considered zero by the brute force reference.
     */
    private static final double RAY_LINEAR_THRESHOLD = 1e-14;

    /**
     * Number of bisection iterations used to solve Eberly's equation.
     */
    private static final int BISECTION_ITERATIONS = 200;

    /**
     * Minimum random semi-axis length.
     */
    private static final double MIN_SEMI_AXIS = 0.5;

    /**
     * Maximum random semi-axis length.
     */
    private static final double MAX_SEMI_AXIS = 3.0;

    /**
     * Minimum random coordinate of query points and centers.
     */
    private static final double MIN_CLOSEST_COORDINATE = -5.0;

    /**
     * Maximum random coordinate of query points and centers.
     */
    private static final double MAX_CLOSEST_COORDINATE = 5.0;

    /**
     * Minimum absolute value of random factors multiplying quadric matrices.
     */
    private static final double MIN_MATRIX_FACTOR = 0.1;

    /**
     * Maximum absolute value of random factors multiplying quadric matrices.
     */
    private static final double MAX_MATRIX_FACTOR = 10.0;

    /**
     * Minimum random coordinate of query points in Eberly's ellipsoid test.
     */
    private static final double MIN_EBERLY_COORDINATE = 0.05;

    /**
     * Sizes used to check invariance to the size of the quadric.
     */
    private static final double[] CLOSEST_POINT_SIZES = {1e-3, 1.0, 1e3};

    /**
     * Translation used to check invariance to the position of the quadric.
     */
    private static final double FAR_TRANSLATION = 1e4;

    /**
     * Query point (regression input) whose closest point on Eberly's
     * ellipsoid was not stationary because a non-converged Newton refinement
     * of a spurious hard-case candidate was accepted.
     */
    private static final double[] EBERLY_REGRESSION_POINT = {4.7832020371237265, 0.9386206677450566, 0.435154336909712};

    /**
     * Parameters {@code a, b, c, d, e, f, g, h, i, j} of a rotated and
     * translated two-sheet hyperboloid (regression input, resize test with seed
     * 42, iteration 62 and size 1e3) where Laguerre's method failed on every
     * retry.
     */
    private static final double[] HYPERBOLOID_LARGE_PARAMS = {-6.71786533063768E-8, -4.946162244892783E-7,
            1.2053379182654864E-6, 1.6841630346618563E-7, -3.7462124130666114E-7, -4.1214740494259097E-7,
            -7.269795505621932E-4, -0.002396234475133063, 0.004145023421331241, 9.390896707593711};

    /**
     * Query point for {@link #HYPERBOLOID_LARGE_PARAMS}.
     */
    private static final double[] HYPERBOLOID_LARGE_POINT = {2099.734070911867, 3553.2134353287415,
            -2260.5516733783847};

    /**
     * Shortest distance for {@link #HYPERBOLOID_LARGE_PARAMS} and
     * {@link #HYPERBOLOID_LARGE_POINT}: 1e3 times the distance of the unit-size
     * hyperboloid, which matches a brute force search to 1e-15.
     */
    private static final double HYPERBOLOID_LARGE_DISTANCE = 2805.2955643552266;

    /**
     * Parameters {@code a, b, c, d, e, f, g, h, i, j} of a rotated and
     * translated two-sheet hyperboloid (regression input, resize test with seed
     * 123456, iteration 22 and size 1) where Laguerre's method failed on every
     * retry.
     */
    private static final double[] HYPERBOLOID_UNIT_PARAMS = {-0.137819117529637, -0.13495684594384869,
            0.24898820806795538, 0.024347602020077075, 0.0075235625678881975, -0.06430298474047562,
            -0.25681363608720564, 0.3601799045766472, -0.926092627218888, 0.14578090287365275};

    /**
     * Query point for {@link #HYPERBOLOID_UNIT_PARAMS}.
     */
    private static final double[] HYPERBOLOID_UNIT_POINT = {4.668649042144597, -4.0045237221189875,
            1.600156642180865};

    /**
     * Parameters {@code a, b, c, d, e, f, g, h, i, j} of a rotated and
     * translated elliptic paraboloid multiplied by a negative factor
     * (regression input, property test with seed 1089 and iteration 96) where
     * unpolished Laguerre roots had imaginary parts above the threshold and two
     * real roots were missed.
     */
    private static final double[] NEGATED_PARABOLOID_PARAMS = {-20.737787020739685, -17.85462646410566,
            -0.25330017973720514, -0.13077347001084058, -0.8035367434174693, -2.127852172768291,
            -72.50457788672507, 13.006373840552154, -2.658131668493531, -221.94690663517733};

    /**
     * Query point for {@link #NEGATED_PARABOLOID_PARAMS}.
     */
    private static final double[] NEGATED_PARABOLOID_POINT = {-0.7941967248138173, 2.9370469657134715,
            3.596655010062058};

    /**
     * Shortest distance for {@link #NEGATED_PARABOLOID_PARAMS} and
     * {@link #NEGATED_PARABOLOID_POINT} (obtained with the positive factor and
     * matching a brute force search to 1e-15).
     */
    private static final double NEGATED_PARABOLOID_DISTANCE = 1.9587962501864824;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(4, BaseQuadric.BASEQUADRIC_MATRIX_ROW_SIZE);
        assertEquals(4, BaseQuadric.BASEQUADRIC_MATRIX_COLUMN_SIZE);
        assertEquals(10, BaseQuadric.N_PARAMS);
        assertEquals(1e-12, BaseQuadric.DEFAULT_LOCUS_THRESHOLD, 0.0);
        assertEquals(1e-12, BaseQuadric.DEFAULT_PERPENDICULAR_THRESHOLD, 0.0);
        assertEquals(0.0, BaseQuadric.MIN_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException,
            DecomposerException, CoincidentPointsException {

        final var randomizer = new UniformRandomizer();

        // Constructor
        var quadric = new Quadric();
        assertEquals(0.0, quadric.getA(), 0.0);
        assertEquals(0.0, quadric.getB(), 0.0);
        assertEquals(0.0, quadric.getC(), 0.0);
        assertEquals(0.0, quadric.getD(), 0.0);
        assertEquals(0.0, quadric.getE(), 0.0);
        assertEquals(0.0, quadric.getF(), 0.0);
        assertEquals(0.0, quadric.getG(), 0.0);
        assertEquals(0.0, quadric.getH(), 0.0);
        assertEquals(0.0, quadric.getI(), 0.0);
        assertEquals(0.0, quadric.getJ(), 0.0);

        // Constructor with params
        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        quadric = new Quadric(a, b, c, d, e, f, g, h, i, j);
        assertEquals(a, quadric.getA(), 0.0);
        assertEquals(b, quadric.getB(), 0.0);
        assertEquals(c, quadric.getC(), 0.0);
        assertEquals(d, quadric.getD(), 0.0);
        assertEquals(e, quadric.getE(), 0.0);
        assertEquals(f, quadric.getF(), 0.0);
        assertEquals(g, quadric.getG(), 0.0);
        assertEquals(h, quadric.getH(), 0.0);
        assertEquals(i, quadric.getI(), 0.0);
        assertEquals(j, quadric.getJ(), 0.0);
        assertFalse(quadric.isNormalized());

        // Constructor using matrix
        var m = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        // get random values
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        m.setElementAt(0, 0, a);
        m.setElementAt(1, 1, b);
        m.setElementAt(2, 2, c);
        m.setElementAt(3, 3, j);
        m.setElementAt(1, 0, d);
        m.setElementAt(0, 1, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, f);
        m.setElementAt(0, 2, f);
        m.setElementAt(3, 0, g);
        m.setElementAt(0, 3, g);
        m.setElementAt(3, 1, h);
        m.setElementAt(1, 3, h);
        m.setElementAt(3, 2, i);
        m.setElementAt(2, 3, i);

        quadric = new Quadric(m);

        assertEquals(m.getElementAt(0, 0), quadric.getA(), 0.0);
        assertEquals(m.getElementAt(1, 1), quadric.getB(), 0.0);
        assertEquals(m.getElementAt(2, 2), quadric.getC(), 0.0);
        assertEquals(m.getElementAt(1, 0), quadric.getD(), 0.0);
        assertEquals(m.getElementAt(2, 1), quadric.getE(), 0.0);
        assertEquals(m.getElementAt(2, 0),quadric.getF(), 0.0);
        assertEquals(m.getElementAt(3, 0), quadric.getG(), 0.0);
        assertEquals(m.getElementAt(1, 3), quadric.getH(), 0.0);
        assertEquals(m.getElementAt(3, 2), quadric.getI(), 0.0);
        assertEquals(m.getElementAt(3, 3), quadric.getJ(), 0.0);

        // Constructor using matrix with wrong size exception
        final var wrongM1 = new Matrix(QUADRIC_ROWS, QUADRIC_COLS + 1);
        assertThrows(IllegalArgumentException.class, () -> new Quadric(wrongM1));

        // Constructor using non-symmetric matrix
        final var wrongM2 = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        wrongM2.setElementAt(0, 0, a);
        wrongM2.setElementAt(1, 1, b);
        wrongM2.setElementAt(2, 2, c);
        wrongM2.setElementAt(3, 3, j);
        wrongM2.setElementAt(1, 0, d);
        wrongM2.setElementAt(0, 1, d + 1.0);
        wrongM2.setElementAt(2, 1, e);
        wrongM2.setElementAt(1, 2, e + 1.0);
        wrongM2.setElementAt(2, 0, f);
        wrongM2.setElementAt(0, 2, f + 1.0);
        wrongM2.setElementAt(3, 0, g);
        wrongM2.setElementAt(0, 3, g + 1.0);
        wrongM2.setElementAt(3, 1, h);
        wrongM2.setElementAt(1, 3, h + 1.0);
        wrongM2.setElementAt(3, 2, i);
        wrongM2.setElementAt(2, 3, i + 1.0);
        assertThrows(NonSymmetricMatrixException.class, () -> new Quadric(wrongM2));

        // Constructor from 9 points
        m = Matrix.createWithUniformRandomValues(9, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        HomogeneousPoint3D point1 = new HomogeneousPoint3D(m.getElementAt(0, 0),
                m.getElementAt(0, 1), m.getElementAt(0, 2), 1.0);
        HomogeneousPoint3D point2 = new HomogeneousPoint3D(m.getElementAt(1, 0),
                m.getElementAt(1, 1), m.getElementAt(1, 2), 1.0);
        HomogeneousPoint3D point3 = new HomogeneousPoint3D(m.getElementAt(2, 0),
                m.getElementAt(2, 1), m.getElementAt(2, 2), 1.0);
        HomogeneousPoint3D point4 = new HomogeneousPoint3D(m.getElementAt(3, 0),
                m.getElementAt(3, 1), m.getElementAt(3, 2), 1.0);
        HomogeneousPoint3D point5 = new HomogeneousPoint3D(m.getElementAt(4, 0),
                m.getElementAt(4, 1), m.getElementAt(4, 2), 1.0);
        HomogeneousPoint3D point6 = new HomogeneousPoint3D(m.getElementAt(5, 0),
                m.getElementAt(5, 1), m.getElementAt(5, 2), 1.0);
        HomogeneousPoint3D point7 = new HomogeneousPoint3D(m.getElementAt(6, 0),
                m.getElementAt(6, 1), m.getElementAt(6, 2), 1.0);
        HomogeneousPoint3D point8 = new HomogeneousPoint3D(m.getElementAt(7, 0),
                m.getElementAt(7, 1), m.getElementAt(7, 2), 1.0);
        HomogeneousPoint3D point9 = new HomogeneousPoint3D(m.getElementAt(8, 0),
                m.getElementAt(8, 1), m.getElementAt(8, 2), 1.0);

        // estimate quadric that lies inside provided 9 points
        var quadricMatrix = new Matrix(9, 10);
        var x = point1.getHomX();
        var y = point1.getHomY();
        var z = point1.getHomZ();
        var w = point1.getHomW();
        quadricMatrix.setElementAt(0, 0, x * x);
        quadricMatrix.setElementAt(0, 1, y * y);
        quadricMatrix.setElementAt(0, 2, z * z);
        quadricMatrix.setElementAt(0, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(0, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(0, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(0, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(0, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(0, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(0, 9, w * w);
        x = point2.getHomX();
        y = point2.getHomY();
        z = point2.getHomZ();
        w = point2.getHomW();
        quadricMatrix.setElementAt(1, 0, x * x);
        quadricMatrix.setElementAt(1, 1, y * y);
        quadricMatrix.setElementAt(1, 2, z * z);
        quadricMatrix.setElementAt(1, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(1, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(1, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(1, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(1, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(1, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(1, 9, w * w);
        x = point3.getHomX();
        y = point3.getHomY();
        z = point3.getHomZ();
        w = point3.getHomW();
        quadricMatrix.setElementAt(2, 0, x * x);
        quadricMatrix.setElementAt(2, 1, y * y);
        quadricMatrix.setElementAt(2, 2, z * z);
        quadricMatrix.setElementAt(2, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(2, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(2, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(2, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(2, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(2, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(2, 9, w * w);
        x = point4.getHomX();
        y = point4.getHomY();
        z = point4.getHomZ();
        w = point4.getHomW();
        quadricMatrix.setElementAt(3, 0, x * x);
        quadricMatrix.setElementAt(3, 1, y * y);
        quadricMatrix.setElementAt(3, 2, z * z);
        quadricMatrix.setElementAt(3, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(3, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(3, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(3, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(3, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(3, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(3, 9, w * w);
        x = point5.getHomX();
        y = point5.getHomY();
        z = point5.getHomZ();
        w = point5.getHomW();
        quadricMatrix.setElementAt(4, 0, x * x);
        quadricMatrix.setElementAt(4, 1, y * y);
        quadricMatrix.setElementAt(4, 2, z * z);
        quadricMatrix.setElementAt(4, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(4, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(4, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(4, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(4, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(4, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(4, 9, w * w);
        x = point6.getHomX();
        y = point6.getHomY();
        z = point6.getHomZ();
        w = point6.getHomW();
        quadricMatrix.setElementAt(5, 0, x * x);
        quadricMatrix.setElementAt(5, 1, y * y);
        quadricMatrix.setElementAt(5, 2, z * z);
        quadricMatrix.setElementAt(5, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(5, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(5, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(5, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(5, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(5, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(5, 9, w * w);
        x = point7.getHomX();
        y = point7.getHomY();
        z = point7.getHomZ();
        w = point7.getHomW();
        quadricMatrix.setElementAt(6, 0, x * x);
        quadricMatrix.setElementAt(6, 1, y * y);
        quadricMatrix.setElementAt(6, 2, z * z);
        quadricMatrix.setElementAt(6, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(6, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(6, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(6, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(6, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(6, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(6, 9, w * w);
        x = point8.getHomX();
        y = point8.getHomY();
        z = point8.getHomZ();
        w = point8.getHomW();
        quadricMatrix.setElementAt(7, 0, x * x);
        quadricMatrix.setElementAt(7, 1, y * y);
        quadricMatrix.setElementAt(7, 2, z * z);
        quadricMatrix.setElementAt(7, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(7, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(7, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(7, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(7, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(7, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(7, 9, w * w);
        x = point9.getHomX();
        y = point9.getHomY();
        z = point9.getHomZ();
        w = point9.getHomW();
        quadricMatrix.setElementAt(8, 0, x * x);
        quadricMatrix.setElementAt(8, 1, y * y);
        quadricMatrix.setElementAt(8, 2, z * z);
        quadricMatrix.setElementAt(8, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(8, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(8, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(8, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(8, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(8, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(8, 9, w * w);

        while (com.irurueta.algebra.Utils.rank(quadricMatrix) < 9) {
            m = Matrix.createWithUniformRandomValues(9, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint3D(m.getElementAt(0, 0),
                    m.getElementAt(0, 1), m.getElementAt(0, 2), 1.0);
            point2 = new HomogeneousPoint3D(m.getElementAt(1, 0),
                    m.getElementAt(1, 1), m.getElementAt(1, 2), 1.0);
            point3 = new HomogeneousPoint3D(m.getElementAt(2, 0),
                    m.getElementAt(2, 1), m.getElementAt(2, 2), 1.0);
            point4 = new HomogeneousPoint3D(m.getElementAt(3, 0),
                    m.getElementAt(3, 1), m.getElementAt(3, 2), 1.0);
            point5 = new HomogeneousPoint3D(m.getElementAt(4, 0),
                    m.getElementAt(4, 1), m.getElementAt(4, 2), 1.0);
            point6 = new HomogeneousPoint3D(m.getElementAt(5, 0),
                    m.getElementAt(5, 1), m.getElementAt(5, 2), 1.0);
            point7 = new HomogeneousPoint3D(m.getElementAt(6, 0),
                    m.getElementAt(6, 1), m.getElementAt(6, 2), 1.0);
            point8 = new HomogeneousPoint3D(m.getElementAt(7, 0),
                    m.getElementAt(7, 1), m.getElementAt(7, 2), 1.0);
            point9 = new HomogeneousPoint3D(m.getElementAt(8, 0),
                    m.getElementAt(8, 1), m.getElementAt(8, 2), 1.0);

            // estimate quadric that lies inside provided 9 points
            quadricMatrix = new Matrix(9, 10);
            x = point1.getHomX();
            y = point1.getHomY();
            z = point1.getHomZ();
            w = point1.getHomW();
            quadricMatrix.setElementAt(0, 0, x * x);
            quadricMatrix.setElementAt(0, 1, y * y);
            quadricMatrix.setElementAt(0, 2, z * z);
            quadricMatrix.setElementAt(0, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(0, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(0, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(0, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(0, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(0, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(0, 9, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            z = point2.getHomZ();
            w = point2.getHomW();
            quadricMatrix.setElementAt(1, 0, x * x);
            quadricMatrix.setElementAt(1, 1, y * y);
            quadricMatrix.setElementAt(1, 2, z * z);
            quadricMatrix.setElementAt(1, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(1, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(1, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(1, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(1, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(1, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(1, 9, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            z = point3.getHomZ();
            w = point3.getHomW();
            quadricMatrix.setElementAt(2, 0, x * x);
            quadricMatrix.setElementAt(2, 1, y * y);
            quadricMatrix.setElementAt(2, 2, z * z);
            quadricMatrix.setElementAt(2, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(2, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(2, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(2, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(2, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(2, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(2, 9, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            z = point4.getHomZ();
            w = point4.getHomW();
            quadricMatrix.setElementAt(3, 0, x * x);
            quadricMatrix.setElementAt(3, 1, y * y);
            quadricMatrix.setElementAt(3, 2, z * z);
            quadricMatrix.setElementAt(3, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(3, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(3, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(3, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(3, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(3, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(3, 9, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            z = point5.getHomZ();
            w = point5.getHomW();
            quadricMatrix.setElementAt(4, 0, x * x);
            quadricMatrix.setElementAt(4, 1, y * y);
            quadricMatrix.setElementAt(4, 2, z * z);
            quadricMatrix.setElementAt(4, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(4, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(4, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(4, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(4, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(4, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(4, 9, w * w);
            x = point6.getHomX();
            y = point6.getHomY();
            z = point6.getHomZ();
            w = point6.getHomW();
            quadricMatrix.setElementAt(5, 0, x * x);
            quadricMatrix.setElementAt(5, 1, y * y);
            quadricMatrix.setElementAt(5, 2, z * z);
            quadricMatrix.setElementAt(5, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(5, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(5, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(5, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(5, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(5, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(5, 9, w * w);
            x = point7.getHomX();
            y = point7.getHomY();
            z = point7.getHomZ();
            w = point7.getHomW();
            quadricMatrix.setElementAt(6, 0, x * x);
            quadricMatrix.setElementAt(6, 1, y * y);
            quadricMatrix.setElementAt(6, 2, z * z);
            quadricMatrix.setElementAt(6, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(6, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(6, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(6, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(6, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(6, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(6, 9, w * w);
            x = point8.getHomX();
            y = point8.getHomY();
            z = point8.getHomZ();
            w = point8.getHomW();
            quadricMatrix.setElementAt(7, 0, x * x);
            quadricMatrix.setElementAt(7, 1, y * y);
            quadricMatrix.setElementAt(7, 2, z * z);
            quadricMatrix.setElementAt(7, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(7, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(7, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(7, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(7, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(7, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(7, 9, w * w);
            x = point9.getHomX();
            y = point9.getHomY();
            z = point9.getHomZ();
            w = point9.getHomW();
            quadricMatrix.setElementAt(8, 0, x * x);
            quadricMatrix.setElementAt(8, 1, y * y);
            quadricMatrix.setElementAt(8, 2, z * z);
            quadricMatrix.setElementAt(8, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(8, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(8, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(8, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(8, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(8, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(8, 9, w * w);
        }

        quadric = new Quadric(point1, point2, point3, point4, point5, point6, point7, point8, point9);
        assertTrue(quadric.isLocus(point1, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point2, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point3, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point4, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point5, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point6, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point7, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point8, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point9, PRECISION_ERROR));

        // Force CoincidentPointsException
        final var finalPoint1 = point1;
        final var finalPoint2 = point2;
        final var finalPoint3 = point3;
        final var finalPoint4 = point4;
        final var finalPoint5 = point5;
        final var finalPoint6 = point6;
        final var finalPoint7 = point7;
        final var finalPoint8 = point8;
        assertThrows(CoincidentPointsException.class, () -> new Quadric(finalPoint1, finalPoint2, finalPoint3,
                finalPoint4, finalPoint5, finalPoint6, finalPoint7, finalPoint8, finalPoint8));
    }

    @Test
    void setParameters_whenValidCoefficients_coefficientGettersReturnSameValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {
        final var randomizer = new UniformRandomizer();

        final var quadric = new Quadric();
        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        quadric.setA(a);
        quadric.setB(b);
        quadric.setC(c);
        quadric.setD(d);
        quadric.setE(e);
        quadric.setF(f);
        quadric.setG(g);
        quadric.setH(h);
        quadric.setI(i);
        quadric.setJ(j);
        assertEquals(a, quadric.getA(), 0.0);
        assertEquals(b, quadric.getB(), 0.0);
        assertEquals(c, quadric.getC(), 0.0);
        assertEquals(d, quadric.getD(), 0.0);
        assertEquals(e, quadric.getE(), 0.0);
        assertEquals(f, quadric.getF(), 0.0);
        assertEquals(g, quadric.getG(), 0.0);
        assertEquals(h, quadric.getH(), 0.0);
        assertEquals(i, quadric.getI(), 0.0);
        assertEquals(j, quadric.getJ(), 0.0);

        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        quadric.setParameters(a, b, c, d, e, f, g, h, i, j);
        assertEquals(a, quadric.getA(), 0.0);
        assertEquals(b, quadric.getB(), 0.0);
        assertEquals(c, quadric.getC(), 0.0);
        assertEquals(d, quadric.getD(), 0.0);
        assertEquals(e, quadric.getE(), 0.0);
        assertEquals(f, quadric.getF(), 0.0);
        assertEquals(g, quadric.getG(), 0.0);
        assertEquals(h, quadric.getH(), 0.0);
        assertEquals(i, quadric.getI(), 0.0);
        assertEquals(j, quadric.getJ(), 0.0);

        var m = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m.setElementAt(0, 0, a);
        m.setElementAt(1, 1, b);
        m.setElementAt(2, 2, c);
        m.setElementAt(3, 3, j);
        m.setElementAt(1, 0, d);
        m.setElementAt(0, 1, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, f);
        m.setElementAt(0, 2, f);
        m.setElementAt(3, 0, g);
        m.setElementAt(0, 3, g);
        m.setElementAt(3, 1, h);
        m.setElementAt(1, 3, h);
        m.setElementAt(3, 2, i);
        m.setElementAt(2, 3, i);
        quadric.setParameters(m);
        assertEquals(m.getElementAt(0, 0), quadric.getA(), 0.0);
        assertEquals(m.getElementAt(1, 1), quadric.getB(), 0.0);
        assertEquals(m.getElementAt(2, 2), quadric.getC(), 0.0);
        assertEquals(m.getElementAt(1, 0), quadric.getD(), 0.0);
        assertEquals(m.getElementAt(2, 1), quadric.getE(), 0.0);
        assertEquals(m.getElementAt(2, 0), quadric.getF(), 0.0);
        assertEquals(m.getElementAt(3, 0), quadric.getG(), 0.0);
        assertEquals(m.getElementAt(3, 1), quadric.getH(), 0.0);
        assertEquals(m.getElementAt(3, 2), quadric.getI(), 0.0);

        // Force IllegalArgumentException
        final var wrongM3 = new Matrix(QUADRIC_ROWS + 1, QUADRIC_COLS + 1);
        assertThrows(IllegalArgumentException.class, () -> quadric.setParameters(wrongM3));

        // Force NonSymmetricMatrixException
        final var wrongM4 = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        wrongM4.setElementAt(0, 0, a);
        wrongM4.setElementAt(1, 1, b);
        wrongM4.setElementAt(2, 2, c);
        wrongM4.setElementAt(3, 3, j);
        wrongM4.setElementAt(1, 0, d);
        wrongM4.setElementAt(0, 1, d + 1.0);
        wrongM4.setElementAt(2, 1, e);
        wrongM4.setElementAt(1, 2, e + 1.0);
        wrongM4.setElementAt(2, 0, f);
        wrongM4.setElementAt(0, 2, f + 1.0);
        wrongM4.setElementAt(3, 0, g);
        wrongM4.setElementAt(0, 3, g + 1.0);
        wrongM4.setElementAt(3, 1, h);
        wrongM4.setElementAt(1, 3, h + 1.0);
        wrongM4.setElementAt(3, 2, i);
        wrongM4.setElementAt(2, 3, i + 1.0);
        assertThrows(NonSymmetricMatrixException.class, () -> quadric.setParameters(wrongM4));
        assertDoesNotThrow(() -> quadric.setParameters(wrongM4, 1.0));
    }

    @Test
    void asMatrix_whenValid_returnsExpectedMatrix() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        final var randomizer = new UniformRandomizer();
        final var quadric = new Quadric();
        final var m = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m.setElementAt(0, 0, a);
        m.setElementAt(1, 1, b);
        m.setElementAt(2, 2, c);
        m.setElementAt(3, 3, j);
        m.setElementAt(1, 0, d);
        m.setElementAt(0, 1, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, f);
        m.setElementAt(0, 2, f);
        m.setElementAt(3, 0, g);
        m.setElementAt(0, 3, g);
        m.setElementAt(3, 1, h);
        m.setElementAt(1, 3, h);
        m.setElementAt(3, 2, i);
        m.setElementAt(2, 3, i);
        quadric.setParameters(m);

        final var m2 = quadric.asMatrix();

        assertTrue(m.equals(m2));
    }

    @Test
    void isLocus_whenPointsOnAndOffShape_returnsExpectedResult() throws WrongSizeException, DecomposerException, NotReadyException, LockedException,
            com.irurueta.algebra.NotAvailableException, IllegalArgumentException,
            NonSymmetricMatrixException, CoincidentPointsException {

        var m = Matrix.createWithUniformRandomValues(9, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var point1 = new HomogeneousPoint3D(m.getElementAt(0, 0), m.getElementAt(0, 1),
                m.getElementAt(0, 2), m.getElementAt(0, 3));
        var point2 = new HomogeneousPoint3D(m.getElementAt(1, 0), m.getElementAt(1, 1),
                m.getElementAt(1, 2), m.getElementAt(1, 3));
        var point3 = new HomogeneousPoint3D(m.getElementAt(2, 0), m.getElementAt(2, 1),
                m.getElementAt(2, 2), m.getElementAt(2, 3));
        var point4 = new HomogeneousPoint3D(m.getElementAt(3, 0), m.getElementAt(3, 1),
                m.getElementAt(3, 2), m.getElementAt(3, 3));
        var point5 = new HomogeneousPoint3D(m.getElementAt(4, 0), m.getElementAt(4, 1),
                m.getElementAt(4, 2), m.getElementAt(4, 3));
        var point6 = new HomogeneousPoint3D(m.getElementAt(5, 0), m.getElementAt(5, 1),
                m.getElementAt(5, 2), m.getElementAt(5, 3));
        var point7 = new HomogeneousPoint3D(m.getElementAt(6, 0), m.getElementAt(6, 1),
                m.getElementAt(6, 2), m.getElementAt(6, 3));
        var point8 = new HomogeneousPoint3D(m.getElementAt(7, 0), m.getElementAt(7, 1),
                m.getElementAt(7, 2), m.getElementAt(7, 3));
        var point9 = new HomogeneousPoint3D(m.getElementAt(8, 0), m.getElementAt(8, 1),
                m.getElementAt(8, 2), m.getElementAt(8, 3));

        point1.normalize();
        point2.normalize();
        point3.normalize();
        point4.normalize();
        point5.normalize();
        point6.normalize();
        point7.normalize();
        point8.normalize();
        point9.normalize();

        // estimate quadric that lies inside provided 9 points
        var quadricMatrix = new Matrix(9, 10);
        var x = point1.getHomX();
        var y = point1.getHomY();
        var z = point1.getHomZ();
        var w = point1.getHomW();
        quadricMatrix.setElementAt(0, 0, x * x);
        quadricMatrix.setElementAt(0, 1, y * y);
        quadricMatrix.setElementAt(0, 2, z * z);
        quadricMatrix.setElementAt(0, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(0, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(0, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(0, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(0, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(0, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(0, 9, w * w);
        x = point2.getHomX();
        y = point2.getHomY();
        z = point2.getHomZ();
        w = point2.getHomW();
        quadricMatrix.setElementAt(1, 0, x * x);
        quadricMatrix.setElementAt(1, 1, y * y);
        quadricMatrix.setElementAt(1, 2, z * z);
        quadricMatrix.setElementAt(1, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(1, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(1, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(1, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(1, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(1, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(1, 9, w * w);
        x = point3.getHomX();
        y = point3.getHomY();
        z = point3.getHomZ();
        w = point3.getHomW();
        quadricMatrix.setElementAt(2, 0, x * x);
        quadricMatrix.setElementAt(2, 1, y * y);
        quadricMatrix.setElementAt(2, 2, z * z);
        quadricMatrix.setElementAt(2, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(2, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(2, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(2, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(2, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(2, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(2, 9, w * w);
        x = point4.getHomX();
        y = point4.getHomY();
        z = point4.getHomZ();
        w = point4.getHomW();
        quadricMatrix.setElementAt(3, 0, x * x);
        quadricMatrix.setElementAt(3, 1, y * y);
        quadricMatrix.setElementAt(3, 2, z * z);
        quadricMatrix.setElementAt(3, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(3, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(3, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(3, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(3, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(3, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(3, 9, w * w);
        x = point5.getHomX();
        y = point5.getHomY();
        z = point5.getHomZ();
        w = point5.getHomW();
        quadricMatrix.setElementAt(4, 0, x * x);
        quadricMatrix.setElementAt(4, 1, y * y);
        quadricMatrix.setElementAt(4, 2, z * z);
        quadricMatrix.setElementAt(4, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(4, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(4, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(4, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(4, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(4, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(4, 9, w * w);
        x = point6.getHomX();
        y = point6.getHomY();
        z = point6.getHomZ();
        w = point6.getHomW();
        quadricMatrix.setElementAt(5, 0, x * x);
        quadricMatrix.setElementAt(5, 1, y * y);
        quadricMatrix.setElementAt(5, 2, z * z);
        quadricMatrix.setElementAt(5, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(5, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(5, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(5, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(5, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(5, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(5, 9, w * w);
        x = point7.getHomX();
        y = point7.getHomY();
        z = point7.getHomZ();
        w = point7.getHomW();
        quadricMatrix.setElementAt(6, 0, x * x);
        quadricMatrix.setElementAt(6, 1, y * y);
        quadricMatrix.setElementAt(6, 2, z * z);
        quadricMatrix.setElementAt(6, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(6, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(6, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(6, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(6, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(6, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(6, 9, w * w);
        x = point8.getHomX();
        y = point8.getHomY();
        z = point8.getHomZ();
        w = point8.getHomW();
        quadricMatrix.setElementAt(7, 0, x * x);
        quadricMatrix.setElementAt(7, 1, y * y);
        quadricMatrix.setElementAt(7, 2, z * z);
        quadricMatrix.setElementAt(7, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(7, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(7, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(7, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(7, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(7, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(7, 9, w * w);
        x = point9.getHomX();
        y = point9.getHomY();
        z = point9.getHomZ();
        w = point9.getHomW();
        quadricMatrix.setElementAt(8, 0, x * x);
        quadricMatrix.setElementAt(8, 1, y * y);
        quadricMatrix.setElementAt(8, 2, z * z);
        quadricMatrix.setElementAt(8, 3, 2.0 * x * y);
        quadricMatrix.setElementAt(8, 4, 2.0 * x * z);
        quadricMatrix.setElementAt(8, 5, 2.0 * y * z);
        quadricMatrix.setElementAt(8, 6, 2.0 * x * w);
        quadricMatrix.setElementAt(8, 7, 2.0 * y * w);
        quadricMatrix.setElementAt(8, 8, 2.0 * z * w);
        quadricMatrix.setElementAt(8, 9, w * w);

        while (com.irurueta.algebra.Utils.rank(quadricMatrix) < 9) {
            m = Matrix.createWithUniformRandomValues(9, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint3D(m.getElementAt(0, 0), m.getElementAt(0, 1),
                    m.getElementAt(0, 2), m.getElementAt(0, 3));
            point2 = new HomogeneousPoint3D(m.getElementAt(1, 0), m.getElementAt(1, 1),
                    m.getElementAt(1, 2), m.getElementAt(1, 3));
            point3 = new HomogeneousPoint3D(m.getElementAt(2, 0), m.getElementAt(2, 1),
                    m.getElementAt(2, 2), m.getElementAt(2, 3));
            point4 = new HomogeneousPoint3D(m.getElementAt(3, 0), m.getElementAt(3, 1),
                    m.getElementAt(3, 2), m.getElementAt(3, 3));
            point5 = new HomogeneousPoint3D(m.getElementAt(4, 0), m.getElementAt(4, 1),
                    m.getElementAt(4, 2), m.getElementAt(4, 3));
            point6 = new HomogeneousPoint3D(m.getElementAt(5, 0), m.getElementAt(5, 1),
                    m.getElementAt(5, 2), m.getElementAt(5, 3));
            point7 = new HomogeneousPoint3D(m.getElementAt(6, 0), m.getElementAt(6, 1),
                    m.getElementAt(6, 2), m.getElementAt(6, 3));
            point8 = new HomogeneousPoint3D(m.getElementAt(7, 0), m.getElementAt(7, 1),
                    m.getElementAt(7, 2), m.getElementAt(7, 3));
            point9 = new HomogeneousPoint3D(m.getElementAt(8, 0), m.getElementAt(8, 1),
                    m.getElementAt(8, 2), m.getElementAt(8, 3));

            point1.normalize();
            point2.normalize();
            point3.normalize();
            point4.normalize();
            point5.normalize();
            point6.normalize();
            point7.normalize();
            point8.normalize();
            point9.normalize();

            // estimate quadric that lies inside provided 9 points
            quadricMatrix = new Matrix(9, 10);
            x = point1.getHomX();
            y = point1.getHomY();
            z = point1.getHomZ();
            w = point1.getHomW();
            quadricMatrix.setElementAt(0, 0, x * x);
            quadricMatrix.setElementAt(0, 1, y * y);
            quadricMatrix.setElementAt(0, 2, z * z);
            quadricMatrix.setElementAt(0, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(0, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(0, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(0, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(0, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(0, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(0, 9, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            z = point2.getHomZ();
            w = point2.getHomW();
            quadricMatrix.setElementAt(1, 0, x * x);
            quadricMatrix.setElementAt(1, 1, y * y);
            quadricMatrix.setElementAt(1, 2, z * z);
            quadricMatrix.setElementAt(1, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(1, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(1, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(1, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(1, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(1, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(1, 9, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            z = point3.getHomZ();
            w = point3.getHomW();
            quadricMatrix.setElementAt(2, 0, x * x);
            quadricMatrix.setElementAt(2, 1, y * y);
            quadricMatrix.setElementAt(2, 2, z * z);
            quadricMatrix.setElementAt(2, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(2, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(2, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(2, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(2, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(2, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(2, 9, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            z = point4.getHomZ();
            w = point4.getHomW();
            quadricMatrix.setElementAt(3, 0, x * x);
            quadricMatrix.setElementAt(3, 1, y * y);
            quadricMatrix.setElementAt(3, 2, z * z);
            quadricMatrix.setElementAt(3, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(3, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(3, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(3, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(3, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(3, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(3, 9, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            z = point5.getHomZ();
            w = point5.getHomW();
            quadricMatrix.setElementAt(4, 0, x * x);
            quadricMatrix.setElementAt(4, 1, y * y);
            quadricMatrix.setElementAt(4, 2, z * z);
            quadricMatrix.setElementAt(4, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(4, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(4, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(4, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(4, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(4, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(4, 9, w * w);
            x = point6.getHomX();
            y = point6.getHomY();
            z = point6.getHomZ();
            w = point6.getHomW();
            quadricMatrix.setElementAt(5, 0, x * x);
            quadricMatrix.setElementAt(5, 1, y * y);
            quadricMatrix.setElementAt(5, 2, z * z);
            quadricMatrix.setElementAt(5, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(5, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(5, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(5, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(5, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(5, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(5, 9, w * w);
            x = point7.getHomX();
            y = point7.getHomY();
            z = point7.getHomZ();
            w = point7.getHomW();
            quadricMatrix.setElementAt(6, 0, x * x);
            quadricMatrix.setElementAt(6, 1, y * y);
            quadricMatrix.setElementAt(6, 2, z * z);
            quadricMatrix.setElementAt(6, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(6, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(6, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(6, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(6, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(6, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(6, 9, w * w);
            x = point8.getHomX();
            y = point8.getHomY();
            z = point8.getHomZ();
            w = point8.getHomW();
            quadricMatrix.setElementAt(7, 0, x * x);
            quadricMatrix.setElementAt(7, 1, y * y);
            quadricMatrix.setElementAt(7, 2, z * z);
            quadricMatrix.setElementAt(7, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(7, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(7, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(7, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(7, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(7, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(7, 9, w * w);
            x = point9.getHomX();
            y = point9.getHomY();
            z = point9.getHomZ();
            w = point9.getHomW();
            quadricMatrix.setElementAt(8, 0, x * x);
            quadricMatrix.setElementAt(8, 1, y * y);
            quadricMatrix.setElementAt(8, 2, z * z);
            quadricMatrix.setElementAt(8, 3, 2.0 * x * y);
            quadricMatrix.setElementAt(8, 4, 2.0 * x * z);
            quadricMatrix.setElementAt(8, 5, 2.0 * y * z);
            quadricMatrix.setElementAt(8, 6, 2.0 * x * w);
            quadricMatrix.setElementAt(8, 7, 2.0 * y * w);
            quadricMatrix.setElementAt(8, 8, 2.0 * z * w);
            quadricMatrix.setElementAt(8, 9, w * w);
        }

        final var decomposer = new SingularValueDecomposer(quadricMatrix);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var a = v.getElementAt(0, 9);
        final var b = v.getElementAt(1, 9);
        final var c = v.getElementAt(2, 9);
        final var d = v.getElementAt(3, 9);

        final var f = v.getElementAt(4, 9);
        final var e = v.getElementAt(5, 9);

        final var g = v.getElementAt(6, 9);
        final var h = v.getElementAt(7, 9);
        final var i = v.getElementAt(8, 9);
        final var j = v.getElementAt(9, 9);

        final var quadricPoint = new Matrix(QUADRIC_ROWS, 1);
        quadricPoint.setElementAt(0, 0, point1.getHomX());
        quadricPoint.setElementAt(1, 0, point1.getHomY());
        quadricPoint.setElementAt(2, 0, point1.getHomZ());
        quadricPoint.setElementAt(3, 0, point1.getHomW());

        var norm = com.irurueta.algebra.Utils.normF(quadricPoint);
        quadricPoint.multiplyByScalar(1.0 / norm);

        final var resultQuadricMatrix = new Matrix(QUADRIC_ROWS, QUADRIC_COLS);
        resultQuadricMatrix.setElementAt(0, 0, a);
        resultQuadricMatrix.setElementAt(1, 1, b);
        resultQuadricMatrix.setElementAt(2, 2, c);
        resultQuadricMatrix.setElementAt(3, 3, j);
        resultQuadricMatrix.setElementAt(1, 0, d);
        resultQuadricMatrix.setElementAt(0, 1, d);
        resultQuadricMatrix.setElementAt(2, 1, e);
        resultQuadricMatrix.setElementAt(1, 2, e);
        resultQuadricMatrix.setElementAt(2, 0, f);
        resultQuadricMatrix.setElementAt(0, 2, f);
        resultQuadricMatrix.setElementAt(3, 0, g);
        resultQuadricMatrix.setElementAt(0, 3, g);
        resultQuadricMatrix.setElementAt(3, 1, h);
        resultQuadricMatrix.setElementAt(1, 3, h);
        resultQuadricMatrix.setElementAt(3, 2, i);
        resultQuadricMatrix.setElementAt(2, 3, i);

        norm = com.irurueta.algebra.Utils.normF(resultQuadricMatrix);
        resultQuadricMatrix.multiplyByScalar(1.0 / norm);

        // find plane tangent to quadric resultQuadricMatrix at point
        // quadricPoint
        final var planeParams = resultQuadricMatrix.multiplyAndReturnNew(quadricPoint);

        norm = com.irurueta.algebra.Utils.normF(planeParams);
        planeParams.multiplyByScalar(1.0 / norm);

        // use director vector of tangent plane to find a point outside quadric
        var directVectorA = planeParams.getElementAt(0, 0);
        var directVectorB = planeParams.getElementAt(1, 0);
        var directVectorC = planeParams.getElementAt(2, 0);
        final var directVectorNorm = Math.sqrt(directVectorA * directVectorA + directVectorB * directVectorB
                + directVectorC * directVectorC);
        directVectorA /= directVectorNorm;
        directVectorB /= directVectorNorm;
        directVectorC /= directVectorNorm;
        final var outsidePoint = new InhomogeneousPoint3D(
                point1.getInhomX() + directVectorA,
                point1.getInhomY() + directVectorB,
                point1.getInhomZ() + directVectorC);

        // instantiate new quadric instance
        final var quadric = new Quadric(resultQuadricMatrix);

        // check that initial 5 points lie inside the quadric
        assertTrue(quadric.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point5, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point6, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point7, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point8, LOCUS_THRESHOLD));
        assertTrue(quadric.isLocus(point9, LOCUS_THRESHOLD));

        // check point outside of quadric
        assertFalse(quadric.isLocus(outsidePoint, LOCUS_THRESHOLD));

        // test constructor from 9 points
        final var quadric2 = new Quadric(point1, point2, point3, point4, point5, point6, point7, point8, point9);
        assertTrue(quadric2.isLocus(point1, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point2, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point3, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point4, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point5, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point6, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point7, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point8, LOCUS_THRESHOLD));
        assertTrue(quadric2.isLocus(point9, LOCUS_THRESHOLD));
    }

    @Test
    void angleBetweenPoints_whenValid_returnsExpectedAngle() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        // initial 3D points
        final var point1Matrix = Matrix.createWithUniformRandomValues(HOM_COORDS,
                1, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var point2Matrix = Matrix.createWithUniformRandomValues(HOM_COORDS,
                1, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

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

        // compute quadric matrix as the product of transposed transform matrix
        // with itself
        final var transposedTransform = transform.transposeAndReturnNew();
        final var quadricMatrix = transposedTransform.multiplyAndReturnNew(transform);

        // normalize conic matrix
        final var normQuadric = com.irurueta.algebra.Utils.normF(quadricMatrix);
        quadricMatrix.multiplyByScalar(1.0 / normQuadric);

        final var quadric = new Quadric(quadricMatrix);

        final var point1 = new HomogeneousPoint3D(point1Matrix.getElementAt(0, 0),
                point1Matrix.getElementAt(1, 0),
                point1Matrix.getElementAt(2, 0),
                point1Matrix.getElementAt(3, 0));
        final var point2 = new HomogeneousPoint3D(point2Matrix.getElementAt(0, 0),
                point2Matrix.getElementAt(1, 0),
                point2Matrix.getElementAt(2, 0),
                point2Matrix.getElementAt(3, 0));

        assertEquals(quadric.angleBetweenPoints(point1, point2), angle, PRECISION_ERROR);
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
            matrixPoint2.setElementAt(0, 0, matrixPoint1.getElementAt(1, 0) +
                    matrixPoint1.getElementAt(2, 0) +
                    matrixPoint1.getElementAt(3, 0));
            matrixPoint2.setElementAt(1, 0, -matrixPoint1.getElementAt(0, 0));
            matrixPoint2.setElementAt(2, 0, -matrixPoint1.getElementAt(0, 0));
            matrixPoint2.setElementAt(3, 0, -matrixPoint1.getElementAt(0, 0));

            norm = com.irurueta.algebra.Utils.normF(matrixPoint2);
            matrixPoint2.multiplyByScalar(1.0 / norm);

            var transform = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
            while (com.irurueta.algebra.Utils.rank(transform) < 4) {
                transform = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                        MAX_RANDOM_VALUE);
            }

            final var invTransform = com.irurueta.algebra.Utils.inverse(transform);

            var transformPointMatrix1 = transform.multiplyAndReturnNew(matrixPoint1);
            var transformPointMatrix2 = transform.multiplyAndReturnNew(matrixPoint2);

            final var transInvTransform = invTransform.transposeAndReturnNew();

            final var quadricMatrix = transInvTransform.multiplyAndReturnNew(invTransform);
            norm = com.irurueta.algebra.Utils.normF(quadricMatrix);
            quadricMatrix.multiplyByScalar(1.0 / norm);

            var transformPoint1 = new HomogeneousPoint3D(transformPointMatrix1.toArray());
            var transformPoint2 = new HomogeneousPoint3D(transformPointMatrix2.toArray());

            final var quadric = new Quadric(quadricMatrix);

            assertTrue(quadric.arePerpendicularPoints(transformPoint1, transformPoint2, PERPENDICULAR_THRESHOLD));
            assertEquals(quadric.arePerpendicularPoints(transformPoint1, transformPoint2,
                    Quadric.DEFAULT_PERPENDICULAR_THRESHOLD),
                    quadric.arePerpendicularPoints(transformPoint1, transformPoint2));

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

            transformPoint1 = new HomogeneousPoint3D(transformPointMatrix1.toArray());
            transformPoint2 = new HomogeneousPoint3D(transformPointMatrix2.toArray());

            if (quadric.arePerpendicularPoints(transformPoint1, transformPoint2,
                    5.0 * PERPENDICULAR_THRESHOLD)) {
                continue;
            }
            assertFalse(quadric.arePerpendicularPoints(transformPoint1, transformPoint2,
                    5.0 * PERPENDICULAR_THRESHOLD));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void getDualQuadric_whenValid_returnsEquivalentDualQuadric() throws WrongSizeException, DecomposerException, RankDeficientMatrixException,
            IllegalArgumentException, NonSymmetricMatrixException, DualQuadricNotAvailableException {

        var transformMatrix = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                MAX_RANDOM_VALUE);
        while (com.irurueta.algebra.Utils.rank(transformMatrix) != 4) {
            transformMatrix = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE,
                    MAX_RANDOM_VALUE);
        }

        final var transformTransposedMatrix = transformMatrix.transposeAndReturnNew();

        final var quadricMatrix = transformTransposedMatrix.multiplyAndReturnNew(transformMatrix);

        final var dualQuadricMatrix = com.irurueta.algebra.Utils.inverse(quadricMatrix);

        final var quadric = new Quadric(quadricMatrix);
        final var dualQuadric = quadric.getDualQuadric();
        final var dualQuadricMatrix2 = dualQuadric.asMatrix();

        // normalize dual conic matrices
        var norm = com.irurueta.algebra.Utils.normF(dualQuadricMatrix);
        dualQuadricMatrix.multiplyByScalar(1.0 / norm);

        norm = com.irurueta.algebra.Utils.normF(dualQuadricMatrix2);
        dualQuadricMatrix2.multiplyByScalar(1.0 / norm);

        // compute difference of normalized dual conic matrices
        final var diffMatrix = dualQuadricMatrix.subtractAndReturnNew(dualQuadricMatrix2);

        // ensure that difference matrix is almost zero by checking its norm
        norm = com.irurueta.algebra.Utils.normF(diffMatrix);
        assertEquals(0.0, norm, PRECISION_ERROR);
    }

    @Test
    void setParametersFromPoints_whenValidPoints_setsExpectedParameters() throws WrongSizeException, CoincidentPointsException {
        var m = Matrix.createWithUniformRandomValues(9, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var point1 = new HomogeneousPoint3D(m.getElementAt(0, 0),
                m.getElementAt(0, 1), m.getElementAt(0, 2), 1.0);
        var point2 = new HomogeneousPoint3D(m.getElementAt(1, 0),
                m.getElementAt(1, 1), m.getElementAt(1, 2), 1.0);
        var point3 = new HomogeneousPoint3D(m.getElementAt(2, 0),
                m.getElementAt(2, 1), m.getElementAt(2, 2), 1.0);
        var point4 = new HomogeneousPoint3D(m.getElementAt(3, 0),
                m.getElementAt(3, 1), m.getElementAt(3, 2), 1.0);
        var point5 = new HomogeneousPoint3D(m.getElementAt(4, 0),
                m.getElementAt(4, 1), m.getElementAt(4, 2), 1.0);
        var point6 = new HomogeneousPoint3D(m.getElementAt(5, 0),
                m.getElementAt(5, 1), m.getElementAt(5, 2), 1.0);
        var point7 = new HomogeneousPoint3D(m.getElementAt(6, 0),
                m.getElementAt(6, 1), m.getElementAt(6, 2), 1.0);
        var point8 = new HomogeneousPoint3D(m.getElementAt(7, 0),
                m.getElementAt(7, 1), m.getElementAt(7, 2), 1.0);
        var point9 = new HomogeneousPoint3D(m.getElementAt(8, 0),
                m.getElementAt(8, 1), m.getElementAt(8, 2), 1.0);

        final var quadric = new Quadric();
        quadric.setParametersFromPoints(point1, point2, point3, point4, point5, point6, point7, point8, point9);

        assertTrue(quadric.isLocus(point1, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point2, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point3, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point4, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point5, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point6, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point7, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point8, PRECISION_ERROR));
        assertTrue(quadric.isLocus(point9, PRECISION_ERROR));

        // Force CoincidentPointsException
        assertThrows(CoincidentPointsException.class,
                () -> quadric.setParametersFromPoints(point1, point2, point3, point4, point5, point6, point7, point8,
                        point8));
    }

    @Test
    void normalize_whenNotNormalized_normalizesValues() throws WrongSizeException, IllegalArgumentException, NonSymmetricMatrixException {

        final var t = Matrix.createWithUniformRandomValues(HOM_COORDS, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var transT = t.transposeAndReturnNew();

        // make symmetric matrix
        final var quadricMatrix = transT.multiplyAndReturnNew(t);

        final var quadric = new Quadric(quadricMatrix);
        assertFalse(quadric.isNormalized());

        // normalize quadric
        quadric.normalize();
        assertTrue(quadric.isNormalized());

        // return quadric as matrix
        final var quadricMatrix2 = quadric.asMatrix();

        // compare that both matrices are equal up to scale, for that reason we
        // first normalize both matrices
        var norm = com.irurueta.algebra.Utils.normF(quadricMatrix);
        quadricMatrix.multiplyByScalar(1.0 / norm);

        norm = com.irurueta.algebra.Utils.normF(quadricMatrix2);
        quadricMatrix2.multiplyByScalar(1.0 / norm);

        // compute their difference
        final var diffMatrix = quadricMatrix.subtractAndReturnNew(quadricMatrix2);

        // finally, ensure that the norm of the difference matrix is almost zero
        // up to machine precision
        norm = com.irurueta.algebra.Utils.normF(diffMatrix);
        assertEquals(0.0, norm, PRECISION_ERROR);

        // check that when setting new values quadric becomes non-normalized
        final var randomizer = new UniformRandomizer();
        final var value = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        quadric.setA(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setB(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setC(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setD(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setE(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setF(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setG(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setH(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setI(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setJ(value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setParameters(value, value, value, value, value, value, value, value, value, value);
        assertFalse(quadric.isNormalized());

        quadric.normalize();
        assertTrue(quadric.isNormalized());
        quadric.setParameters(quadricMatrix);
        assertFalse(quadric.isNormalized());

        // when setting all values to zero, attempting to normalize has no effect
        quadric.setParameters(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertFalse(quadric.isNormalized());
        quadric.normalize();
        assertFalse(quadric.isNormalized());
    }

    @Test
    void getTangentPlaneAt_whenPointOnShape_returnsTangentPlane() throws NotLocusException {
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var radius = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            final var sphere = new Sphere(center, radius);
            final var quadric = sphere.toQuadric();

            final var angle1 = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var angle2 = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
            final var point = new HomogeneousPoint3D(
                    center.getInhomX() + radius * Math.cos(angle1) * Math.cos(angle2),
                    center.getInhomY() + radius * Math.sin(angle1) * Math.cos(angle2),
                    center.getInhomZ() + radius * Math.sin(angle2),
                    1.0);
            point.normalize();

            assertTrue(sphere.isLocus(point));
            assertTrue(quadric.isLocus(point));

            // find tangent plane at locus point
            final var plane = sphere.getTangentPlaneAt(point);
            final var plane2 = quadric.getTangentPlaneAt(point);
            final var plane3 = new Plane();
            quadric.tangentPlaneAt(point, plane3, ABSOLUTE_ERROR);
            final var plane4 = new Plane();
            quadric.tangentPlaneAt(point, plane4, ABSOLUTE_ERROR);

            assertTrue(plane.equals(plane2, ABSOLUTE_ERROR));
            assertTrue(plane.equals(plane3, ABSOLUTE_ERROR));
            assertTrue(plane.equals(plane4, ABSOLUTE_ERROR));

            // check that point is also at plane's locus
            assertTrue(plane.isLocus(point, ABSOLUTE_ERROR));
            assertTrue(plane2.isLocus(point, ABSOLUTE_ERROR));

            final var directorVector = plane.getDirectorVector();
            final var directorVector2 = plane2.getDirectorVector();

            final var pointVector = new double[]{
                    point.getInhomX() - center.getInhomX(),
                    point.getInhomY() - center.getInhomY(),
                    point.getInhomZ() - center.getInhomZ()
            };

            // normalize both vectors
            final var norm1 = com.irurueta.algebra.Utils.normF(directorVector);
            final var norm1b = com.irurueta.algebra.Utils.normF(directorVector2);
            final var norm2 = com.irurueta.algebra.Utils.normF(pointVector);

            final var vector1 = new double[3];
            final var vector1b = new double[3];
            final var vector2 = new double[3];
            ArrayUtils.multiplyByScalar(directorVector, 1.0 / norm1, vector1);
            ArrayUtils.multiplyByScalar(directorVector2, 1.0 / norm1b, vector1b);
            ArrayUtils.multiplyByScalar(pointVector, 1.0 / norm2, vector2);
            // check that both normalized vectors are equal
            assertArrayEquals(vector1, vector2, ABSOLUTE_ERROR);
            assertArrayEquals(vector1b, vector2, ABSOLUTE_ERROR);
        }
    }

    @Test
    void intersectWithPlane_whenSphereAndXYPlane_returnsExpectedCircle() {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var radius = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var sphere = new Sphere(center, radius);
        final var quadric = sphere.toQuadric();

        // create xy plane at z value of sphere center
        final var directorVector = new double[]{0.0, 0.0, 1.0};
        ArrayUtils.normalize(directorVector);

        final var plane = new Plane(center, directorVector);

        assertTrue(plane.isLocus(center));

        final var conic1 = quadric.intersectWith(plane);
        final var conic2 = new Conic();
        quadric.intersectWith(plane, conic2);

        assertEquals(conic1.getA(), conic2.getA(), ABSOLUTE_ERROR);
        assertEquals(conic1.getB(), conic2.getB(), ABSOLUTE_ERROR);
        assertEquals(conic1.getC(), conic2.getC(), ABSOLUTE_ERROR);
        assertEquals(conic1.getD(), conic2.getD(), ABSOLUTE_ERROR);
        assertEquals(conic1.getE(), conic2.getE(), ABSOLUTE_ERROR);
        assertEquals(conic1.getF(), conic2.getF(), ABSOLUTE_ERROR);

        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic1.getConicType());
        assertEquals(ConicType.CIRCLE_CONIC_TYPE, conic2.getConicType());

        final var circle = new Circle(conic1);

        final var circleCenter = circle.getCenter();
        final var circleRadius = circle.getRadius();

        assertEquals(circleCenter.getInhomX(), center.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(circleCenter.getInhomY(), center.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(radius, circleRadius, ABSOLUTE_ERROR);
    }

    @Test
    void intersectWithPlane_whenSphereAndAnyPlane_returnsExpectedCircle() throws AlgebraException, GeometryException {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var radius = Math.abs(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var sphere = new Sphere(center, radius);
        final var quadric = sphere.toQuadric();

        final var directorVector = new double[3];
        randomizer.fill(directorVector);
        ArrayUtils.normalize(directorVector);

        final var plane = new Plane(center, directorVector);

        assertTrue(plane.isLocus(center));

        final var conic1 = quadric.intersectWith(plane);
        final var conic2 = new Conic();
        quadric.intersectWith(plane, conic2);

        assertEquals(conic1.getA(), conic2.getA(), ABSOLUTE_ERROR);
        assertEquals(conic1.getB(), conic2.getB(), ABSOLUTE_ERROR);
        assertEquals(conic1.getC(), conic2.getC(), ABSOLUTE_ERROR);
        assertEquals(conic1.getD(), conic2.getD(), ABSOLUTE_ERROR);
        assertEquals(conic1.getE(), conic2.getE(), ABSOLUTE_ERROR);
        assertEquals(conic1.getF(), conic2.getF(), ABSOLUTE_ERROR);

        // conic is not a circle because it is expressed in terms of
        // quadric coordinates, not on plane coordinates
        assertEquals(ConicType.ELLIPSE_CONIC_TYPE, conic1.getConicType());
        assertEquals(ConicType.ELLIPSE_CONIC_TYPE, conic2.getConicType());

        // Rotate plane and quadric to make it an xy-plane
        final var directorVector2 = new double[]{0.0, 0.0, 1.0};
        final var angle = ArrayUtils.angle(directorVector, directorVector2);
        final var axis = Utils.crossProduct(directorVector, directorVector2);

        final var rotation = new AxisRotation3D(axis, angle);

        // translate quadric and plane to origin
        var transformation = new EuclideanTransformation3D(new double[]{
                        -center.getInhomX(),
                        -center.getInhomY(),
                        -center.getInhomZ()});

        var transformedQuadric = transformation.transformAndReturnNew(quadric);
        var transformedPlane = transformation.transformAndReturnNew(plane);
        var transformedCenter = transformation.transformAndReturnNew(center);

        // center is at the origin
        assertTrue(transformedCenter.equals(new InhomogeneousPoint3D(), ABSOLUTE_ERROR));

        // plane is at the origin
        assertTrue(transformedPlane.isLocus(transformedCenter, ABSOLUTE_ERROR));

        // sphere is at the origin and has same size
        final var transformedSphere = new Sphere(transformedQuadric);

        assertTrue(transformedSphere.getCenter().equals(transformedCenter, ABSOLUTE_ERROR));
        assertEquals(transformedSphere.getRadius(), radius, ABSOLUTE_ERROR);

        // rotate plane and quadric
        transformation = new EuclideanTransformation3D(rotation);
        transformedQuadric = transformation.transformAndReturnNew(transformedQuadric);
        transformedPlane = transformation.transformAndReturnNew(transformedPlane);
        transformedCenter = transformation.transformAndReturnNew(transformedCenter);

        // center is at the origin
        assertTrue(transformedCenter.equals(new InhomogeneousPoint3D(), ABSOLUTE_ERROR));

        // plane is at the origin and rotated
        transformedPlane.normalize();
        assertTrue(transformedPlane.isLocus(transformedCenter, ABSOLUTE_ERROR));

        var transformedDirectorVector = transformedPlane.getDirectorVector();
        assertArrayEquals(transformedDirectorVector, directorVector2, ABSOLUTE_ERROR);

        // because of numerical accuracy, transformed quadric is an ellipsoid rather
        // than an ellipse, but having almost equal semi-axes.

        var conic3 = transformedQuadric.intersectWith(transformedPlane);

        // because of numerical accuracy, conic is considered an ellipse, but
        // the ellipse has almost equal semi-minor and semi-major axes
        var ellipse = new Ellipse(conic3);

        var ellipseCenter = ellipse.getCenter();
        var semiMajorAxis = ellipse.getSemiMajorAxis();
        var semiMinorAxis = ellipse.getSemiMinorAxis();

        // check that conic is centered at origin and keeps radius
        assertEquals(0.0, ellipseCenter.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, ellipseCenter.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(radius, semiMajorAxis, ABSOLUTE_ERROR);
        assertEquals(radius, semiMinorAxis, ABSOLUTE_ERROR);

        assertTrue(conic3.getConicType() == ConicType.CIRCLE_CONIC_TYPE
                || conic3.getConicType() == ConicType.ELLIPSE_CONIC_TYPE);

        // transform plane and quadric to their original position (but now they are
        // rotated so that plane points towards z axis)
        transformation = new EuclideanTransformation3D(new double[]{
                center.getInhomX(),
                center.getInhomY(),
                center.getInhomZ()});

        transformedQuadric = transformation.transformAndReturnNew(transformedQuadric);
        transformedPlane = transformation.transformAndReturnNew(transformedPlane);
        transformedCenter = transformation.transformAndReturnNew(transformedCenter);

        // center is at the original position
        assertTrue(transformedCenter.equals(center, ABSOLUTE_ERROR));

        // plane is at the original position and rotated
        transformedPlane.normalize();
        assertTrue(transformedPlane.isLocus(center, ABSOLUTE_ERROR));

        transformedDirectorVector = transformedPlane.getDirectorVector();
        assertArrayEquals(ArrayUtils.normalizeAndReturnNew(transformedDirectorVector), directorVector2, ABSOLUTE_ERROR);

        // because of numerical accuracy, transformed quadric is an ellipsoid rather
        // than an ellipse, but having almost equal semi-axes.

        conic3 = transformedQuadric.intersectWith(transformedPlane);

        ellipse = new Ellipse(conic3);

        ellipseCenter = ellipse.getCenter();
        semiMajorAxis = ellipse.getSemiMajorAxis();
        semiMinorAxis = ellipse.getSemiMinorAxis();

        // check that conic is centered at origin and keeps radius
        assertEquals(ellipseCenter.getInhomX(), center.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(ellipseCenter.getInhomY(), center.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(radius, semiMajorAxis, ABSOLUTE_ERROR);
        assertEquals(radius, semiMinorAxis, ABSOLUTE_ERROR);

        assertTrue(conic3.getConicType() == ConicType.CIRCLE_CONIC_TYPE
                || conic3.getConicType() == ConicType.ELLIPSE_CONIC_TYPE);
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
        var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var quadric1 = new Quadric(a, b, c, d, e, f, g, h, i, j);

        // check
        assertEquals(a, quadric1.getA(), 0.0);
        assertEquals(b, quadric1.getB(), 0.0);
        assertEquals(c, quadric1.getC(), 0.0);
        assertEquals(d, quadric1.getD(), 0.0);
        assertEquals(e, quadric1.getE(), 0.0);
        assertEquals(f, quadric1.getF(), 0.0);
        assertEquals(g, quadric1.getG(), 0.0);
        assertEquals(h, quadric1.getH(), 0.0);
        assertEquals(i, quadric1.getI(), 0.0);
        assertEquals(j, quadric1.getJ(), 0.0);
        assertFalse(quadric1.isNormalized());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(quadric1);
        final var quadric2 = SerializationHelper.<Quadric>deserialize(bytes);

        // check
        assertEquals(quadric1.getA(), quadric2.getA(), 0.0);
        assertEquals(quadric1.getB(), quadric2.getB(), 0.0);
        assertEquals(quadric1.getC(), quadric2.getC(), 0.0);
        assertEquals(quadric1.getD(), quadric2.getD(), 0.0);
        assertEquals(quadric1.getE(), quadric2.getE(), 0.0);
        assertEquals(quadric1.getF(), quadric2.getF(), 0.0);
        assertEquals(quadric1.getG(), quadric2.getG(), 0.0);
        assertEquals(quadric1.getH(), quadric2.getH(), 0.0);
        assertEquals(quadric1.getI(), quadric2.getI(), 0.0);
        assertEquals(quadric1.getJ(), quadric2.getJ(), 0.0);
        assertEquals(quadric1.isNormalized(), quadric2.isNormalized());
    }

    /**
     * Checks that the closest point of a unit sphere to an outside point is its
     * radial projection, using every overload.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenUnitSphereAndPointOutside_returnsRadialProjection() throws DegenerateQuadricException {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 5.0);

        final var closest1 = sphere.getClosestPoint(point);
        final var closest2 = sphere.getClosestPoint(point, CLOSEST_POINT_THRESHOLD);
        final var closest3 = Point3D.create();
        sphere.closestPoint(point, closest3, CLOSEST_POINT_THRESHOLD);

        for (final var closest : new Point3D[]{closest1, closest2, closest3}) {
            assertEquals(0.0, closest.getInhomX(), CLOSEST_POINT_ERROR);
            assertEquals(0.0, closest.getInhomY(), CLOSEST_POINT_ERROR);
            assertEquals(1.0, closest.getInhomZ(), CLOSEST_POINT_ERROR);
        }
        assertEquals(4.0, sphere.getShortestDistance(point), CLOSEST_POINT_ERROR);
        assertEquals(4.0, sphere.getShortestDistance(point, CLOSEST_POINT_THRESHOLD), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks that when the query point is the center of a sphere, the point of
     * the sphere along the positive x axis from the center is returned.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenQueryIsSphereCenter_returnsPointAlongPositiveX() throws DegenerateQuadricException {
        // (x - 1)^2 + (y - 2)^2 + (z - 3)^2 = 4
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, -1.0, -2.0, -3.0, 10.0);
        final var center = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var closest = sphere.getClosestPoint(center);

        assertEquals(3.0, closest.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(2.0, closest.getInhomY(), CLOSEST_POINT_ERROR);
        assertEquals(3.0, closest.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(2.0, sphere.getShortestDistance(center), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks the hard cases of an ellipsoid described by D. Eberly, "Distance
     * from a Point to an Ellipse, an Ellipsoid, or a Hyperellipsoid" (Geometric
     * Tools, sections 3.5 and 3.7): the closest point to the center is the end
     * of the smallest semi-axis, and the closest point to a query point on the
     * plane of the two largest semi-axes and inside the subellipse is
     * {@code (e0^2 y0 / (e0^2 - e2^2), e1^2 y1 / (e1^2 - e2^2),
     * e2 sqrt(1 - (x0 / e0)^2 - (x1 / e1)^2))}.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenEberlyEllipsoidHardCases_returnsPublishedSolution() throws DegenerateQuadricException {
        final var e0Sqr = EBERLY_E0 * EBERLY_E0;
        final var e1Sqr = EBERLY_E1 * EBERLY_E1;
        final var e2Sqr = EBERLY_E2 * EBERLY_E2;
        final var ellipsoid = new Quadric(1.0 / e0Sqr, 1.0 / e1Sqr, 1.0 / e2Sqr, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                -1.0);

        final var origin = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var closestToOrigin = ellipsoid.getClosestPoint(origin);
        assertEquals(0.0, closestToOrigin.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(0.0, closestToOrigin.getInhomY(), CLOSEST_POINT_ERROR);
        assertEquals(EBERLY_E2, Math.abs(closestToOrigin.getInhomZ()), CLOSEST_POINT_ERROR);
        assertEquals(EBERLY_E2, ellipsoid.getShortestDistance(origin), CLOSEST_POINT_ERROR);

        final var x0 = e0Sqr * EBERLY_Y0 / (e0Sqr - e2Sqr);
        final var x1 = e1Sqr * EBERLY_Y1 / (e1Sqr - e2Sqr);
        final var x2 = EBERLY_E2 * Math.sqrt(1.0 - x0 * x0 / e0Sqr - x1 * x1 / e1Sqr);
        final var point = new InhomogeneousPoint3D(EBERLY_Y0, EBERLY_Y1, 0.0);
        final var closest = ellipsoid.getClosestPoint(point);
        assertEquals(x0, closest.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(x1, closest.getInhomY(), CLOSEST_POINT_ERROR);
        assertEquals(x2, Math.abs(closest.getInhomZ()), CLOSEST_POINT_ERROR);
        final var expected = Math.sqrt((x0 - EBERLY_Y0) * (x0 - EBERLY_Y0) + (x1 - EBERLY_Y1) * (x1 - EBERLY_Y1)
                + x2 * x2);
        assertEquals(expected, ellipsoid.getShortestDistance(point), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks that the shortest distance does not change when the quadric matrix
     * is multiplied by a non-zero factor.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getShortestDistance_whenQuadricIsScaled_returnsSameDistance() throws DegenerateQuadricException {
        // hyperboloid of one sheet x^2 + y^2 / 4 - z^2 / 9 = 1
        final var quadric = new Quadric(1.0, 0.25, -1.0 / 9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var scaled = new Quadric(QUADRIC_SCALE, 0.25 * QUADRIC_SCALE, -QUADRIC_SCALE / 9.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, -QUADRIC_SCALE);
        final var point = new InhomogeneousPoint3D(0.3, -2.5, 1.7);

        final var distance = quadric.getShortestDistance(point);

        assertEquals(distance, scaled.getShortestDistance(point), CLOSEST_POINT_ERROR);
        assertTrue(quadric.isLocus(quadric.getClosestPoint(point), LOCUS_THRESHOLD));
    }

    /**
     * Checks that the provided query point is not modified.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void closestPoint_whenHomogeneousPoint_doesNotModifyInput() throws DegenerateQuadricException {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0);

        final var distance = sphere.getShortestDistance(point);

        assertEquals(Math.sqrt(14.0) - 1.0, distance, CLOSEST_POINT_ERROR);
        assertEquals(2.0, point.getX(), 0.0);
        assertEquals(4.0, point.getY(), 0.0);
        assertEquals(6.0, point.getZ(), 0.0);
        assertEquals(2.0, point.getW(), 0.0);
    }

    /**
     * Checks that a negative threshold is rejected.
     */
    @Test
    void getClosestPoint_whenThresholdIsNegative_throwsIllegalArgumentException() {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 5.0);

        assertThrows(IllegalArgumentException.class, () -> sphere.getClosestPoint(point, -1.0));
        assertThrows(IllegalArgumentException.class, () -> sphere.getShortestDistance(point, -1.0));
    }

    /**
     * Checks that degenerate quadrics (cone, pair of planes, single point) and
     * quadrics without real points (imaginary ellipsoid) are rejected.
     */
    @Test
    void getClosestPoint_whenQuadricIsDegenerate_throwsDegenerateQuadricException() {
        final var point = new InhomogeneousPoint3D(0.3, 0.7, -1.1);
        final var cone = new Quadric(1.0, 1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        final var planes = new Quadric(1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        final var singlePoint = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        final var imaginary = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

        assertThrows(DegenerateQuadricException.class, () -> cone.getClosestPoint(point));
        assertThrows(DegenerateQuadricException.class, () -> planes.getClosestPoint(point));
        assertThrows(DegenerateQuadricException.class, () -> singlePoint.getClosestPoint(point));
        assertThrows(DegenerateQuadricException.class, () -> imaginary.getShortestDistance(point));
    }

    /**
     * Checks the closest point of a unit sphere to points inside it and on it.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenUnitSphereAndPointInsideOrOnIt_returnsRadialProjection()
            throws DegenerateQuadricException {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);

        final var inside = new InhomogeneousPoint3D(0.0, -0.3, 0.0);
        final var closestToInside = sphere.getClosestPoint(inside);
        assertPoint(closestToInside, 0.0, -1.0, 0.0);
        assertEquals(0.7, sphere.getShortestDistance(inside), CLOSEST_POINT_ERROR);

        final var onSphere = new InhomogeneousPoint3D(0.6, 0.0, 0.8);
        final var closestToOnSphere = sphere.getClosestPoint(onSphere);
        assertPoint(closestToOnSphere, 0.6, 0.0, 0.8);
        assertEquals(0.0, sphere.getShortestDistance(onSphere), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks the closest point of an axis-aligned ellipsoid with semi-axes 3, 2
     * and 1 to points on its principal axes, whose closest points are the
     * vertices of the ellipsoid.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenAxisAlignedEllipsoidAndPointOnAxes_returnsVertex() throws DegenerateQuadricException {
        final var ellipsoid = new Quadric(1.0 / (EBERLY_E0 * EBERLY_E0), 1.0 / (EBERLY_E1 * EBERLY_E1),
                1.0 / (EBERLY_E2 * EBERLY_E2), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);

        final var onX = new InhomogeneousPoint3D(5.0, 0.0, 0.0);
        assertPoint(ellipsoid.getClosestPoint(onX), EBERLY_E0, 0.0, 0.0);
        assertEquals(2.0, ellipsoid.getShortestDistance(onX), CLOSEST_POINT_ERROR);

        final var onY = new InhomogeneousPoint3D(0.0, -4.0, 0.0);
        assertPoint(ellipsoid.getClosestPoint(onY), 0.0, -EBERLY_E1, 0.0);
        assertEquals(2.0, ellipsoid.getShortestDistance(onY), CLOSEST_POINT_ERROR);

        final var onZ = new InhomogeneousPoint3D(0.0, 0.0, -3.0);
        assertPoint(ellipsoid.getClosestPoint(onZ), 0.0, 0.0, -EBERLY_E2);
        assertEquals(2.0, ellipsoid.getShortestDistance(onZ), CLOSEST_POINT_ERROR);

        // inside the ellipsoid on its smallest axis the closest point is still the vertex
        final var insideOnZ = new InhomogeneousPoint3D(0.0, 0.0, 0.4);
        assertPoint(ellipsoid.getClosestPoint(insideOnZ), 0.0, 0.0, EBERLY_E2);
        assertEquals(0.6, ellipsoid.getShortestDistance(insideOnZ), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks the closest point of spheroids (ellipsoids of revolution) to points
     * on their symmetry axis and to points off it, comparing with the hard case
     * solution of D. Eberly, "Distance from a Point to an Ellipse, an Ellipsoid,
     * or a Hyperellipsoid" (Geometric Tools, section 2) for the meridian
     * ellipse, and with a brute force reference.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenSpheroid_returnsMeridianEllipseSolution() throws DegenerateQuadricException {
        // prolate spheroid x^2 + y^2 + z^2 / 4 = 1, query point on the major (symmetry) axis inside it:
        // closest points form a circle with z = a^2 y / (a^2 - b^2), r = b sqrt(1 - (z / a)^2)
        final var prolate = new Quadric(1.0, 1.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var a = 2.0;
        final var b = 1.0;
        final var y = 0.5;
        final var z = a * a * y / (a * a - b * b);
        final var r = b * Math.sqrt(1.0 - z * z / (a * a));
        final var onAxis = new InhomogeneousPoint3D(0.0, 0.0, y);
        final var closestOnAxis = prolate.getClosestPoint(onAxis);
        assertEquals(z, closestOnAxis.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(r, Math.hypot(closestOnAxis.getInhomX(), closestOnAxis.getInhomY()), CLOSEST_POINT_ERROR);
        assertEquals(Math.hypot(r, z - y), prolate.getShortestDistance(onAxis), CLOSEST_POINT_ERROR);

        // oblate spheroid x^2 / 4 + y^2 / 4 + z^2 = 1, query on the minor axis: closest point is the pole
        final var oblate = new Quadric(0.25, 0.25, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var onMinorAxis = new InhomogeneousPoint3D(0.0, 0.0, 0.2);
        assertPoint(oblate.getClosestPoint(onMinorAxis), 0.0, 0.0, 1.0);
        assertEquals(0.8, oblate.getShortestDistance(onMinorAxis), CLOSEST_POINT_ERROR);

        // off-axis query point: brute force reference
        final var offAxis = new InhomogeneousPoint3D(1.0, 1.0, 2.0);
        final var distance = oblate.getShortestDistance(offAxis);
        final var brute = bruteForceDistance(oblate, offAxis);
        assertEquals(brute, distance, BRUTE_FORCE_ERROR);
    }

    /**
     * Checks the closest point of the circular paraboloid {@code z = x^2 + y^2}
     * to points on its axis: below the focal height the vertex is the closest
     * point, above it the closest points form a circle of radius
     * {@code sqrt(z0 - 1/2)} at height {@code z0 - 1/2}.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenCircularParaboloid_returnsAnalyticSolution() throws DegenerateQuadricException {
        final var paraboloid = new Quadric(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.5, 0.0);

        final var below = new InhomogeneousPoint3D(0.0, 0.0, -1.0);
        assertPoint(paraboloid.getClosestPoint(below), 0.0, 0.0, 0.0);
        assertEquals(1.0, paraboloid.getShortestDistance(below), CLOSEST_POINT_ERROR);

        final var nearVertex = new InhomogeneousPoint3D(0.0, 0.0, 0.25);
        assertPoint(paraboloid.getClosestPoint(nearVertex), 0.0, 0.0, 0.0);
        assertEquals(0.25, paraboloid.getShortestDistance(nearVertex), CLOSEST_POINT_ERROR);

        final var above = new InhomogeneousPoint3D(0.0, 0.0, 2.0);
        final var closest = paraboloid.getClosestPoint(above);
        assertEquals(1.5, closest.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(1.5), Math.hypot(closest.getInhomX(), closest.getInhomY()), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(1.75), paraboloid.getShortestDistance(above), CLOSEST_POINT_ERROR);

        final var offAxis = new InhomogeneousPoint3D(2.0, -1.0, 0.5);
        assertEquals(bruteForceDistance(paraboloid, offAxis), paraboloid.getShortestDistance(offAxis),
                BRUTE_FORCE_ERROR);
    }

    /**
     * Checks the closest point of the hyperboloid of one sheet
     * {@code x^2 + y^2 - z^2 = 1}: from its center the closest points form the
     * throat circle, and from {@code (3, 0, 0)} they are
     * {@code (1.5, 0, +-sqrt(1.25))}.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenHyperboloidOfOneSheet_returnsAnalyticSolution() throws DegenerateQuadricException {
        final var hyperboloid = new Quadric(1.0, 1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);

        final var center = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var closestToCenter = hyperboloid.getClosestPoint(center);
        assertEquals(0.0, closestToCenter.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(1.0, Math.hypot(closestToCenter.getInhomX(), closestToCenter.getInhomY()),
                CLOSEST_POINT_ERROR);
        assertEquals(1.0, hyperboloid.getShortestDistance(center), CLOSEST_POINT_ERROR);

        final var outside = new InhomogeneousPoint3D(3.0, 0.0, 0.0);
        final var closest = hyperboloid.getClosestPoint(outside);
        assertEquals(1.5, closest.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(0.0, closest.getInhomY(), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(1.25), Math.abs(closest.getInhomZ()), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(3.5), hyperboloid.getShortestDistance(outside), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks the closest point of the hyperboloid of two sheets
     * {@code z^2 - x^2 - y^2 = 1} to points on its axis.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenHyperboloidOfTwoSheets_returnsAnalyticSolution() throws DegenerateQuadricException {
        final var hyperboloid = new Quadric(-1.0, -1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);

        final var center = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
        final var closestToCenter = hyperboloid.getClosestPoint(center);
        assertEquals(0.0, closestToCenter.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(0.0, closestToCenter.getInhomY(), CLOSEST_POINT_ERROR);
        assertEquals(1.0, Math.abs(closestToCenter.getInhomZ()), CLOSEST_POINT_ERROR);
        assertEquals(1.0, hyperboloid.getShortestDistance(center), CLOSEST_POINT_ERROR);

        final var nearVertex = new InhomogeneousPoint3D(0.0, 0.0, 1.2);
        assertPoint(hyperboloid.getClosestPoint(nearVertex), 0.0, 0.0, 1.0);
        assertEquals(0.2, hyperboloid.getShortestDistance(nearVertex), CLOSEST_POINT_ERROR);

        // minimizing r^2 + (z - 3)^2 with r^2 = z^2 - 1 gives z = 1.5
        final var farOnAxis = new InhomogeneousPoint3D(0.0, 0.0, -3.0);
        final var closest = hyperboloid.getClosestPoint(farOnAxis);
        assertEquals(-1.5, closest.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(1.25), Math.hypot(closest.getInhomX(), closest.getInhomY()), CLOSEST_POINT_ERROR);
        assertEquals(Math.sqrt(3.5), hyperboloid.getShortestDistance(farOnAxis), CLOSEST_POINT_ERROR);
    }

    /**
     * Checks the closest point of elliptic, hyperbolic and parabolic cylinders.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenCylinder_returnsAnalyticSolution() throws DegenerateQuadricException {
        // elliptic cylinder x^2 / 4 + y^2 = 1
        final var elliptic = new Quadric(0.25, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var onAxis = new InhomogeneousPoint3D(0.0, 0.0, 7.0);
        final var closestToAxis = elliptic.getClosestPoint(onAxis);
        assertEquals(0.0, closestToAxis.getInhomX(), CLOSEST_POINT_ERROR);
        assertEquals(1.0, Math.abs(closestToAxis.getInhomY()), CLOSEST_POINT_ERROR);
        assertEquals(7.0, closestToAxis.getInhomZ(), CLOSEST_POINT_ERROR);
        assertEquals(1.0, elliptic.getShortestDistance(onAxis), CLOSEST_POINT_ERROR);
        final var outside = new InhomogeneousPoint3D(5.0, 0.0, -2.0);
        assertPoint(elliptic.getClosestPoint(outside), 2.0, 0.0, -2.0);
        assertEquals(3.0, elliptic.getShortestDistance(outside), CLOSEST_POINT_ERROR);

        // hyperbolic cylinder x^2 - y^2 = 1
        final var hyperbolic = new Quadric(1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var nearVertex = new InhomogeneousPoint3D(1.5, 0.0, 4.0);
        assertPoint(hyperbolic.getClosestPoint(nearVertex), 1.0, 0.0, 4.0);
        assertEquals(0.5, hyperbolic.getShortestDistance(nearVertex), CLOSEST_POINT_ERROR);

        // parabolic cylinder z = x^2
        final var parabolic = new Quadric(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.5, 0.0);
        final var below = new InhomogeneousPoint3D(0.0, 5.0, -1.0);
        assertPoint(parabolic.getClosestPoint(below), 0.0, 5.0, 0.0);
        assertEquals(1.0, parabolic.getShortestDistance(below), CLOSEST_POINT_ERROR);
        final var general = new InhomogeneousPoint3D(1.0, -2.0, 3.0);
        assertEquals(bruteForceDistance(parabolic, general), parabolic.getShortestDistance(general),
                BRUTE_FORCE_ERROR);
    }

    /**
     * Checks the closest point of a rotated and translated ellipsoid estimated
     * from 9 of its points.
     *
     * @throws CoincidentPointsException if points are degenerate (never
     *                                    happens).
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenRotatedTranslatedEllipsoidFromPoints_returnsTransformedVertex()
            throws CoincidentPointsException, DegenerateQuadricException {
        final var rotation = rotationMatrix(Math.toRadians(30.0), Math.toRadians(-50.0), Math.toRadians(70.0));
        final var center = new double[]{1.5, -2.0, 0.5};
        final var semiAxes = new double[]{4.0, 2.0, 1.0};

        final var points = new Point3D[9];
        for (var n = 0; n < points.length; n++) {
            final var theta = 0.3 + 0.31 * n;
            final var phi = 0.7 * n + 0.2;
            final var local = new double[]{
                    semiAxes[0] * Math.sin(theta) * Math.cos(phi),
                    semiAxes[1] * Math.sin(theta) * Math.sin(phi),
                    semiAxes[2] * Math.cos(theta)};
            final var global = transform(rotation, center, local);
            points[n] = new InhomogeneousPoint3D(global[0], global[1], global[2]);
        }
        final var quadric = new Quadric();
        quadric.setParametersFromPoints(points[0], points[1], points[2], points[3], points[4], points[5],
                points[6], points[7], points[8]);

        // point along the (rotated) largest axis, outside the ellipsoid
        final var query = transform(rotation, center, new double[]{6.0, 0.0, 0.0});
        final var vertex = transform(rotation, center, new double[]{semiAxes[0], 0.0, 0.0});
        final var point = new InhomogeneousPoint3D(query[0], query[1], query[2]);
        assertEquals(2.0, quadric.getShortestDistance(point), ABSOLUTE_ERROR);
        assertPoint(quadric.getClosestPoint(point), vertex[0], vertex[1], vertex[2], ABSOLUTE_ERROR);

        // arbitrary point compared with the brute force reference
        final var arbitrary = new InhomogeneousPoint3D(5.0, 3.0, -1.0);
        assertEquals(bruteForceDistance(quadric, arbitrary), quadric.getShortestDistance(arbitrary),
                ABSOLUTE_ERROR);
    }

    /**
     * Checks properties of closest points of randomized rotated and translated
     * ellipsoids, hyperboloids, paraboloids and cylinders: closest point is
     * locus, distance matches the distance to the closest point, no point of
     * the quadric found by a dense brute force search (refined locally) is
     * closer, the query point is not modified, and the result does not change
     * when the quadric matrix is multiplied by a non-zero factor.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenRandomQuadrics_satisfiesClosestPointProperties() throws DegenerateQuadricException {
        final var randomizer = new UniformRandomizer(new Random(CLOSEST_POINT_SEED));
        final var signs = new double[][]{
                {1.0, 1.0, 1.0}, {1.0, 1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, 0.0}, {1.0, -1.0, 0.0},
                {1.0, 1.0, 0.0}, {1.0, -1.0, 0.0}};
        final var axialLinear = new double[]{0.0, 0.0, 0.0, 0.0, 0.0, -0.5, -0.5};

        for (var n = 0; n < CLOSEST_POINT_TIMES; n++) {
            final var type = n % signs.length;
            final var rotation = randomRotation(randomizer);
            final var center = randomVector(randomizer);
            final var coefficients = new double[3];
            for (var k = 0; k < coefficients.length; k++) {
                final var semiAxis = randomizer.nextDouble(MIN_SEMI_AXIS, MAX_SEMI_AXIS);
                coefficients[k] = signs[type][k] / (semiAxis * semiAxis);
            }
            final var constant = axialLinear[type] == 0.0 ? -1.0 : 0.0;
            final var quadric = buildQuadric(rotation, center, coefficients, axialLinear[type], constant, 1.0);
            final var factor = randomizer.nextDouble(MIN_MATRIX_FACTOR, MAX_MATRIX_FACTOR)
                    * (randomizer.nextBoolean() ? 1.0 : -1.0);
            final var scaled = buildQuadric(rotation, center, coefficients, axialLinear[type], constant, factor);

            final var p = randomVector(randomizer);
            final var point = new InhomogeneousPoint3D(p[0], p[1], p[2]);

            final var closest = quadric.getClosestPoint(point);
            final var distance = quadric.getShortestDistance(point);
            final var scaledDistance = scaled.getShortestDistance(point);
            final var brute = bruteForceDistance(quadric, point);

            // query point is not modified
            assertEquals(p[0], point.getInhomX(), 0.0);
            assertEquals(p[1], point.getInhomY(), 0.0);
            assertEquals(p[2], point.getInhomZ(), 0.0);

            // distance matches the distance to the closest point
            assertEquals(point.distanceTo(closest), distance, CLOSEST_POINT_ERROR);

            // no point of the quadric found by brute force is closer
            assertTrue(distance <= brute + BRUTE_FORCE_ERROR * (1.0 + brute));
            assertEquals(brute, distance, BRUTE_FORCE_ERROR * (1.0 + brute));

            // invariance to the scale of the quadric matrix
            assertEquals(distance, scaledDistance, CLOSEST_POINT_ERROR * (1.0 + distance));

            // closest point is locus (isLocus normalizes the quadric, so it is checked last)
            assertTrue(quadric.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
        }
    }

    /**
     * Checks that results scale with the size of the quadric and do not depend
     * on its position.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getShortestDistance_whenQuadricIsResizedAndTranslated_returnsScaledDistance()
            throws DegenerateQuadricException {
        final var randomizer = new UniformRandomizer(new Random(CLOSEST_POINT_SEED));
        final var signs = new double[][]{{1.0, 1.0, 1.0}, {1.0, 1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, -1.0, 0.0}};

        for (var n = 0; n < CLOSEST_POINT_TIMES; n++) {
            final var type = n % signs.length;
            final var rotation = randomRotation(randomizer);
            final var center = randomVector(randomizer);
            final var p = randomVector(randomizer);
            final var coefficients = new double[3];
            for (var k = 0; k < coefficients.length; k++) {
                final var semiAxis = randomizer.nextDouble(MIN_SEMI_AXIS, MAX_SEMI_AXIS);
                coefficients[k] = signs[type][k] / (semiAxis * semiAxis);
            }
            final var unit = buildQuadric(rotation, center, coefficients, 0.0, -1.0, 1.0);
            final var expected = unit.getShortestDistance(new InhomogeneousPoint3D(p[0], p[1], p[2]));

            // resized quadric and query point
            for (final var size : CLOSEST_POINT_SIZES) {
                final var sizedCenter = new double[3];
                final var sizedPoint = new double[3];
                final var sizedCoefficients = new double[3];
                for (var k = 0; k < 3; k++) {
                    sizedCenter[k] = size * center[k];
                    sizedPoint[k] = size * p[k];
                    sizedCoefficients[k] = coefficients[k] / (size * size);
                }
                final var sized = buildQuadric(rotation, sizedCenter, sizedCoefficients, 0.0, -1.0, 1.0);
                final var distance = sized.getShortestDistance(
                        new InhomogeneousPoint3D(sizedPoint[0], sizedPoint[1], sizedPoint[2]));
                assertEquals(size * expected, distance, CLOSEST_POINT_ERROR * size * (1.0 + expected));
            }

            // quadric and query point far away from the origin
            final var farCenter = new double[3];
            final var farPoint = new double[3];
            for (var k = 0; k < 3; k++) {
                farCenter[k] = center[k] + FAR_TRANSLATION;
                farPoint[k] = p[k] + FAR_TRANSLATION;
            }
            final var far = buildQuadric(rotation, farCenter, coefficients, 0.0, -1.0, 1.0);
            final var farDistance = far.getShortestDistance(
                    new InhomogeneousPoint3D(farPoint[0], farPoint[1], farPoint[2]));
            assertEquals(expected, farDistance, ABSOLUTE_ERROR * (1.0 + expected));
        }
    }

    /**
     * Checks the closest point of Eberly's ellipsoid with semi-axes 3, 2 and 1
     * to random query points with positive coordinates (inside and outside the
     * ellipsoid), comparing with an independent implementation of the
     * formulation given by D. Eberly, "Distance from a Point to an Ellipse, an
     * Ellipsoid, or a Hyperellipsoid" (Geometric Tools, section 3): the closest
     * point is {@code x_i = e_i^2 y_i / (t + e_i^2)}, where {@code t} is the
     * unique root larger than {@code -e_2^2} of
     * {@code F(t) = sum_i (e_i y_i / (t + e_i^2))^2 - 1}, here found by
     * bisection. The source contains no numeric worked examples, so expected
     * values are derived from its formulas, and both the Eberly reference and
     * the result of the quadric are cross-checked against an independent
     * dense brute force search refined locally: the reference distance must
     * match the brute force distance, and the closest point must be a
     * stationary point of the distance lying on the ellipsoid.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenEberlyEllipsoidAndGeneralPoints_matchesEberlyRootFindingAndBruteForce()
            throws DegenerateQuadricException {
        final var randomizer = new UniformRandomizer(new Random(CLOSEST_POINT_SEED));
        final var e = new double[]{EBERLY_E0, EBERLY_E1, EBERLY_E2};
        final var ellipsoid = new Quadric(1.0 / (e[0] * e[0]), 1.0 / (e[1] * e[1]), 1.0 / (e[2] * e[2]),
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);

        for (var n = 0; n < CLOSEST_POINT_TIMES; n++) {
            final var y = new double[3];
            for (var k = 0; k < y.length; k++) {
                // alternatively inside and outside the ellipsoid
                final var max = n % 2 == 0 ? 0.5 * e[k] : 2.0 * e[k];
                y[k] = randomizer.nextDouble(MIN_EBERLY_COORDINATE, max);
            }
            final var expected = eberlyClosestPoint(e, y);
            final var point = new InhomogeneousPoint3D(y[0], y[1], y[2]);

            final var expectedDistance = Math.sqrt(
                    (expected[0] - y[0]) * (expected[0] - y[0]) + (expected[1] - y[1]) * (expected[1] - y[1])
                            + (expected[2] - y[2]) * (expected[2] - y[2]));
            final var brute = bruteForceDistance(ellipsoid, point);

            final var closest = ellipsoid.getClosestPoint(point);
            final var distance = ellipsoid.getShortestDistance(point);

            // Eberly reference agrees with the independent brute force search
            assertEquals(brute, expectedDistance, BRUTE_FORCE_ERROR * (1.0 + brute));

            // result matches Eberly reference and brute force
            assertPoint(closest, expected[0], expected[1], expected[2]);
            assertEquals(expectedDistance, distance, CLOSEST_POINT_ERROR);
            assertTrue(distance <= brute + BRUTE_FORCE_ERROR * (1.0 + brute));
            assertEquals(brute, distance, BRUTE_FORCE_ERROR * (1.0 + brute));

            // closest point is a stationary point of the distance on the ellipsoid
            assertStationary(ellipsoid, point, closest);
            assertTrue(ellipsoid.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
        }
    }

    /**
     * Regression test: the closest point of Eberly's ellipsoid with semi-axes
     * 3, 2 and 1 to a query point near a principal plane must be the
     * stationary point given by Eberly's formulation (a spurious, non-converged
     * hard-case refinement must never win).
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenEberlyEllipsoidRegressionPoint_returnsStationaryPoint()
            throws DegenerateQuadricException {
        final var e = new double[]{EBERLY_E0, EBERLY_E1, EBERLY_E2};
        final var ellipsoid = new Quadric(1.0 / (e[0] * e[0]), 1.0 / (e[1] * e[1]), 1.0 / (e[2] * e[2]),
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var y = EBERLY_REGRESSION_POINT;
        final var point = new InhomogeneousPoint3D(y[0], y[1], y[2]);
        final var expected = eberlyClosestPoint(e, y);

        final var closest = ellipsoid.getClosestPoint(point);

        assertPoint(closest, expected[0], expected[1], expected[2]);
        assertStationary(ellipsoid, point, closest);
        assertTrue(ellipsoid.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
    }

    /**
     * Regression test: closest point of a large two-sheet hyperboloid where
     * Laguerre's method fails on every retry is found by the fallback root
     * finder instead of raising {@link DegenerateQuadricException}.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getShortestDistance_whenLargeHyperboloidAndLaguerreFails_returnsExpectedDistance()
            throws DegenerateQuadricException {
        final var hyperboloid = buildQuadric(HYPERBOLOID_LARGE_PARAMS);
        final var p = HYPERBOLOID_LARGE_POINT;
        final var point = new InhomogeneousPoint3D(p[0], p[1], p[2]);

        final var distance = hyperboloid.getShortestDistance(point);
        final var closest = hyperboloid.getClosestPoint(point);

        assertEquals(HYPERBOLOID_LARGE_DISTANCE, distance,
                CLOSEST_POINT_ERROR * (1.0 + HYPERBOLOID_LARGE_DISTANCE));
        assertEquals(point.distanceTo(closest), distance, CLOSEST_POINT_ERROR * (1.0 + distance));
        assertStationary(hyperboloid, point, closest);
        assertTrue(hyperboloid.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
    }

    /**
     * Regression test: closest point of a unit-size two-sheet hyperboloid
     * where Laguerre's method fails on every retry is found by the fallback
     * root finder and matches a brute force search.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getShortestDistance_whenUnitHyperboloidAndLaguerreFails_matchesBruteForce()
            throws DegenerateQuadricException {
        final var hyperboloid = buildQuadric(HYPERBOLOID_UNIT_PARAMS);
        final var p = HYPERBOLOID_UNIT_POINT;
        final var point = new InhomogeneousPoint3D(p[0], p[1], p[2]);

        final var distance = hyperboloid.getShortestDistance(point);
        final var closest = hyperboloid.getClosestPoint(point);
        final var brute = bruteForceDistance(hyperboloid, point);

        assertEquals(brute, distance, BRUTE_FORCE_ERROR * (1.0 + brute));
        assertEquals(point.distanceTo(closest), distance, CLOSEST_POINT_ERROR);
        assertStationary(hyperboloid, point, closest);
        assertTrue(hyperboloid.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
    }

    /**
     * Regression test: the closest point of a paraboloid whose matrix is
     * multiplied by a negative factor is the same as with a positive factor
     * (no real root of the polynomial in the multiplier is missed).
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getShortestDistance_whenNegatedParaboloid_returnsSameDistanceAsPositive()
            throws DegenerateQuadricException {
        final var paraboloid = buildQuadric(NEGATED_PARABOLOID_PARAMS);
        final var p = NEGATED_PARABOLOID_POINT;
        final var point = new InhomogeneousPoint3D(p[0], p[1], p[2]);

        final var distance = paraboloid.getShortestDistance(point);
        final var closest = paraboloid.getClosestPoint(point);

        assertEquals(NEGATED_PARABOLOID_DISTANCE, distance, CLOSEST_POINT_ERROR);
        assertStationary(paraboloid, point, closest);
        assertTrue(paraboloid.isLocus(closest, CLOSEST_POINT_LOCUS_THRESHOLD));
    }

    /**
     * Checks that a negative threshold is rejected by
     * {@link Quadric#closestPoint(Point3D, Point3D, double)}.
     */
    @Test
    void closestPoint_whenThresholdIsNegative_throwsIllegalArgumentException() {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 5.0);
        final var result = Point3D.create();

        assertThrows(IllegalArgumentException.class, () -> sphere.closestPoint(point, result, -1.0));
    }

    /**
     * Checks that a point at infinity is rejected.
     */
    @Test
    void getClosestPoint_whenPointAtInfinity_throwsIllegalArgumentException() {
        final var sphere = new Quadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> sphere.getClosestPoint(point));
    }

    /**
     * Checks that other degenerate quadrics (null quadric, single plane, pair
     * of parallel planes, imaginary cylinder, rotated and translated cone and
     * single point at any size) are rejected.
     */
    @Test
    void getShortestDistance_whenOtherDegenerateQuadrics_throwsDegenerateQuadricException() {
        final var point = new InhomogeneousPoint3D(0.3, 0.7, -1.1);
        final var zero = new Quadric(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        final var plane = new Quadric(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -1.0);
        final var parallelPlanes = new Quadric(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var imaginaryCylinder = new Quadric(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

        assertThrows(DegenerateQuadricException.class, () -> zero.getShortestDistance(point));
        assertThrows(DegenerateQuadricException.class, () -> plane.getShortestDistance(point));
        assertThrows(DegenerateQuadricException.class, () -> parallelPlanes.getShortestDistance(point));
        assertThrows(DegenerateQuadricException.class, () -> imaginaryCylinder.getShortestDistance(point));

        final var rotation = rotationMatrix(Math.toRadians(20.0), Math.toRadians(40.0), Math.toRadians(-60.0));
        for (final var size : CLOSEST_POINT_SIZES) {
            final var center = new double[]{size, -2.0 * size, 3.0 * size};
            final var query = new InhomogeneousPoint3D(2.0 * size, size, -size);
            final var inverseSize2 = 1.0 / (size * size);
            final var cone = buildQuadric(rotation, center, new double[]{inverseSize2, 4.0 * inverseSize2,
                    -inverseSize2}, 0.0, 0.0, 1.0);
            final var singlePoint = buildQuadric(rotation, center, new double[]{inverseSize2, 4.0 * inverseSize2,
                    inverseSize2}, 0.0, 0.0, 1.0);
            assertThrows(DegenerateQuadricException.class, () -> cone.getShortestDistance(query));
            assertThrows(DegenerateQuadricException.class, () -> singlePoint.getShortestDistance(query));
        }
    }

    /**
     * Regression test: very elongated ellipsoids (semi-axes ratio of 1e5) are
     * not mistaken for cylinders, so the closest point to a point beyond the
     * tip of the ellipsoid is the tip itself.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenElongatedEllipsoid_returnsTip() throws DegenerateQuadricException {
        // ellipsoid with semi-axes (1, 1, 1e5)
        final var ellipsoid = new Quadric(1.0, 1.0, 1e-10, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new InhomogeneousPoint3D(0.0, 0.0, 2e5);

        final var closest = ellipsoid.getClosestPoint(point);

        assertPoint(closest, 0.0, 0.0, 1e5, CLOSEST_POINT_ERROR * 1e5);
        assertEquals(1e5, ellipsoid.getShortestDistance(point), CLOSEST_POINT_ERROR * 1e5);
    }

    /**
     * Regression test: a zero threshold (which is a valid threshold) does not
     * make a rotated and translated cylinder be mistaken for a parabolic
     * cylinder, so the result is the same as with the default threshold.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenZeroThresholdAndRotatedTranslatedCylinder_returnsSameAsDefault()
            throws DegenerateQuadricException {
        // elliptic cylinder x'^2 + y'^2 / 4 = 1 with a generic rotation, translated to (1, 2, 3)
        final var rotation = rotationMatrix(0.3, 0.4, 0.5);
        final var cylinder = buildQuadric(rotation, new double[]{1.0, 2.0, 3.0}, new double[]{1.0, 0.25, 0.0},
                0.0, -1.0, 1.0);
        final var point = new InhomogeneousPoint3D(4.0, 1.0, -2.0);

        final var expected = cylinder.getClosestPoint(point);
        final var closest = cylinder.getClosestPoint(point, 0.0);

        assertPoint(closest, expected.getInhomX(), expected.getInhomY(), expected.getInhomZ());
        assertEquals(cylinder.getShortestDistance(point), cylinder.getShortestDistance(point, 0.0),
                CLOSEST_POINT_ERROR);
        assertStationary(cylinder, point, closest);
    }

    /**
     * Regression test: a large threshold does not make an ellipsoid with
     * slightly different semi-axes be handled as a spheroid, so the result is
     * the same as with the default threshold.
     *
     * @throws DegenerateQuadricException if the quadric is degenerate (never
     *                                    happens).
     */
    @Test
    void getClosestPoint_whenLargeThresholdAndNearlySpheroid_returnsSameAsDefault()
            throws DegenerateQuadricException {
        // ellipsoid with semi-axes (1, 1.0005, 2)
        final var ellipsoid = new Quadric(1.0, 1.0 / (1.0005 * 1.0005), 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0);
        final var point = new InhomogeneousPoint3D(3.0, 3.0, 1.0);

        final var expected = ellipsoid.getClosestPoint(point);
        final var closest = ellipsoid.getClosestPoint(point, 1e-3);

        assertPoint(closest, expected.getInhomX(), expected.getInhomY(), expected.getInhomZ());
        assertStationary(ellipsoid, point, closest);
    }

    /**
     * Checks that the copy constructor creates an equal and independent quadric, keeping the normalization flag.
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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Quadric(a, b, c, d, e, f, g, h, i, j);
        source.normalize();

        final var copy = new Quadric(source);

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
        assertThrows(NullPointerException.class, () -> new Quadric((Quadric) null));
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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Quadric(a, b, c, d, e, f, g, h, i, j);

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertEquals(Quadric.class, copy.getClass());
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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Quadric(a, b, c, d, e, f, g, h, i, j);
        source.normalize();
        final Copyable<BaseQuadric> base = source;

        final var copy = base.copy();

        assertEquals(Quadric.class, copy.getClass());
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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Quadric(a, b, c, d, e, f, g, h, i, j);
        source.normalize();
        final var destination = new Quadric();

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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var destination = new Quadric(a, b, c, d, e, f, g, h, i, j);
        final var other = new DualQuadric(a, b, c, d, e, f, g, h, i, j);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));

        final var expected = new Quadric(a, b, c, d, e, f, g, h, i, j);
        assertSameState(expected, destination);
        assertFalse(destination.isNormalized());
    }

    /**
     * Checks that copyFrom throws for a {@code null} argument.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new Quadric();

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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var instance = new Quadric(a, b, c, d, e, f, g, h, i, j);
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
        final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var source = new Quadric(a, b, c, d, e, f, g, h, i, j);
        source.normalize();
        final var result = new Quadric();

        source.copyTo(result);

        assertSameState(source, result);
        assertTrue(result.isNormalized());
    }

    /**
     * Checks that copyTo rejects an instance of another concrete class and leaves it unmodified.
     */
    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentException() {
        final var source = new Quadric();
        final var result = new DualQuadric();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertSameState(new DualQuadric(), result);
    }

    /**
     * Checks that copyTo throws for a {@code null} argument.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new Quadric();

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    /**
     * Asserts that a point has the expected inhomogeneous coordinates within
     * {@link #CLOSEST_POINT_ERROR}.
     *
     * @param point point to be checked.
     * @param x     expected x coordinate.
     * @param y     expected y coordinate.
     * @param z     expected z coordinate.
     */
    private static void assertPoint(final Point3D point, final double x, final double y, final double z) {
        assertPoint(point, x, y, z, CLOSEST_POINT_ERROR);
    }

    /**
     * Asserts that a point has the expected inhomogeneous coordinates.
     *
     * @param point     point to be checked.
     * @param x         expected x coordinate.
     * @param y         expected y coordinate.
     * @param z         expected z coordinate.
     * @param tolerance allowed absolute error.
     */
    private static void assertPoint(final Point3D point, final double x, final double y, final double z,
                                    final double tolerance) {
        assertEquals(x, point.getInhomX(), tolerance);
        assertEquals(y, point.getInhomY(), tolerance);
        assertEquals(z, point.getInhomZ(), tolerance);
    }

    /**
     * Builds the rotation matrix {@code Rz(alpha) Ry(beta) Rx(gamma)}.
     *
     * @param alpha rotation around z axis (radians).
     * @param beta  rotation around y axis (radians).
     * @param gamma rotation around x axis (radians).
     * @return rotation matrix.
     */
    private static double[][] rotationMatrix(final double alpha, final double beta, final double gamma) {
        final var ca = Math.cos(alpha);
        final var sa = Math.sin(alpha);
        final var cb = Math.cos(beta);
        final var sb = Math.sin(beta);
        final var cg = Math.cos(gamma);
        final var sg = Math.sin(gamma);
        return new double[][]{
                {ca * cb, ca * sb * sg - sa * cg, ca * sb * cg + sa * sg},
                {sa * cb, sa * sb * sg + ca * cg, sa * sb * cg - ca * sg},
                {-sb, cb * sg, cb * cg}};
    }

    /**
     * Builds a random rotation matrix.
     *
     * @param randomizer randomizer.
     * @return random rotation matrix.
     */
    private static double[][] randomRotation(final UniformRandomizer randomizer) {
        return rotationMatrix(
                Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES)),
                Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES)),
                Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES)));
    }

    /**
     * Builds a random 3D vector.
     *
     * @param randomizer randomizer.
     * @return random vector.
     */
    private static double[] randomVector(final UniformRandomizer randomizer) {
        return new double[]{
                randomizer.nextDouble(MIN_CLOSEST_COORDINATE, MAX_CLOSEST_COORDINATE),
                randomizer.nextDouble(MIN_CLOSEST_COORDINATE, MAX_CLOSEST_COORDINATE),
                randomizer.nextDouble(MIN_CLOSEST_COORDINATE, MAX_CLOSEST_COORDINATE)};
    }

    /**
     * Transforms local coordinates into {@code center + R * local}.
     *
     * @param rotation rotation matrix.
     * @param center   translation.
     * @param local    local coordinates.
     * @return transformed coordinates.
     */
    private static double[] transform(final double[][] rotation, final double[] center, final double[] local) {
        final var result = center.clone();
        for (var r = 0; r < 3; r++) {
            for (var k = 0; k < 3; k++) {
                result[r] += rotation[r][k] * local[k];
            }
        }
        return result;
    }

    /**
     * Builds the quadric {@code (x - c)' A (x - c) + 2 l (R e3)' (x - c) + k = 0},
     * with {@code A = R diag(coefficients) R'}, multiplied by provided factor.
     *
     * @param rotation     rotation matrix whose columns are the principal axes.
     * @param center       center (or vertex) of the quadric.
     * @param coefficients eigenvalues of the quadratic part.
     * @param axialLinear  linear coefficient along the third principal axis.
     * @param constant     constant term.
     * @param factor       factor multiplying every parameter of the quadric.
     * @return built quadric.
     */
    private static Quadric buildQuadric(final double[][] rotation, final double[] center,
                                        final double[] coefficients, final double axialLinear,
                                        final double constant, final double factor) {
        final var a = new double[3][3];
        for (var r = 0; r < 3; r++) {
            for (var s = 0; s < 3; s++) {
                for (var k = 0; k < 3; k++) {
                    a[r][s] += rotation[r][k] * coefficients[k] * rotation[s][k];
                }
            }
        }
        final var g = new double[3];
        var j = constant;
        for (var r = 0; r < 3; r++) {
            final var axial = axialLinear * rotation[r][2];
            g[r] = axial;
            j -= 2.0 * axial * center[r];
            for (var s = 0; s < 3; s++) {
                g[r] -= a[r][s] * center[s];
                j += center[r] * a[r][s] * center[s];
            }
        }
        return new Quadric(factor * a[0][0], factor * a[1][1], factor * a[2][2], factor * a[0][1],
                factor * a[1][2], factor * a[0][2], factor * g[0], factor * g[1], factor * g[2], factor * j);
    }

    /**
     * Builds a quadric from its parameters.
     *
     * @param params quadric parameters {@code a, b, c, d, e, f, g, h, i, j}.
     * @return built quadric.
     */
    private static Quadric buildQuadric(final double[] params) {
        return new Quadric(params[0], params[1], params[2], params[3], params[4], params[5], params[6], params[7],
                params[8], params[9]);
    }

    /**
     * Computes the closest point of an axis-aligned ellipsoid to a query point
     * with positive coordinates, following the formulation of D. Eberly,
     * "Distance from a Point to an Ellipse, an Ellipsoid, or a
     * Hyperellipsoid" (Geometric Tools, section 3) and solving its equation by
     * bisection.
     *
     * @param e semi-axes, sorted in decreasing order.
     * @param y query point (all coordinates positive).
     * @return closest point of the ellipsoid.
     */
    private static double[] eberlyClosestPoint(final double[] e, final double[] y) {
        final var e2Sqr = e[2] * e[2];
        var norm2 = 0.0;
        for (var k = 0; k < 3; k++) {
            norm2 += e[k] * y[k] * e[k] * y[k];
        }
        // F(t0) >= 0 and F(t1) <= 0, and F is decreasing for t > -e2^2
        var t0 = -e2Sqr + e[2] * y[2];
        var t1 = -e2Sqr + Math.sqrt(norm2);
        for (var iter = 0; iter < BISECTION_ITERATIONS; iter++) {
            final var t = 0.5 * (t0 + t1);
            var f = -1.0;
            for (var k = 0; k < 3; k++) {
                final var ratio = e[k] * y[k] / (t + e[k] * e[k]);
                f += ratio * ratio;
            }
            if (f > 0.0) {
                t0 = t;
            } else {
                t1 = t;
            }
        }
        final var t = 0.5 * (t0 + t1);
        final var result = new double[3];
        for (var k = 0; k < 3; k++) {
            result[k] = e[k] * e[k] * y[k] / (t + e[k] * e[k]);
        }
        return result;
    }

    /**
     * Computes the shortest distance from a point to a quadric by brute force:
     * the nearest intersection of the quadric with rays leaving the point is
     * found along a dense grid of directions, and the best direction is then
     * refined with a pattern search. Since the closest point of the quadric is
     * the nearest intersection along the ray pointing to it, the minimum over
     * all directions is the shortest distance.
     *
     * @param quadric quadric.
     * @param point   query point.
     * @return estimated shortest distance.
     */
    private static double bruteForceDistance(final Quadric quadric, final Point3D point) {
        final var params = new double[]{quadric.getA(), quadric.getB(), quadric.getC(), quadric.getD(),
                quadric.getE(), quadric.getF(), quadric.getG(), quadric.getH(), quadric.getI(), quadric.getJ()};
        final var p = new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};

        var bestTheta = 0.0;
        var bestPhi = 0.0;
        var best = Double.POSITIVE_INFINITY;
        final var thetaStep = Math.PI / BRUTE_FORCE_POLAR_STEPS;
        final var phiStep = 2.0 * Math.PI / BRUTE_FORCE_AZIMUTH_STEPS;
        for (var i = 0; i < BRUTE_FORCE_POLAR_STEPS; i++) {
            final var theta = (i + 0.5) * thetaStep;
            for (var k = 0; k < BRUTE_FORCE_AZIMUTH_STEPS; k++) {
                final var phi = k * phiStep;
                final var distance = rayDistance(params, p, theta, phi);
                if (distance < best) {
                    best = distance;
                    bestTheta = theta;
                    bestPhi = phi;
                }
            }
        }

        // local refinement (pattern search)
        var step = thetaStep;
        while (step > BRUTE_FORCE_MIN_STEP) {
            var improved = false;
            final var candidates = new double[][]{
                    {bestTheta + step, bestPhi}, {bestTheta - step, bestPhi},
                    {bestTheta, bestPhi + step}, {bestTheta, bestPhi - step}};
            for (final var candidate : candidates) {
                final var distance = rayDistance(params, p, candidate[0], candidate[1]);
                if (distance < best) {
                    best = distance;
                    bestTheta = candidate[0];
                    bestPhi = candidate[1];
                    improved = true;
                }
            }
            if (!improved) {
                step *= 0.5;
            }
        }
        return best;
    }

    /**
     * Computes the distance from a point to the nearest intersection of a
     * quadric with the ray leaving the point in provided direction.
     *
     * @param params quadric parameters {@code a, b, c, d, e, f, g, h, i, j}.
     * @param p      ray origin.
     * @param theta  polar angle of ray direction.
     * @param phi    azimuth angle of ray direction.
     * @return distance to the nearest intersection, or infinity if there is
     * none.
     */
    private static double rayDistance(final double[] params, final double[] p, final double theta,
                                      final double phi) {
        final var dir = new double[]{
                Math.sin(theta) * Math.cos(phi), Math.sin(theta) * Math.sin(phi), Math.cos(theta)};
        final var ap = multiplyQuadratic(params, p);
        final var ad = multiplyQuadratic(params, dir);
        var qa = 0.0;
        var qb = 0.0;
        var qc = params[9];
        for (var k = 0; k < 3; k++) {
            qa += dir[k] * ad[k];
            qb += 2.0 * (dir[k] * ap[k] + params[6 + k] * dir[k]);
            qc += p[k] * ap[k] + 2.0 * params[6 + k] * p[k];
        }

        if (Math.abs(qa) <= RAY_LINEAR_THRESHOLD * (Math.abs(qb) + Math.abs(qc))) {
            if (qb == 0.0) {
                return Double.POSITIVE_INFINITY;
            }
            final var t = -qc / qb;
            return t >= 0.0 ? t : Double.POSITIVE_INFINITY;
        }
        final var disc = qb * qb - 4.0 * qa * qc;
        if (disc < 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        // numerically stable roots
        final var q = -0.5 * (qb + Math.copySign(Math.sqrt(disc), qb));
        final var t1 = q / qa;
        final var t2 = q != 0.0 ? qc / q : t1;
        var result = Double.POSITIVE_INFINITY;
        for (final var t : new double[]{t1, t2}) {
            if (t >= 0.0 && t < result) {
                result = t;
            }
        }
        return result;
    }

    /**
     * Asserts that a closest point is a stationary point of the distance to the
     * query point on the quadric, i.e. that the vector from the closest point
     * to the query point is parallel to the gradient of the quadric (its
     * component perpendicular to the gradient is at most
     * {@link #CLOSEST_POINT_ERROR} relative to the distance).
     *
     * @param quadric quadric.
     * @param point   query point.
     * @param closest closest point of the quadric.
     */
    private static void assertStationary(final Quadric quadric, final Point3D point, final Point3D closest) {
        final var params = new double[]{quadric.getA(), quadric.getB(), quadric.getC(), quadric.getD(),
                quadric.getE(), quadric.getF(), quadric.getG(), quadric.getH(), quadric.getI(), quadric.getJ()};
        final var x = new double[]{closest.getInhomX(), closest.getInhomY(), closest.getInhomZ()};
        final var gradient = multiplyQuadratic(params, x);
        final var diff = new double[]{point.getInhomX() - x[0], point.getInhomY() - x[1],
                point.getInhomZ() - x[2]};
        var gradient2 = 0.0;
        var diff2 = 0.0;
        for (var k = 0; k < 3; k++) {
            gradient[k] += params[6 + k];
            gradient2 += gradient[k] * gradient[k];
            diff2 += diff[k] * diff[k];
        }
        final var cross = new double[]{
                diff[1] * gradient[2] - diff[2] * gradient[1],
                diff[2] * gradient[0] - diff[0] * gradient[2],
                diff[0] * gradient[1] - diff[1] * gradient[0]};
        final var perpendicular = Math.sqrt(
                (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]) / gradient2);
        assertTrue(perpendicular <= CLOSEST_POINT_ERROR * (1.0 + Math.sqrt(diff2)));
    }

    /**
     * Multiplies the quadratic part of a quadric by a vector.
     *
     * @param params quadric parameters {@code a, b, c, d, e, f, g, h, i, j}.
     * @param v      vector.
     * @return product {@code A v}.
     */
    private static double[] multiplyQuadratic(final double[] params, final double[] v) {
        return new double[]{
                params[0] * v[0] + params[3] * v[1] + params[5] * v[2],
                params[3] * v[0] + params[1] * v[1] + params[4] * v[2],
                params[5] * v[0] + params[4] * v[1] + params[2] * v[2]};
    }

    /**
     * Checks that two instances have the same parameters.
     *
     * @param expected expected instance.
     * @param actual   actual instance.
     */
    private static void assertSameState(final BaseQuadric expected, final BaseQuadric actual) {
        assertEquals(expected.getA(), actual.getA(), 0.0);
        assertEquals(expected.getB(), actual.getB(), 0.0);
        assertEquals(expected.getC(), actual.getC(), 0.0);
        assertEquals(expected.getD(), actual.getD(), 0.0);
        assertEquals(expected.getE(), actual.getE(), 0.0);
        assertEquals(expected.getF(), actual.getF(), 0.0);
        assertEquals(expected.getG(), actual.getG(), 0.0);
        assertEquals(expected.getH(), actual.getH(), 0.0);
        assertEquals(expected.getI(), actual.getI(), 0.0);
        assertEquals(expected.getJ(), actual.getJ(), 0.0);
    }
}
